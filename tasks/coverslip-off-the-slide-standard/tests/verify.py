#!/usr/bin/env python3
"""Verifier of coverslip-off-the-slide: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cover_lift_mm (the
coverslip's underside above the slide), cover_lifted (the water film has let go).

Success = the coverslip has come off the slide AND it lies flat on the lens tissue (its centre inside the tissue's
footprint, tilted < 10 deg, either face up, its underside within 2 mm of the tissue's top) AND it was never pressed or
squeezed with more than 4 N (the median, over any 0.1 s window of the 30 Hz contact log, of the larger of two sums: the
push of the robot and its tool on it, and the push of everything else on it, so a coverslip pressed down while the cup
holds it counts too; the push is the log's N, averaged over 1/30 s; between the jaws of a finger tool, whose pushes cancel
in N, it is F, the forces of both jaws added up) AND,
for the last >= 1 s, it lies there, nothing of the robot or its tool touches it, no vacuum hold, and it is still (pose
finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND it never touched the floor AND physics integrity (the coverslip
dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): coverslip lifted off (3 mm), coverslip on the tissue, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tissue_rest_mm": 2.0, "tilt_deg": 10.0, "lifted_mm": 3.0, "max_force_N": 4.0, "force_window_s": 0.1,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.02}      # touch: the coverslip's own weight
STAGES = ["coverslip lifted off", "coverslip on the tissue", "done"]
PARTS = ("coverslip",)


def up(q):
    """The z component of the coverslip's own z axis: 1 = as at the start, -1 = turned over."""
    w, x, y, z = q
    return max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))


def on_tissue(row, spec):
    c = row["parts"]["coverslip"]; p = np.array(c["pos"], float); t = spec["tissue"]; T = np.array(t["center_xy"])
    u = up(c["quat_wxyz"]); tl = math.degrees(math.acos(abs(u)))      # both faces look the same: either may be up
    inside = abs(p[0] - T[0]) <= t["size"][0] / 2 and abs(p[1] - T[1]) <= t["size"][1] / 2
    dz = (p[2] + min(u, 0.0) * spec["coverslip"]["size"][2] - t["top_z"]) * 1000      # pos = the start's underside
    return {"ok": bool(inside and tl < TOL["tilt_deg"] and -0.5 <= dz <= TOL["tissue_rest_mm"]),
            "offset_from_tissue_centre_mm": [round((p[0] - T[0]) * 1000, 1), round((p[1] - T[1]) * 1000, 1)],
            "underside_above_tissue_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) that touch the coverslip (from 0.02 N, its own weight)."""
    return [k for k, v in row.get("contacts", {}).items()
            if "coverslip" in k.split("|") and ("tool:" in k or "robot:" in k) and float(v["F"]) >= TOL["touch_N"]]


def squeeze(row):
    """The force through the glass in one log row: the larger of the push of the robot and its tool on the coverslip and
    the push of everything else on it (slide, holder, tissue, bench). The push is N; with a finger tool the robot's part is
    F, because the two jaws' pushes cancel in N."""
    robot = other = 0.0
    for k, v in row.get("contacts", {}).items():
        if "coverslip" not in k.split("|"):
            continue
        if "tool:" in k or "robot:" in k:
            robot += float(v["F"] if row.get("jaw") is not None else v["N"])
        else:
            other += float(v["N"])
    return max(robot, other)


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = {}
    t_l = next((r["t"] for r in trace if r.get("cover_lifted")), None)
    final["lifted_off"] = {"ok": t_l is not None, "t": t_l}
    final["on_tissue"] = on_tissue(trace[-1], spec)
    fs = [squeeze(r) for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["not_broken"] = {"ok": bool(peak <= TOL["max_force_N"]), "peak_median_force_N": round(peak, 2)}
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not on_tissue(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "on_tissue": on_tissue(r, spec)["ok"], "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if {"coverslip", "floor"} == set(k.split("|")) and float(v["F"]) >= TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("cover_lift_mm", 0.0)) >= TOL["lifted_mm"], lambda r: on_tissue(r, spec)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
