#!/usr/bin/env python3
"""Verifier of cuvette-into-the-holder: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row:
cuvette_above_floor_mm (the cuvette's underside above the holder's floor), cuvette_seated (it has been down there).

Success = the cuvette stands in the spectrometer's holder, all the way down (its centre within 2 mm of the holder's
axis, its underside within 1 mm of the holder's floor, tilted < 3 deg) AND its clear faces look along the beam (its
local x within 10 deg of the spectrometer's x, either way) AND it was never let fall (inside the holder, i.e. its
underside below the spectrometer's face and its centre within 7 mm of the holder's axis, it never went down faster than
5 cm/s between two 30 Hz log rows) AND, for the last >= 1 s, all this holds, nothing of the robot or its tool touches
it, and it is still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND it never touched the floor AND physics
integrity (the cuvette dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): cuvette out of the rack, cuvette in the holder, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"axis_mm": 2.0, "floor_mm": 1.0, "tilt_deg": 3.0, "beam_deg": 10.0, "fall_mps": 0.05, "out_of_rack_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.25}   # a touch: a little less than the cuvette's weight (0.29 N)
STAGES = ["cuvette out of the rack", "cuvette in the holder", "done"]
PARTS = ("cuvette",)


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def beam_error_deg(spec, q):
    """How far the cuvette's clear-face axis (its local x) is turned from the beam (the spectrometer's x), mod 180."""
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z)))
    d = (yaw - spec["spectrometer"]["yaw_deg"]) % 180.0
    return min(d, 180.0 - d)


def in_holder(row, spec):
    c = row["parts"]["cuvette"]; p = np.array(c["pos"], float); hd = spec["holder"]
    off = float(np.hypot(p[0] - hd["center_xy"][0], p[1] - hd["center_xy"][1])) * 1000
    dz = (p[2] - hd["floor_z"]) * 1000; tl = tilt_deg(c["quat_wxyz"])
    return {"ok": bool(off <= TOL["axis_mm"] and -0.5 <= dz <= TOL["floor_mm"] and tl < TOL["tilt_deg"]),
            "off_axis_mm": round(off, 2), "above_floor_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the cuvette that count as a touch."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "cuvette" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > TOL["touch_N"]:
            keys.append(k)
    return keys


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    face = spec["holder"]["top_z"]; hc = spec["holder"]["center_xy"]; fall = (0.0, None)
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
        p1 = r1["parts"]["cuvette"]["pos"]; z0, z1 = float(r0["parts"]["cuvette"]["pos"][2]), float(p1[2])
        in_well = z1 < face and math.hypot(p1[0] - hc[0], p1[1] - hc[1]) < 0.007
        if in_well and (z0 - z1) / dt > fall[0]:
            fall = ((z0 - z1) / dt, r1["t"])
    final = {}
    final["in_holder"] = in_holder(trace[-1], spec)
    be = beam_error_deg(spec, trace[-1]["parts"]["cuvette"]["quat_wxyz"])
    final["facing_the_beam"] = {"ok": bool(be <= TOL["beam_deg"]), "beam_error_deg": round(be, 2)}
    final["never_let_fall"] = {"ok": bool(fall[0] <= TOL["fall_mps"]), "fastest_descent_in_holder_mps": round(fall[0], 4), "t": fall[1]}
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if (robot_on(r) or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]
                or not in_holder(r, spec)["ok"]):
            hold_ok = False; bad = {"t": r["t"], "in_holder": in_holder(r, spec)["ok"], "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if set(k.split("|")) == {"cuvette", "floor"} and isinstance(v, dict) and v.get("F", 0.0) > TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    z_start = float(trace[0]["parts"]["cuvette"]["pos"][2])
    conds = [lambda r: float(r["parts"]["cuvette"]["pos"][2]) >= z_start + TOL["out_of_rack_mm"] / 1000.0,
             lambda r: in_holder(r, spec)["ok"]]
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
