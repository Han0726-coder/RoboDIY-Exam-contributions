#!/usr/bin/env python3
"""Verifier of punch-pin-with-two-arms: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pin_down_mm (the
pin's centre below its pressed-in place, along the block's axis), pin_off_axis_mm, pin_freed (the press fit has let
go), block_lift_mm (the block's underside centre above the bench); they are not judged: everything below comes from the
poses.

Success = the block was held up when the pin was driven out (its lower face more than 10 mm above the bench in the first
row in which the pin has moved more than 1 mm along the hole from its seat) AND the pin has come all the way out of the
block (its centre more than half its length plus 1 mm beyond either
face of the block along the hole's axis, or more than 6 mm off the axis) AND it lies in the bin at the end (its centre
inside the bin's walls and below their tops) AND the block lies flat on the bench at the end (its lower face
within 3 mm of the bench top, tilted less than 5 deg, either way up, outside the bin) AND, for the last >= 1 s, the pin
is in the bin, the block on the bench, nothing of
either arm or its tool touches the pin (from 0.1 N; it weighs 0.15 N) or the block (from 0.5 N), and both are still (pose finite differences: |v| < 1 cm/s,
|w| < 0.1 rad/s) AND neither touched the floor AND physics integrity (both dynamic with gravity at the end; every joint
on them declared).

Stages (in order, each a state of the world): block held up, pin out of the block, pin in the bin, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 1.0, "off_axis_mm": 6.0, "block_rest_mm": 3.0, "block_tilt_deg": 5.0, "held_up_mm": 10.0,
       "driven_mm": 1.0, "touch_N": {"pin": 0.1, "block": 0.5},
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["block held up", "pin out of the block", "pin in the bin", "done"]
PARTS = ("pin", "block")


def rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def pin_centre(row, spec):
    p = row["parts"]["pin"]
    return np.array(p["pos"], float) + rotm(p["quat_wxyz"]) @ np.array([0.0, 0.0, spec["pin"]["length"] / 2])


def out_of_block(row, spec):
    """The pin's centre beyond either face of the block by half its length plus TOL out_mm, or off the hole's axis."""
    b = row["parts"]["block"]; d = rotm(b["quat_wxyz"]).T @ (pin_centre(row, spec) - np.array(b["pos"], float))
    BZ = spec["block"]["size"][2]; h = spec["pin"]["length"] / 2 + TOL["out_mm"] / 1000.0
    return bool(d[2] < -h or d[2] > BZ + h or math.hypot(d[0], d[1]) > TOL["off_axis_mm"] / 1000.0)


def in_bin(row, spec):
    p = pin_centre(row, spec); t = spec["bin"]; T = np.array(t["center_xy"])
    ix, iy = t["size"][0] / 2 - 0.004, t["size"][1] / 2 - 0.004
    inside = abs(p[0] - T[0]) <= ix and abs(p[1] - T[1]) <= iy
    return {"ok": bool(inside and p[2] <= t["top_z"]), "offset_from_bin_centre_mm": [round((p[0] - T[0]) * 1000, 1), round((p[1] - T[1]) * 1000, 1)],
            "centre_z_above_bin_floor_mm": round((p[2] - t["floor_z"]) * 1000, 2)}


def driven_mm(row, spec):
    """How far the pin has moved along the hole from its pressed-in place, either way."""
    b = row["parts"]["block"]; d = rotm(b["quat_wxyz"]).T @ (pin_centre(row, spec) - np.array(b["pos"], float))
    return abs(float(d[2]) - spec["pin"]["up_m"] - spec["pin"]["length"] / 2) * 1000.0


def block_lift_mm(row, spec):
    """The centre of the block's lower face (whichever of the two that is) above the bench."""
    b = row["parts"]["block"]; z = float(b["pos"][2]); up = float(rotm(b["quat_wxyz"])[2, 2]) * spec["block"]["size"][2]
    return (min(z, z + up) - spec["worktop_z"]) * 1000.0


def block_on_bench(row, spec):
    b = row["parts"]["block"]; p = np.array(b["pos"], float); t = spec["bin"]; T = np.array(t["center_xy"])
    lift = block_lift_mm(row, spec); tl = tilt_deg(b["quat_wxyz"]); tl = min(tl, 180.0 - tl)      # either way up
    clear_of_bin = abs(p[0] - T[0]) > t["size"][0] / 2 or abs(p[1] - T[1]) > t["size"][1] / 2
    return {"ok": bool(abs(lift) <= TOL["block_rest_mm"] and tl < TOL["block_tilt_deg"] and clear_of_bin),
            "lower_face_above_bench_mm": round(lift, 2), "tilt_deg": round(tl, 2), "clear_of_bin": bool(clear_of_bin)}


def robot_on(row):
    """Contact pairs of either arm (or its tool) with the pin or the block that carry a force above TOL touch_N; the left
    arm's bodies are named robot:L.<link> / tool:L.<tool>. F, not N: the two jaws of a grip cancel in N."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if ("tool:" in k or "robot:" in k) and any(p in names and ff > TOL["touch_N"][p] for p in PARTS):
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
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = {}
    r_d = next((r for r in trace if driven_mm(r, spec) > TOL["driven_mm"]), None); up = None if r_d is None else block_lift_mm(r_d, spec)
    final["driven_out_held_up"] = {"ok": bool(up is not None and up > TOL["held_up_mm"]), "t": None if r_d is None else r_d["t"],
                                   "lower_face_above_bench_mm": None if up is None else round(up, 2)}
    t_o = next((r["t"] for r in trace if out_of_block(r, spec)), None)
    final["out_of_block"] = {"ok": t_o is not None, "t": t_o}
    final["in_bin"] = in_bin(trace[-1], spec)
    final["block_on_bench"] = block_on_bench(trace[-1], spec)
    tch = robot_on(trace[-1])
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if (robot_on(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]
                or not in_bin(r, spec)["ok"] or not block_on_bench(r, spec)["ok"]):
            hold_ok = False; bad = {"t": r["t"], "in_bin": in_bin(r, spec)["ok"], "block_on_bench": block_on_bench(r, spec)["ok"],
                                    "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if ("pin" in k.split("|") or "block" in k.split("|")) and "floor" in k.split("|") and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: block_lift_mm(r, spec) > TOL["held_up_mm"], lambda r: out_of_block(r, spec), lambda r: in_bin(r, spec)["ok"]]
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
