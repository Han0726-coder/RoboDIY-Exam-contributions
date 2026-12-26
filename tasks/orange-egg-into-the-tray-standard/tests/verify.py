#!/usr/bin/env python3
"""Verifier of orange-egg-into-the-tray: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lid_deg (how far
the box's lid is open), egg_lift_mm (the orange egg's bottom above its seat in the box), slot_r_mm (its middle from the
left slot's axis), slot_up_mm (its bottom above the slot's seat), egg_tilt_deg. The shell's strength (crack_N) is the
scene's hidden value in scene_spec.json.

Success = at the end the orange egg stands in the tray's left slot (its middle within 10 mm of the slot's axis, its
bottom within 6 mm of the slot's seat, tilted less than 30 deg) AND it was never squeezed with more than its hidden
strength (F of the contact log, a squeeze: all contacts of the robot and its tools on it added up, so both jaws count, each
1/30 s with its highest value; the median over any 0.1 s, 3 rows) AND the box is closed (its lid open less than 3 deg) AND, for the last >= 1 s, all this holds, nothing of the
robot or its tool touches the egg or the lid (a touch counts from 0.49 N, the egg's weight), and the egg is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the egg never
touched the counter or the floor (from 0.49 N, so an egg that lies there counts) AND physics integrity (the egg and the lid dynamic with gravity at the end; every joint declared).

Stages (in order, each a state of the world): box open (90 deg), egg lifted (20 mm), egg in the left slot, box closed
again, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"slot_r_mm": 10.0, "slot_up_mm": 6.0, "tilt_deg": 30.0, "closed_deg": 3.0, "open_deg": 90.0, "lifted_mm": 20.0,
       "force_window_s": 0.1, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.49}
STAGES = ["box open", "egg lifted", "egg in the left slot", "box closed again", "done"]


def robot_on(row, names):
    """The robot's and its tools' contacts on these parts: the pairs that touch, and the force F of all pairs added up."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k):
            f += ff
            if ff >= TOL["touch_N"]: keys.append(k)
    return keys, f


def in_slot(row):
    return bool(float(row.get("slot_r_mm", 1e3)) <= TOL["slot_r_mm"] and abs(float(row.get("slot_up_mm", 1e3))) <= TOL["slot_up_mm"]
                and float(row.get("egg_tilt_deg", 90.0)) < TOL["tilt_deg"])


def closed(row):
    return bool(float(row.get("lid_deg", 90.0)) < TOL["closed_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["egg"]["quat_wxyz"]), np.array(r1["parts"]["egg"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["egg"]["pos"]) - np.array(r0["parts"]["egg"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["egg_in_left_slot"] = {"ok": in_slot(last), "slot_r_mm": last.get("slot_r_mm"), "slot_up_mm": last.get("slot_up_mm"),
                                 "tilt_deg": last.get("egg_tilt_deg")}
    crack = float(spec["egg"]["crack_N"])
    fs = [robot_on(r, ("egg",))[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["egg_not_cracked"] = {"ok": bool(peak <= crack), "peak_median_force_N": round(peak, 2)}
    final["box_closed"] = {"ok": closed(last), "lid_deg": last.get("lid_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_, _ = robot_on(r, ("egg", "lid"))
        if k_ or not in_slot(r) or not closed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "lid_deg": r.get("lid_deg")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "egg" in k.split("|") and {"floor", "counter"} & set(k.split("|")) and isinstance(v, dict) and v.get("F", 0.0) >= TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("lid_deg", 0.0)) >= TOL["open_deg"], lambda r: float(r.get("egg_lift_mm", 0.0)) >= TOL["lifted_mm"],
             in_slot, closed]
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
