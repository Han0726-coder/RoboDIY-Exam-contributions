#!/usr/bin/env python3
"""Verifier of muffin-tray-from-the-oven: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: tray_moved_mm (how
far the tray has come out), back_out_mm (its back edge in front of the oven's front: > 0 = entirely out), front_on_mm
(its front edge inside the open door's end: >= 0 = on the door), tray_up_mm (its underside above the door's top),
tray_tilt_deg.

Success = at the end the tray lies on the open door, entirely out of the oven (its back edge at least 5 mm in front of
the oven's front, its front edge on the door, its underside within 3 mm of the door's top, tilted less than 5 deg) AND
the robot's own fingers and arm never touched it (it is hot: any contact of the robot or the stock fingers with it, at
any time, from 0.5 N) AND it was never pulled or pushed with more than 25 N (the push N of the tool and the robot on it, per
row of the 30 Hz contact log, all pairs added, the median over any 0.1 s: its rim bends) AND, for the last >= 1 s, nothing of the robot or its tool
touches it and it is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND it never touched the counter or the floor AND physics
integrity (the tray dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): tray moving (5 mm), tray half out (its back edge within 100 mm of the
oven's front), tray out of the oven, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"back_out_mm": 5.0, "front_on_mm": 0.0, "up_mm": 3.0, "tilt_deg": 5.0, "bend_N": 25.0, "force_window_s": 0.1,
       "moving_mm": 5.0, "half_out_mm": -100.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5, "floor_contact_N": 0.5}
STAGES = ["tray moving", "tray half out", "tray out of the oven", "done"]


def on_tray(row):
    """[(pair, the other body's name, its contact)] of every pair in contact with the tray (whole names)."""
    return [(k, next(n for n in k.split("|") if n != "tray"), v) for k, v in row.get("contacts", {}).items() if "tray" in k.split("|")]


def push(row):
    """the push of the tool and the robot on the tray (N): the vector sum per pair, averaged over the row's 1/30 s."""
    return sum(float(v["N"]) for _, n, v in on_tray(row) if n.startswith(("tool:", "robot:")))


def touching(row):
    """what of the robot or its tool touches the tray."""
    return [k for k, n, v in on_tray(row) if n.startswith(("tool:", "robot:")) and float(v["F"]) >= TOL["touch_N"]]


def robot_own(row):
    """the robot's links and the stock fingers (T00): not a printed tool."""
    return [k for k, n, v in on_tray(row) if (n.startswith("robot:") or n == "tool:T00") and float(v["F"]) >= TOL["touch_N"]]


def on_door(row):
    return bool(float(row.get("back_out_mm", -1e3)) >= TOL["back_out_mm"] and float(row.get("front_on_mm", -1e3)) >= TOL["front_on_mm"]
                and abs(float(row.get("tray_up_mm", 1e3))) <= TOL["up_mm"] and float(row.get("tray_tilt_deg", 90.0)) < TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["tray"]["quat_wxyz"]), np.array(r1["parts"]["tray"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["tray"]["pos"]) - np.array(r0["parts"]["tray"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["tray_on_door"] = {"ok": on_door(last), "back_out_mm": last.get("back_out_mm"), "front_on_mm": last.get("front_on_mm"),
                             "up_mm": last.get("tray_up_mm"), "tilt_deg": last.get("tray_tilt_deg")}
    burned = sorted({k for r in trace for k in robot_own(r)})
    final["never_touched_by_the_robot"] = {"ok": bool(not burned), "contacts": burned}
    fs = [push(r) for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["not_bent"] = {"ok": bool(peak <= TOL["bend_N"]), "peak_median_force_N": round(peak, 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = touching(r)
        if k_ or not on_door(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "back_out_mm": r.get("back_out_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, n, v in on_tray(r) if n in ("floor", "counter") and float(v["F"]) >= TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("tray_moved_mm", 0.0)) >= TOL["moving_mm"], lambda r: float(r.get("back_out_mm", -1e3)) >= TOL["half_out_mm"],
             lambda r: float(r.get("back_out_mm", -1e3)) >= 0.0]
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
