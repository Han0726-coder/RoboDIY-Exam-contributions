#!/usr/bin/env python3
"""Verifier of ram-stick-out-of-slot: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lever_a_deg /
lever_b_deg (how far each latch lever is open), module_up_mm (its lower edge above its seated height), module_tilt_deg,
tray_dx_mm / tray_dy_mm (its centre from the tray's middle, along the tray), tray_low_mm (its lowest corner above the
tray's floor), module_released (latched: both levers open past the release angle at once), module_free (latched: lifted
6 mm, the eject spring off), module_out (latched: its lower edge 10 mm above the slot's top, or 30 mm away).

Success = the module was released AND came out of its slot AND at the end it lies or stands in the anti-static tray
(its centre within 20 mm along the tray and 25 mm across it of the tray's middle, its lowest corner at most 4 mm above
the tray's floor) AND the robot and its tool never pressed on either latch lever with more than 25 N (the push N of
the 30 Hz contact log, averaged over the row's 1/30 s; the median over any 0.1 s window) AND, for the last >= 1 s, it
stays there still and nothing of the robot or its tool touches it (a touch counts from 0.29 N, its weight) AND physics
integrity (the module and the levers dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): module released, out of the slot, in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tray_dx_mm": 20.0, "tray_dy_mm": 25.0, "low_mm": [-1.0, 4.0], "lever_force_N": 25.0, "force_window_s": 0.1,
       "touch_N": 0.29, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0}
STAGES = ["module released", "out of the slot", "in the tray", "done"]


def pairs(row, what):
    """The row's contact pairs of the robot (or its tool) with `what` (whole names)."""
    return {k: v for k, v in row.get("contacts", {}).items() if what in k.split("|") and ("tool:" in k or "robot:" in k)}


def touches(row, what):
    """The pairs that touch `what`: from TOL touch_N of contact force F on (a squeeze between two jaws is a touch, too)."""
    return [k for k, v in pairs(row, what).items() if float(v["F"]) >= TOL["touch_N"]]


def push(row, what):
    """The push of the robot and its tool on `what` (N), added over the pairs. Records older than platform 0.5.0 have no N:
    their F is never smaller."""
    return sum(float(v.get("N", v["F"])) for v in pairs(row, what).values())


def in_tray(row):
    lo, hi = TOL["low_mm"]
    return (abs(float(row.get("tray_dx_mm", 1e3))) <= TOL["tray_dx_mm"] and abs(float(row.get("tray_dy_mm", 1e3))) <= TOL["tray_dy_mm"]
            and lo <= float(row.get("tray_low_mm", 1e3)) <= hi)


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["module"]["quat_wxyz"]), np.array(r1["parts"]["module"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["module"]["pos"]) - np.array(r0["parts"]["module"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    t_r = next((r["t"] for r in trace if r.get("module_released")), None)
    final["released_from_slot"] = {"ok": t_r is not None, "t": t_r,
                                   "max_levers_deg": [round(max(float(r.get("lever_a_deg", 0)) for r in trace), 2),
                                                      round(max(float(r.get("lever_b_deg", 0)) for r in trace), 2)]}
    t_o = next((r["t"] for r in trace if r.get("module_out")), None)
    final["out_of_the_slot"] = {"ok": t_o is not None, "t": t_o}
    final["in_tray"] = {"ok": bool(in_tray(last)), "tray_dx_mm": last.get("tray_dx_mm"), "tray_dy_mm": last.get("tray_dy_mm"),
                        "tray_low_mm": last.get("tray_low_mm")}
    n = max(1, int(round(TOL["force_window_s"] * 30))); peak = {}
    for what in ("lever_a", "lever_b"):
        fs = [push(r, what) for r in trace]
        peak[what] = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["levers_not_forced"] = {"ok": bool(max(peak.values()) <= TOL["lever_force_N"]), "peak_median_force_N": {k: round(v, 2) for k, v in peak.items()}}
    tch = touches(last, "module")
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if touches(r, "module") or r.get("attached") or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not in_tray(r):
            hold_ok = False; bad = {"t": r["t"], "in_tray": in_tray(r), "contacts": touches(r, "module")}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("module_released")), lambda r: bool(r.get("module_out")), in_tray]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
