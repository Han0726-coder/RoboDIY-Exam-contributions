#!/usr/bin/env python3
"""Verifier of open-the-panel-fuse-holder: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cap_up_mm (the
cap's top face above its closed place; negative = pushed in), cap_turn_deg (turned on its bayonet), cap_tray_dx_mm,
cap_tray_dy_mm (its middle, 16.5 mm down its axis from its top face, from the tray's middle), cap_tray_up_mm (that
middle above the tray's floor), cap_tilt_deg.

Success = at the end the cap (with its fuse) lies in the parts tray (its middle within 35 mm of the tray's middle in x
and in y, and between 2 mm below and 25 mm above the tray's floor: standing or lying) AND, for the last >= 1 s, it
stays so, nothing of the robot or its tool touches it, and it is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND it never
touched the bench or the floor (a touch counts from 0.15 N: the cap weighs 0.2 N) AND physics integrity (the cap dynamic with gravity at the end; every joint on it
declared).

Stages (in order, each a state of the world): cap pushed in (2 mm; pressing beside the slot does it too), cap turned (85 deg), cap out (20 mm up), cap in
the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tray_xy_mm": 35.0, "tray_up_mm": [-2.0, 25.0], "pushed_mm": 2.0, "turned_deg": 85.0, "out_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.15}
STAGES = ["cap pushed in", "cap turned", "cap out", "cap in the tray", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > TOL["touch_N"]:
            keys.append(k)
    return keys


def in_tray(row):
    up = float(row.get("cap_tray_up_mm", 1e3))
    return bool(abs(float(row.get("cap_tray_dx_mm", 1e3))) <= TOL["tray_xy_mm"] and abs(float(row.get("cap_tray_dy_mm", 1e3))) <= TOL["tray_xy_mm"]
                and TOL["tray_up_mm"][0] <= up <= TOL["tray_up_mm"][1])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["cap"]["quat_wxyz"]), np.array(r1["parts"]["cap"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["cap"]["pos"]) - np.array(r0["parts"]["cap"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["cap_in_tray"] = {"ok": in_tray(last), "dx_mm": last.get("cap_tray_dx_mm"), "dy_mm": last.get("cap_tray_dy_mm"),
                            "up_mm": last.get("cap_tray_up_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("cap",))
        if k_ or not in_tray(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "cap" in k.split("|") and ("floor" in k.split("|") or "bench" in k.split("|"))
                    and isinstance(v, dict) and v.get("F", 0.0) > TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("cap_up_mm", 0.0)) <= -TOL["pushed_mm"], lambda r: float(r.get("cap_turn_deg", 0.0)) >= TOL["turned_deg"],
             lambda r: float(r.get("cap_up_mm", 0.0)) >= TOL["out_mm"], in_tray]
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
