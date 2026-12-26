#!/usr/bin/env python3
"""Verifier of weight-onto-the-balance-pan: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lid_open_mm (how
far the draft shield's lid is slid back), weight_lift_mm (the weight's underside above the felt pad), pan_r_mm (its
middle from the pan's middle), pan_up_mm (its underside above the pan's top), weight_tilt_deg.

Success = at the end the weight stands on the pan (its middle within 10 mm of the pan's middle, its underside within
1 mm of the pan's top, tilted less than 5 deg) AND it was set down, not dropped (in the 0.1 s before it touches the pan,
each time it comes down on it, it moves slower than 0.15 m/s, from its 30 Hz positions) AND the pan was never loaded
with more than 10 N (the push N of the weight, the tool and the robot on it, averaged over each 1/30 s row and added up;
the median over any 0.1 s) AND the draft shield is closed (its lid open less than 3 mm) AND, for the last >= 1 s, all
this holds, nothing of the robot or its tool touches the weight or the lid, and the weight is still (|v| < 1 cm/s,
|w| < 0.1 rad/s) AND the weight never touched the bench, the floor or the balance anywhere but its pan (a touch counts
from 0.5 N) AND physics integrity (the weight and the lid dynamic with gravity at the end; every joint
on them declared).

Stages (in order, each a state of the world): lid open (100 mm), weight lifted (20 mm), weight on the pan, lid closed
again, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"pan_r_mm": 10.0, "pan_up_mm": 1.0, "tilt_deg": 5.0, "land_speed_mps": 0.15, "land_window_s": 0.1, "pan_max_N": 10.0,
       "force_window_s": 0.1, "closed_mm": 3.0, "open_mm": 100.0, "lifted_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5}
STAGES = ["lid open", "weight lifted", "weight on the pan", "lid closed again", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff > TOL["touch_N"]:
            keys.append(k)
    return keys


def weight_touches_pan(row):
    return any(set(k.split("|")) == {"weight", "pan"} and float(v.get("F", 0.0)) > 0.0 for k, v in row.get("contacts", {}).items())


def pan_push(row):
    """The push on the pan (N, averaged over the row's 1/30 s) by the weight, the tool and the robot, added up."""
    f = 0.0
    for k, v in row.get("contacts", {}).items():
        n = k.split("|")
        if "pan" in n and any(x == "weight" or x.startswith(("tool:", "robot:")) for x in n):
            f += float(v.get("N", v.get("F", 0.0)))          # records made before platform 0.5.0 have only F (never less than N)
    return f


def on_pan(row):
    return bool(float(row.get("pan_r_mm", 1e3)) <= TOL["pan_r_mm"] and abs(float(row.get("pan_up_mm", 1e3))) <= TOL["pan_up_mm"]
                and float(row.get("weight_tilt_deg", 90.0)) < TOL["tilt_deg"])


def closed(row):
    return bool(float(row.get("lid_open_mm", 1e3)) < TOL["closed_mm"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["weight"]["quat_wxyz"]), np.array(r1["parts"]["weight"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["weight"]["pos"]) - np.array(r0["parts"]["weight"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["weight_on_pan"] = {"ok": on_pan(last), "pan_r_mm": last.get("pan_r_mm"), "pan_up_mm": last.get("pan_up_mm"),
                              "tilt_deg": last.get("weight_tilt_deg")}
    on = [weight_touches_pan(r) for r in trace]; lands = []                  # every time the weight comes down on the pan
    for i in (i for i in range(len(trace)) if on[i] and not (i and on[i - 1])):
        t1 = trace[i]["t"]
        v = max((float(r.get("_lin", 0.0)) for r in trace[max(0, i - 10):i + 1] if r["t"] >= t1 - TOL["land_window_s"] - 1e-6), default=0.0)
        lands.append((v, t1))
    v, t1 = max(lands, default=(None, None))
    final["set_down_not_dropped"] = {"ok": bool(lands) and v < TOL["land_speed_mps"], "first_pan_contact_t": lands[0][1] if lands else None,
                                     "landings": len(lands), "fastest_t": t1, "speed_before_mps": round(v, 4) if lands else None}
    fs = [pan_push(r) for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["pan_not_overloaded"] = {"ok": bool(peak <= TOL["pan_max_N"]), "peak_median_force_N": round(peak, 2)}
    final["shield_closed"] = {"ok": closed(last), "lid_open_mm": last.get("lid_open_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("weight", "lid"))
        if k_ or not on_pan(r) or not closed(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "lid_open_mm": r.get("lid_open_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "weight" in k.split("|") and any(x in k.split("|") for x in ("floor", "bench", "balance"))
                    and isinstance(v, dict) and v.get("F", 0.0) > TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("lid_open_mm", 0.0)) >= TOL["open_mm"], lambda r: float(r.get("weight_lift_mm", 0.0)) >= TOL["lifted_mm"],
             on_pan, closed]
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
