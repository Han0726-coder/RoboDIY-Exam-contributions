#!/usr/bin/env python3
"""Verifier of swage-the-rod-end-sleeve: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

The scene's extra state in every trace row: seg0_mm .. seg5_mm (how far each of the sleeve's six wall segments is
pressed in, from its pose relative to the sleeve's core), segs_formed (a latched count of those that have taken their
set), ring_lift_mm (the proof ring above where it rests on the rod's step), rod_slip_mm (how far the rod has slid
through the sleeve, along the rod), rod_tilt_deg, lifted (latched).

This is a proof-load test, so unlike most tasks here the robot is still holding at the end: success is a **sustained**
load, not a released one. Success = at the end the ring is >= 60.0 mm above where it hung, the rod has slid <= 2.0 mm
through the sleeve and is tilted < 15 deg, and all of that has held continuously for the last >= 1 s with the ring
still (< 1 cm/s) and not creeping down (its height falls by <= 1.0 mm across the window), and in that second the rod and
the ring hang from the sleeve alone (loads(): nothing they could rest on, no tool that carries them), plus physics
integrity (every part dynamic with gravity, every joint on a part declared, and the swaged count never falling).

Stages (in order, each a state of the world): first segment swaged, five segments swaged (both with the sleeve on the
rod's end), proof weight up, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"lift_mm": 60.0, "slip_mm": 2.0, "tilt_deg": 15.0, "n_formed": 5, "n_seg": 6,
       "still_lin_mps": 0.01, "creep_mm": 1.0, "hold_s": 1.0,
       "touch_N": 0.5, "tool_on_rod_N": 2.0, "median_rows": 3}
# No angular limit on the ring. It is a washer free to turn on a round rod, so how fast it spins says nothing about
# whether the swage is carrying it: a run that held the load for a second with the ring descending at 0.07 mm/s and
# the rod 0.9 mm into the sleeve failed only because the washer was turning at 7 deg/s. What a proof test must see is
# that the load is not CREEPING DOWN, so the ring's height may not fall by more than creep_mm across the window --
# a stricter and more meaningful check than a rotation rate.
STAGES = ["first segment swaged", "five segments swaged", "proof weight up", "done"]


def up(row):
    """The proof load is carried: the ring is high enough and the rod has not slid through the sleeve."""
    return (float(row.get("ring_lift_mm", -1e3)) >= TOL["lift_mm"]
            and abs(float(row.get("rod_slip_mm", 1e3))) <= TOL["slip_mm"]
            and float(row.get("rod_tilt_deg", 1e3)) < TOL["tilt_deg"])


def loads(row):
    """What bears on the rod and the ring besides the sleeve and each other (N): anything that stands somewhere (holder,
    bench, ...: the push N), the robot and its tools on the ring, and on the rod (F: the forces of both jaws add up).
    The assembly weighs 4.6 N: to carry it, a tool must press on the rod with more than 2 N."""
    out = {"resting_N": 0.0, "tool_on_ring_N": 0.0, "tool_on_rod_N": 0.0}
    for k, v in row.get("contacts", {}).items():
        ab = set(k.split("|"))
        load = ab & {"rod", "ring"}
        if len(load) != 1:
            continue
        other = (ab - load).pop()
        if other == "sleeve" or other.startswith("seg"):
            continue
        if other.startswith(("tool:", "robot:")):
            out["tool_on_ring_N" if "ring" in load else "tool_on_rod_N"] += float(v["F"])
        else:
            out["resting_N"] += float(v.get("N", v["F"]))           # records before platform 0.5.0 have F only
    return out


def hangs(ld):
    return (ld["resting_N"] < TOL["touch_N"] and ld["tool_on_ring_N"] < TOL["touch_N"]
            and ld["tool_on_rod_N"] < TOL["tool_on_rod_N"])


def on_rod(row, row0):
    """The sleeve is where it was on the rod's end, within 10 mm along the rod and 5 mm across."""
    def seat(r):
        w, x, y, z = r["parts"]["rod"]["quat_wxyz"]
        ax = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])
        d = np.array(r["parts"]["sleeve"]["pos"]) - np.array(r["parts"]["rod"]["pos"])
        along = float(d @ ax)
        return along, float(np.linalg.norm(d - along * ax))
    (a, across), (a0, _) = seat(row), seat(row0)
    return abs(a - a0) < 0.010 and across < 0.005


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["ring"]["quat_wxyz"]), np.array(r1["parts"]["ring"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["ring"]["pos"]) - np.array(r0["parts"]["ring"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]
    final = {}

    formed = [int(r.get("segs_formed", 0)) for r in trace]
    t5 = next((r["t"] for r in trace if int(r.get("segs_formed", 0)) >= TOL["n_formed"]), None)
    final["swaged"] = {"ok": t5 is not None, "t": t5, "at_end": formed[-1],
                       "pressed_mm": {f"seg{i}": last.get(f"seg{i}_mm") for i in range(TOL["n_seg"])}}
    final["proof_load_up"] = {"ok": bool(up(last)), "ring_lift_mm": last.get("ring_lift_mm"),
                              "rod_slip_mm": last.get("rod_slip_mm"), "rod_tilt_deg": last.get("rod_tilt_deg"),
                              "max_lift_mm": round(max(float(r.get("ring_lift_mm", -1e3)) for r in trace), 2)}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}

    tf = last["t"]
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]
    hold_ok = span >= TOL["hold_s"] - 0.04
    bad = None
    lift0 = float(win[0].get("ring_lift_mm", -1e3))
    for r in win:
        why = None
        if not up(r):
            why = "the load is not up"
        elif r.get("_lin", 0) >= TOL["still_lin_mps"]:
            why = "the ring is moving"
        elif lift0 - float(r.get("ring_lift_mm", -1e3)) > TOL["creep_mm"]:
            why = "the ring has crept down"
        if why:
            hold_ok = False
            bad = {"t": r["t"], "why": why, "ring_lift_mm": r.get("ring_lift_mm"),
                   "rod_slip_mm": r.get("rod_slip_mm"), "ring_lift_at_window_start_mm": round(lift0, 2)}
            break
    final["proof_hold_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}

    rows = [loads(r) for r in win]
    n = TOL["median_rows"]
    worst = {k: round(max(float(np.median([q[k] for q in rows[i:i + n]])) for i in range(max(1, len(rows) - n + 1))), 2)
             for k in rows[0]}
    final["hangs_from_sleeve"] = {"ok": bool(hangs(worst)), **worst}

    parts = audit.get("parts", {})
    joints = audit.get("joints_referencing_parts", [])
    monotone = all(b1 >= b0 for b0, b1 in zip(formed[:-1], formed[1:]))
    final["physics_integrity"] = {
        "ok": (bool(parts)
               and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
               and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints)
               and monotone),
        "parts": parts, "joints": joints, "swaged_count_monotone": monotone}

    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: int(r.get("segs_formed", 0)) >= 1 and on_rod(r, trace[0]),
             lambda r: int(r.get("segs_formed", 0)) >= TOL["n_formed"] and on_rod(r, trace[0]),
             lambda r: up(r) and hangs(loads(r))]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t})
        t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None),
                   "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
