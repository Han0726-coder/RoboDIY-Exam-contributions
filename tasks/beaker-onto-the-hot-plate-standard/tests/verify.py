#!/usr/bin/env python3
"""Verifier of beaker-onto-the-hot-plate: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: bk_lifted
(latched: its bottom's middle rose 10 mm; not judged), bk_tilt_deg (its axis from vertical), bk_tilt_max_deg, spilled (latched: tipped beyond
10 deg), bk_plate_r_mm (its bottom's middle from the hot plate's centre), bk_above_plate_mm (its bottom above the hot
plate's top), bk_low_z (the lowest point of its bottom).

Success = at the end the beaker stands on the hot plate (its bottom's middle within 30 mm of the plate's centre, its
bottom within 2 mm of the plate's top, tilted at most 3 deg) AND it never tipped more than 10 deg (spilled) AND, for the
last >= 1 s, nothing of the robot or its tool touches it (a touch counts from 0.5 N), nothing is attached, and it stays put (it moves at most 1 mm)
AND physics integrity (the beaker dynamic with gravity at the end; no joint on it).

Stages (in order, each a state of the world): beaker lifted (all of it 10 mm off the bench), beaker on the hot plate, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"plate_r_mm": 30.0, "plate_z_mm": 2.0, "tilt_deg": 3.0, "spill_deg": 10.0, "still_mm": 1.0, "hold_s": 1.0, "touch_N": 0.5, "lift_mm": 10.0}
BENCH_Z = 0.80
STAGES = ["beaker lifted", "beaker on the hot plate", "done"]


def robot_on(row):
    keys = []                                  # F, not N: the pushes of two jaws that still hold it would cancel in N
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "beaker" in k.split("|") and ("tool:" in k or "robot:" in k) and ff >= TOL["touch_N"]:
            keys.append(k)
    return keys


def pos(row):
    p = row.get("parts", {}).get("beaker", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def lifted(row):
    """Its lowest point, not its middle: tipped on its edge the middle rises too."""
    return float(row.get("bk_low_z", 0.0)) >= BENCH_Z + TOL["lift_mm"] / 1000.0


def on_plate(row):
    return (float(row.get("bk_plate_r_mm", 1e3)) <= TOL["plate_r_mm"] and abs(float(row.get("bk_above_plate_mm", 1e3))) <= TOL["plate_z_mm"]
            and float(row.get("bk_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["on_the_hot_plate"] = {"ok": on_plate(last), **{k: last.get(k) for k in ("bk_plate_r_mm", "bk_above_plate_mm", "bk_tilt_deg")}}
    tmax = max(float(r.get("bk_tilt_deg", 0.0)) for r in trace)
    final["never_spilled"] = {"ok": tmax <= TOL["spill_deg"] and not any(r.get("spilled") for r in trace), "tilt_max_deg": round(tmax, 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = pos(win[0]); drift = 0.0
    for r in win:
        p = pos(r)
        if p0 is not None and p is not None:
            drift = max(drift, 1000.0 * math.dist(p, p0))
        if robot_on(r) or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached")}; break
    if drift > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(drift, 2), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lifted, on_plate]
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
