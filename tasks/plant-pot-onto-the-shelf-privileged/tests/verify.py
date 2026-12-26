#!/usr/bin/env python3
"""Verifier of plant-pot-onto-the-shelf: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pot_lifted
(latched: it rose 10 mm), pot_tilt_deg (its axis from vertical), pot_tilt_max_deg, spilled (latched: tipped beyond
15 deg), pot_inside_shelf_mm (its foot's middle inside the shelf's nearest edge), pot_above_shelf_mm (its foot above
the shelf's top).

Success = at the end the pot stands on the shelf (its foot's middle at least 55 mm inside every edge of the shelf, so
its foot is wholly on it; its foot within 2 mm of the shelf's top; tilted at most 3 deg) AND it never tipped more than
15 deg (spilled) AND, for the last >= 1 s, nothing of the robot or its tool touches it (from 0.5 N), nothing is
attached, and it stays put (it moves at most 1 mm) AND physics integrity (the pot dynamic with gravity at the end; no
joint on it).

Stages (in order, each a state of the world): pot lifted (its whole foot 10 mm off the desk, tilted at most 15 deg: a pot
that only leans on its foot's edge is not lifted), pot on the shelf, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"edge_mm": 55.0, "shelf_z_mm": 2.0, "tilt_deg": 3.0, "spill_deg": 15.0, "still_mm": 1.0, "hold_s": 1.0, "touch_N": 0.5, "lift_mm": 10.0}
FOOT_R_MM = 55.0                              # the foot's radius
STAGES = ["pot lifted", "pot on the shelf", "done"]


def robot_on(row):
    """The robot's and its tool's contacts with the pot, from 0.5 N (F: the two jaws' forces cancel in N)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "pot" in k.split("|") and ("tool:" in k or "robot:" in k) and ff >= TOL["touch_N"]:
            keys.append(k)
    return keys


def pos(row):
    p = row.get("parts", {}).get("pot", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def lifted(row, z0):
    """The lowest point of the foot 10 mm above the desk (z0: the foot's height at the start), not spilled."""
    p, tilt = pos(row), float(row.get("pot_tilt_deg", 90.0))
    return (p is not None and tilt <= TOL["spill_deg"]
            and 1000.0 * (p[2] - z0) - FOOT_R_MM * math.sin(math.radians(tilt)) > TOL["lift_mm"])


def on_shelf(row):
    return (float(row.get("pot_inside_shelf_mm", -1e3)) >= TOL["edge_mm"] and abs(float(row.get("pot_above_shelf_mm", 1e3))) <= TOL["shelf_z_mm"]
            and float(row.get("pot_tilt_deg", 90.0)) <= TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["on_the_shelf"] = {"ok": on_shelf(last), **{k: last.get(k) for k in ("pot_inside_shelf_mm", "pot_above_shelf_mm", "pot_tilt_deg")}}
    tmax = max(float(r.get("pot_tilt_deg", 0.0)) for r in trace)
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
    start = pos(trace[0]); z0 = start[2] if start else 0.0
    conds = [lambda r: lifted(r, z0), on_shelf]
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
