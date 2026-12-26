#!/usr/bin/env python3
"""Verifier of ribbon-cable-out-of-connector: judges the recorded live episode from its files, with no learned judge
and nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: latch_deg (how far
the latch has opened), latch_max_deg, unlocked (latched: it has opened 70 deg, and the connector let go of the cable),
cable_out_mm (how far the cable has come out of the housing), cable_max_mm, torn (latched: the cable moved more than
1 mm while the connector still clamped it).

Success = the latch opened (70 deg or more, at some time) AND at the end the cable is 10 mm or more out of the housing
AND it was never torn AND, for the last >= 1 s, nothing of the robot or its tool touches the latch (from 0.1 N) or the
cable (from 0.2 N), nothing is attached, and the cable stays put (moves <= 1 mm) AND physics integrity (the latch and the
cable dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): latch open, cable out (and not torn), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"open_deg": 70.0, "out_mm": 10.0, "torn_mm": 1.0, "still_mm": 1.0, "hold_s": 1.0,
       "touch_N": {"latch": 0.1, "cable": 0.2}}      # the parts' weights
STAGES = ["latch open", "cable out", "done"]


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the latch or the cable that count as a touch."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(p in names and ff >= n for p, n in TOL["touch_N"].items()) and any(x.startswith(("tool:", "robot:")) for x in names):
            keys.append(k)
    return keys


def opened(row):
    return bool(row.get("unlocked")) or float(row.get("latch_max_deg", 0.0)) >= TOL["open_deg"]


def out(row):
    return float(row.get("cable_out_mm", 0.0)) >= TOL["out_mm"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["latch_opened"] = {"ok": any(opened(r) for r in trace), "latch_max_deg": max(float(r.get("latch_max_deg", 0.0)) for r in trace),
                             "latch_deg_end": last.get("latch_deg")}
    final["cable_out"] = {"ok": bool(out(last)), "cable_out_mm": last.get("cable_out_mm")}
    torn = next((r for r in trace if r.get("torn")), None)
    final["not_torn"] = {"ok": torn is None, "torn_at_s": None if torn is None else torn["t"],
                         "cable_out_mm_then": None if torn is None else torn.get("cable_out_mm")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = win[0]["parts"]["cable"]["pos"]
    moved = 0.0
    for r in win:
        moved = max(moved, 1000.0 * math.dist(r["parts"]["cable"]["pos"], p0))
        if robot_on(r) or r.get("attached") or not out(r):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "cable_out": out(r)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [opened, lambda r: out(r) and not r.get("torn")]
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
