#!/usr/bin/env python3
"""Verifier of screw-from-behind-the-card: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: screw_free
(latched: it rose 3 mm), screw_out (latched: its lowest point rose above the gap's top), screw_in_gap, screw_in_tray
(its middle inside the tray's walls, on or just above its floor), screw_low_z.

Success = at the end the screw lies in the parts tray AND it never touched the bench (dropped) AND, for the last >= 1
s, nothing of the robot or its tool touches it, nothing is attached, and it stays put (it moves at most 1 mm) AND
physics integrity (the screw dynamic with gravity at the end; only declared joints on it). A touch counts from 0.02 N:
less than the screw's weight (0.03 N), so a screw that only lies on the bench counts too. Over the tray no push of the bench
counts: the tray's floor is 2 mm thick, and a screw that falls into it from about 100 mm can feel the bench through it for one step.

Stages (in order, each a state of the world): screw out of the gap, screw in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"still_mm": 1.0, "hold_s": 1.0, "touch_N": 0.02}
TRAY_HALF = (0.040, 0.030)                    # the parts tray's outline: half its size in x and y (m)
STAGES = ["screw out of the gap", "screw in the tray", "done"]


def robot_on(row):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "screw" in k.split("|") and ("tool:" in k or "robot:" in k) and ff > TOL["touch_N"]:
            keys.append(k)
    return keys


def on_bench(row):
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if "screw" in names and ("bench" in names or "floor" in names) and (float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0) > TOL["touch_N"]:
            return True
    return False


def pos(row):
    p = row.get("parts", {}).get("screw", {}).get("pos")
    return None if p is None else [float(x) for x in p]


def over_tray(row, c):
    p = pos(row)
    return p is not None and abs(p[0] - c[0]) < TRAY_HALF[0] and abs(p[1] - c[1]) < TRAY_HALF[1]


def in_tray(row):
    return bool(row.get("screw_in_tray"))


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["screw_in_the_tray"] = {"ok": in_tray(last), **{k: last.get(k) for k in ("screw_in_gap", "screw_low_z")}}
    tray = json.loads((ep / "scene_spec.json").read_text())["tray"]["center_xy"]
    hit = next((r["t"] for r in trace if on_bench(r) and not over_tray(r, tray)), None)
    final["never_dropped"] = {"ok": hit is None, "first_t": hit}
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
    conds = [lambda r: bool(r.get("screw_out")) or in_tray(r), in_tray]       # it can also leave by the gap's low end, below the tops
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
