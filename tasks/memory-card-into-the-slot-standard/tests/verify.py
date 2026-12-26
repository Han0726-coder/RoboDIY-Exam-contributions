#!/usr/bin/env python3
"""Verifier of memory-card-into-the-slot: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: card_in_mm (the
card's top edge below the slot's face; negative: sticking out), card_clicked (it has been pushed to the click),
card_latched (the declared latch holds it).

Success = the card was pushed to the click AND it is latched (the latch holds it, its top edge 0.2-1.2 mm below the face)
AND it was never pushed with more than 40 N (the push of the robot and its tool on it, N of the 30 Hz contact log, as the
median over any 0.1 s) AND, for the last >= 1 s, it stays latched there and nothing of the robot or its
tool touches it (a touch counts from 0.5 N) AND physics integrity (the card dynamic with gravity at the end; every joint on it declared).

Stages (in order, each a state of the world): card pushed to the click, card latched, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"latched_in_mm": [0.2, 1.2], "max_force_N": 40.0, "force_window_s": 0.1, "touch_N": 0.5, "hold_s": 1.0}
STAGES = ["card pushed to the click", "card latched", "done"]


def robot_on(row):
    """The robot (or its tool) on the card: the contact pairs that touch it (F, all contact forces added up, from 0.5 N),
    and the push on it (N, the size of the vector sum averaged over the row's 1/30 s, added over the pairs). F reads up to
    1.5 times the push at the hard stop. A record from before platform 0.5.0 has no N: F, which is never smaller, stands in."""
    keys, push = [], 0.0
    for k, v in row.get("contacts", {}).items():
        if "card" in k.split("|") and ("tool:" in k or "robot:" in k):
            if float(v["F"]) >= TOL["touch_N"]: keys.append(k)
            push += float(v.get("N", v["F"]))
    return keys, push


def latched(row):
    d = float(row.get("card_in_mm", -99.0))
    return bool(row.get("card_latched")) and TOL["latched_in_mm"][0] <= d <= TOL["latched_in_mm"][1]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    final = {}
    t_c = next((r["t"] for r in trace if r.get("card_clicked")), None)
    final["clicked"] = {"ok": t_c is not None, "t": t_c, "max_in_mm": round(max(float(r.get("card_in_mm", -99)) for r in trace), 3)}
    final["latched"] = {"ok": latched(trace[-1]), "card_in_mm": trace[-1].get("card_in_mm"), "latch_on": bool(trace[-1].get("card_latched"))}
    fs = [robot_on(r)[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["not_forced"] = {"ok": bool(peak <= TOL["max_force_N"]), "peak_median_push_N": round(peak, 2)}
    tch = robot_on(trace[-1])[0]
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r)[0] or not latched(r):
            hold_ok = False; bad = {"t": r["t"], "latched": latched(r), "contacts": robot_on(r)[0]}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("card_clicked")), latched]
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
