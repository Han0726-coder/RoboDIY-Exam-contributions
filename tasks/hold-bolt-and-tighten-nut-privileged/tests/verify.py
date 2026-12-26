#!/usr/bin/env python3
"""Verifier of hold-bolt-and-tighten-nut: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: nut_tight_deg
(the nut's turn on the bolt, + = the tightening way; 540 = seated), nut_seated, nut_max_deg, bolt_turned_deg.

A touch counts from 0.5 N on the bolt and from 0.08 N (its weight) on the nut (`F`: the two jaws of a squeeze cancel in
`N`).

Success = at the end the nut is seated (within 3 deg of its seat, 540 deg the tightening way on the bolt) AND nothing
of either arm or its tool touches the nut or the bolt in the last row AND, for the last >= 1 s, the nut stays seated and
nothing of either arm touches the nut or the bolt AND physics integrity (the nut and the bolt dynamic with gravity at
the end; every joint on them declared).

Stages (in order, each a state of the world): nut turning (90 deg the tightening way), nut seated, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"seat_deg": 540.0, "seated_tol_deg": 3.0, "turning_deg": 90.0, "hold_s": 1.0, "touch_N": {"nut": 0.08, "bolt": 0.5}}
STAGES = ["nut turning", "nut seated", "done"]


def robot_on(row):
    """Contact pairs of either arm (or its tool) with the nut or the bolt that count as a touch; the left arm's
    bodies are named robot:L.<link> / tool:L.<tool>."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(n in names and ff >= lim for n, lim in TOL["touch_N"].items()) and ("tool:" in k or "robot:" in k):
            keys.append(k)
    return keys


def seated(row):
    return float(row.get("nut_tight_deg", 0.0)) >= TOL["seat_deg"] - TOL["seated_tol_deg"]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["nut_seated"] = {"ok": bool(seated(last)), "nut_tight_deg": last.get("nut_tight_deg"),
                           "max_deg": round(max(float(r.get("nut_tight_deg", 0.0)) for r in trace), 2),
                           "bolt_turned_deg": last.get("bolt_turned_deg")}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "contacts": tch}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("attached") or not seated(r):
            hold_ok = False; bad = {"t": r["t"], "nut_tight_deg": r.get("nut_tight_deg"), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("nut_tight_deg", 0.0)) >= TOL["turning_deg"], seated]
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
