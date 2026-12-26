#!/usr/bin/env python3
"""Verifier of bearing-press-hidden-stub: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row:
bearing_pressed_mm (how far the bearing has gone down the bore from where it started), bearing_seated (latched).

Success = at the end the bearing is home (pressed at least 11.0 mm of its 11.5 mm: its underside within 0.5 mm of the
bore's floor) AND, for the last >= 1 s, it stays home, nothing of the robot or its tool touches it (a touch counts from
0.29 N, the bearing's weight), and it is still (pose finite differences: |v| < 1 cm/s) AND physics integrity (the bearing dynamic with gravity at the end; every joint
on it declared).

Stages (in order, each a state of the world): bearing pressed below the housing's face (8.5 mm in), bearing home, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"home_mm": 11.0, "flush_mm": 8.5, "still_lin_mps": 0.01, "hold_s": 1.0, "touch_N": 0.29}
STAGES = ["bearing below the face", "bearing home", "done"]


def pressed_mm(row, spec):
    return (spec["bearing"]["start_bottom_z"] - float(row["parts"]["bearing"]["pos"][2])) * 1000.0


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the bearing that carry a force (0.29 N or more: the bearing's weight)."""
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if "bearing" in k.split("|") and ("tool:" in k or "robot:" in k) and ff >= TOL["touch_N"]:
            keys.append(k)
    return keys


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["bearing"]["pos"]) - np.array(r0["parts"]["bearing"]["pos"]))) / dt
    last = trace[-1]; final = {}
    d = pressed_mm(last, spec)
    final["bearing_home"] = {"ok": bool(d >= TOL["home_mm"]), "pressed_mm": round(d, 2), "home_at_mm": TOL["home_mm"]}
    tch = robot_on(last)
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r) or r.get("_v", 0.0) >= TOL["still_lin_mps"] or pressed_mm(r, spec) < TOL["home_mm"]:
            hold_ok = False; bad = {"t": r["t"], "pressed_mm": round(pressed_mm(r, spec), 2), "contacts": robot_on(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: pressed_mm(r, spec) >= TOL["flush_mm"], lambda r: pressed_mm(r, spec) >= TOL["home_mm"]]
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
