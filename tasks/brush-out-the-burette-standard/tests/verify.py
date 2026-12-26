#!/usr/bin/env python3
"""Verifier of brush-out-the-burette: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: wall_force_N (the
robot's and its tool's force on the tube's inner wall in that tick), tcp_in_bore_m (the working point's distance from the
tube's axis), brushed (latched: how many residue cells have been touched) and cells (how many there are). The residue band
is cut into 12 sectors round the bore (sector k: 30k to 30(k+1) deg from world +x) and rows of about 5 mm; a cell is brushed
when the robot or its tool touches the inner wall with more than 0.2 N while the working point is within the bore off the
axis in that sector's direction, the touch within 45 deg of that direction and the touch's lowest point in that row.

Success = at least 90 % of the residue cells brushed AND the robot and its tool never pushed the tube with more than 80 N
(the push N of the contact rows, averaged over 1/30 s, as the median over any 0.1 s) AND physics integrity (the tube dynamic with gravity at the end; every joint
on it declared: the clamp's grip).

Stages (in order, each a state of the world): into the bore (a touch of the inner wall with the working point within the bore, 5 mm below the rim),
half the residue brushed, all brushed (90 %), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"brushed_frac": 0.90, "force_N": 80.0, "force_window_s": 0.1, "half_frac": 0.50, "into_bore_mm": 5.0, "touch_N": 0.2}
STAGES = ["into the bore", "half the residue brushed", "all brushed", "done"]


def frac(row):
    return float(row.get("brushed", 0)) / max(1.0, float(row.get("cells", 1)))


def push(row):
    """The push (N) of the robot and its tool on the tube in a row (records older than platform 0.5.0 have only F, never less)."""
    return sum(float(v.get("N", v["F"])) for k, v in row.get("contacts", {}).items()
               if "tube" in k.split("|") and any(n.startswith(("tool:", "robot:")) for n in k.split("|")))


def in_bore(row, tb):
    f = row.get("wall_force_N", row.get("tube_force_N", 0.0))      # tube_force_N: records older than the inner-wall rule
    return row.get("tcp_in_bore_m", 1.0) <= tb["bore_r"] + 0.001 and row["tcp"][2] <= tb["rim_z"] - TOL["into_bore_mm"] / 1000.0 and f > TOL["touch_N"]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    tb = spec["tube"]; first, last = trace[0], trace[-1]; final = {}
    final["brushed"] = {"ok": frac(last) >= TOL["brushed_frac"], "cells_brushed": last.get("brushed"), "cells": last.get("cells"),
                        "fraction": round(frac(last), 3)}
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    fs = [push(r) for r in trace]
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["gentle"] = {"ok": bool(peak <= TOL["force_N"]), "peak_median_push_N": round(peak, 2), "max_tick_push_N": round(max(fs), 2)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: in_bore(r, tb), lambda r: frac(r) >= TOL["half_frac"], lambda r: frac(r) >= TOL["brushed_frac"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    tf = last["t"]
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
