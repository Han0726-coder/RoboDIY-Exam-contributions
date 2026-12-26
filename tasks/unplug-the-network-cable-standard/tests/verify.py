#!/usr/bin/env python3
"""Verifier of unplug-the-network-cable: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: plug_out_mm (how
far the blue plug has come out of its jack, along -x), plug_up_mm, plug_tilt_deg, latch_N (the robot's push on the
latch pad), latch_pressed, jack_floor_N (the plug's push on the jack's floor, averaged over the last 1/30 s).

Success = at the end the blue plug is out of its jack (at least 20 mm out) and lies on the bench (touching it) AND the
jack's floor never carried more than 50 N (median over any 0.1 s) AND, for the last >= 1 s, nothing of the robot or its
tool touches the plug (from 0.39 N, its weight) and it is still (|v| < 1 cm/s, |w| < 0.2 rad/s) AND physics integrity (the plug dynamic with gravity at the end; every
joint on it declared; no suction joint left on).

Stages (in order, each a state of the world): latch pressed, plug out (16 mm: its front clear of the jack), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 20.0, "clear_mm": 16.0, "jack_N": 50.0, "jack_window_s": 0.1, "touch_N": 0.39, "bench_contact_N": 0.01, "still_lin_mps": 0.01, "still_ang_rps": 0.20,
       "hold_s": 1.0}
STAGES = ["latch pressed", "plug out", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff >= TOL["touch_N"]:
            keys.append(k)
    return keys


def on_bench(row):
    return any("plug" in k.split("|") and "bench" in k.split("|") and isinstance(v, dict) and float(v.get("F", 0.0)) > TOL["bench_contact_N"]
               for k, v in row.get("contacts", {}).items())


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        p0, p1 = np.array(r0["parts"]["plug"]["pos"]), np.array(r1["parts"]["plug"]["pos"])
        q0, q1 = np.array(r0["parts"]["plug"]["quat_wxyz"]), np.array(r1["parts"]["plug"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(p1 - p0)) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    out = float(last.get("plug_out_mm", 0.0)); recent = [r for r in trace if r["t"] >= last["t"] - 0.2]
    final["plug_out_on_bench"] = {"ok": bool(out >= TOL["out_mm"] and any(on_bench(r) for r in recent)), "plug_out_mm": out,
                                  "touching_bench": bool(any(on_bench(r) for r in recent)), "plug_up_mm": last.get("plug_up_mm")}
    load = [float(r.get("jack_floor_N", 0.0)) for r in trace]; n = int(round(TOL["jack_window_s"] * 30))
    med = [float(np.median(load[i:i + n])) for i in range(len(load) - n + 1)]            # over 0.1 s (3 rows)
    t_j = next((trace[i + n - 1]["t"] for i, m in enumerate(med) if m > TOL["jack_N"]), None)
    final["jack_not_overloaded"] = {"ok": bool(max(med) <= TOL["jack_N"]), "max_median_N": round(max(med), 2), "first_over_t": t_j,
                                    "max_single_row_N": round(max(load), 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("plug",))
        if k_ or float(r.get("plug_out_mm", 0.0)) < TOL["out_mm"] or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "plug_out_mm": r.get("plug_out_mm"), "lin": r.get("_lin"), "ang": r.get("_ang")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("latch_pressed")), lambda r: float(r.get("plug_out_mm", 0.0)) >= TOL["clear_mm"]]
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
