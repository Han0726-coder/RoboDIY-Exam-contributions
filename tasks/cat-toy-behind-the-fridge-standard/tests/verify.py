#!/usr/bin/env python3
"""Verifier of cat-toy-behind-the-fridge: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The pet bed's outline comes from its bounds measured when the
scene was built (in the first rows of the trace), moved with the bed.

Success = at the end the toy touches only the pet bed (released: nothing of the robot or its tool) AND its centre lies
inside the bed's outline shrunk by 30 mm AND, for the last >= 1 s, it is still (|v| < 1 cm/s) and touches only the bed
AND at some moment the whole toy was out of the gap (its footprint east of the fridge's open side) AND over the whole
episode the toy touched nothing but the floor, the walls, the doors, the fridge, the pet bed, the robot and its tools (not
the water line) AND the robot and its tools never touched the water line AND physics integrity (parts dynamic with
gravity; no undeclared joint). The record also lists pairs that are only near each other (0 N): a touch of the line by the
robot or a tool counts from 0.5 N, a touch of the toy from 0.19 N (just under its weight, 0.196 N).

Stages (in order, each a state of the world): toy in sight (its centre 20 mm east of the fridge's open side), out of the
gap (its whole footprint east of it), lifted (its underside 50 mm above the floor), in the bed, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bed_margin_mm": 30.0, "still_lin_mps": 0.01, "hold_s": 1.0, "in_sight_mm": 20.0, "lifted_mm": 50.0,
       "line_touch_N": 0.5, "toy_touch_N": 0.19}
STAGES = ["toy in sight", "out of the gap", "lifted", "in the bed", "done"]
ALLOWED = ("house:floor", "house:wall", "house:door", "house:fridge", "fridge", "floor", "pet_bed", "robot:", "tool:")


def touching(row, part, min_N):
    """The names that touch `part` with at least min_N."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and v["F"] >= min_N:
            out.add(b if a == part else a)
    return out


def toy_on(row):
    """What the toy touches; the bed that carries it counts at any force (its weight may be shared or flicker)."""
    return touching(row, "toy", TOL["toy_touch_N"]) | (touching(row, "toy", 0.0) & {"pet_bed"})


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def footprint_min_x(st, T):
    yw = yaw_of(st["quat_wxyz"]); c, s = abs(math.cos(yw)), abs(math.sin(yw))
    return st["pos"][0] - (c * T["L"] / 2 + s * T["W"] / 2)


class Bed:
    def __init__(self, trace):
        g = next((r["geom"]["pet_bed"] for r in trace[:5] if isinstance(r.get("geom"), dict) and isinstance(r["geom"].get("pet_bed"), dict)
                  and "lo" in r["geom"]["pet_bed"]), None) or {"lo": [-0.352, -0.265, -0.03], "hi": [0.352, 0.265, 0.155]}
        self.lo, self.hi = np.array(g["lo"]), np.array(g["hi"])

    def inside(self, row):
        b = np.asarray(row["parts"]["pet_bed"]["pos"], float); p = row["parts"]["toy"]["pos"]; m = TOL["bed_margin_mm"] / 1000
        lo, hi = b + self.lo, b + self.hi
        return bool(lo[0] + m <= p[0] <= hi[0] - m and lo[1] + m <= p[1] <= hi[1] - m)


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    T = spec["toy"]; ex = spec["fridge_open_x"]; B = Bed(trace); last = trace[-1]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["toy"]["pos"]) - np.array(r0["parts"]["toy"]["pos"]))) / dt
    c = toy_on(last)
    preds = {"in_bed": {"ok": c == {"pet_bed"}, "touching": sorted(c)},
             "inside": {"ok": B.inside(last), "toy_xy": np.round(last["parts"]["toy"]["pos"][:2], 4).tolist(), "margin_mm": TOL["bed_margin_mm"]}}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        cr = toy_on(r)
        if cr != {"pet_bed"} or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "touching": sorted(cr), "v_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    t_out = next((r["t"] for r in trace if footprint_min_x(r["parts"]["toy"], T) > ex), None)
    preds["retrieved"] = {"ok": t_out is not None, "first_out_t": t_out, "fridge_open_side_x": ex}
    forb = {}
    for r in trace:
        for n in toy_on(r):
            if not n.startswith(ALLOWED):
                forb.setdefault(n, r["t"])
    preds["clean"] = {"ok": not forb, "forbidden_contacts_first_t": forb}
    line = {}
    for r in trace:
        for n in touching(r, "water_line", TOL["line_touch_N"]):
            if n.startswith(("robot:", "tool:")):
                line.setdefault(n, r["t"])
    preds["line_untouched"] = {"ok": not line, "robot_or_tool_contacts_first_t": line}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    conds = [lambda r: r["parts"]["toy"]["pos"][0] > ex + TOL["in_sight_mm"] / 1000,
             lambda r: footprint_min_x(r["parts"]["toy"], T) > ex,
             lambda r: r["parts"]["toy"]["pos"][2] >= spec["floor_z"] + TOL["lifted_mm"] / 1000,
             lambda r: B.inside(r) and toy_on(r) == {"pet_bed"}]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
