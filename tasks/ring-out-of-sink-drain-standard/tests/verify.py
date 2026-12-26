#!/usr/bin/env python3
"""Verifier of ring-out-of-sink-drain: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the ring lies in the dish (its centre within 42 mm of the dish's centre, horizontally: anywhere inside its wall,
whose inner radius is 44 mm, a ring on edge against the wall included; its lowest point between 3 mm below the
dish's floor top and the dish's rim top; touching only the dish) AND it is out of the drain (its centre
above the sink's deck) AND, for the last >= 1 s, nothing of the robot or its tool touches it and it is still (pose finite
differences: |v| < 1 cm/s) AND the dish stayed in place (moved < 30 mm, tilted < 10 deg) AND the ring never touched the
floor AND physics integrity (parts dynamic with gravity; no undeclared joint). A touch counts from 0.04 N (F), a little less
than the lightest ring weighs (5 g: 0.049 N); a pair that is only near each other is listed with 0 N.

Stages (in order, each a state of the world): ring caught (its centre >= 10 mm above where it stood), out of the drain
(its centre above the deck), in the dish, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"centre_mm": 42.0, "below_floor_mm": 3.0, "still_lin_mps": 0.01, "hold_s": 1.0, "dish_shift_mm": 30.0, "dish_tilt_deg": 10.0,
       "caught_mm": 10.0, "touch_N": 0.04}
STAGES = ["ring caught", "out of the drain", "in the dish", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def touching(row, part):
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and v["F"] >= TOL["touch_N"]:
            out.add(b if a == part else a)
    return out


def in_dish(row, spec):
    P = spec["p"]; rg, ds = P["ring"], P["dish"]
    r, d = row["parts"]["ring"], row["parts"]["dish"]
    ax = rot(r["quat_wxyz"])[:, 2]
    low = r["pos"][2] - rg["r_out"] * math.sqrt(max(0.0, 1 - ax[2] ** 2)) - rg["h"] / 2 * abs(ax[2])
    base = d["pos"][2] - 0.0005
    dxy = math.hypot(r["pos"][0] - d["pos"][0], r["pos"][1] - d["pos"][1]) * 1000; dz = low - base
    c = touching(row, "ring")
    ok = dxy <= TOL["centre_mm"] and ds["floor"] - TOL["below_floor_mm"] / 1000 <= dz <= ds["h"] and c == {"dish"}
    return {"ok": bool(ok), "centre_offset_mm": round(dxy, 1), "lowest_point_above_dish_base_mm": round(dz * 1000, 1), "touching": sorted(c)}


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
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["ring"]["pos"]) - np.array(r0["parts"]["ring"]["pos"]))) / dt
    last = trace[-1]; deck = spec["p"]["deck"]["z1"]
    preds = {"ring_in_dish": in_dish(last, spec),
             "out_of_the_drain": {"ok": bool(last["parts"]["ring"]["pos"][2] > deck), "ring_z": round(last["parts"]["ring"]["pos"][2], 4), "deck_top_z": deck}}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        c = touching(r, "ring")
        if any(n.startswith(("tool:", "robot:")) for n in c) or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "touching": sorted(c), "v_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    d0 = trace[0]["parts"]["dish"]["pos"]
    sh = max(math.hypot(r["parts"]["dish"]["pos"][0] - d0[0], r["parts"]["dish"]["pos"][1] - d0[1]) for r in trace) * 1000
    tl = max(math.degrees(math.acos(max(-1.0, min(1.0, rot(r["parts"]["dish"]["quat_wxyz"])[2, 2])))) for r in trace)
    preds["dish_in_place"] = {"ok": bool(sh < TOL["dish_shift_mm"] and tl < TOL["dish_tilt_deg"]), "max_shift_mm": round(sh, 1), "max_tilt_deg": round(tl, 2)}
    fl = sorted({n for r in trace for n in touching(r, "ring") if n == "floor" or n.startswith("house:floor")})
    preds["never_dropped"] = {"ok": not fl, "floor_contacts": fl}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    z0 = trace[0]["parts"]["ring"]["pos"][2]
    conds = [lambda r: r["parts"]["ring"]["pos"][2] - z0 >= TOL["caught_mm"] / 1000, lambda r: r["parts"]["ring"]["pos"][2] > deck,
             lambda r: in_dish(r, spec)["ok"]]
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
