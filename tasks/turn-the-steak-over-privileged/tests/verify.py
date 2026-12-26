#!/usr/bin/env python3
"""Verifier of turn-the-steak-over: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = at the end the steak is turned over (the normal of its raw face more than 155 deg from up: its seared side faces
up) AND it lies flat in the skillet (its centre within the floor's radius minus 30 mm of the skillet's axis, its lowest
point at most 6 mm above the floor's top) AND over the whole episode it touched nothing but the skillet, the robot and its
tools AND the skillet was always less than 30 mm from its first place and tilted less than 5 deg AND, for the last >= 1 s, nothing of the robot or
its tool touches the steak or the skillet and the steak is still (|v| < 1 cm/s) AND physics integrity (parts dynamic with
gravity; no undeclared joint). A touch counts from 0.5 N (F: the squeeze of two jaws would cancel in N): the simulator also
lists pairs that are only near each other, with 0 N, such as the steak and the stove through the skillet's 4 mm floor.

Stages (in order, each a state of the world): steak lifted (its centre 30 mm above the floor), past vertical (its raw
face's normal pointing below horizontal), turned over and flat in the skillet, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"flipped_deg": 155.0, "inset_mm": 30.0, "flat_mm": 6.0, "pan_move_mm": 30.0, "pan_tilt_deg": 5.0, "still_lin_mps": 0.01,
       "hold_s": 1.0, "lifted_mm": 30.0, "touch_N": 0.5}
STAGES = ["steak lifted", "past vertical", "turned over and flat in the skillet", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def touching(row, part):
    out = set()
    for k, f in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if f["F"] < TOL["touch_N"]:
            continue
        if part in (a, b):
            out.add(b if a == part else a)
    return out


def geom(row, spec):
    T, Pn = spec["steak"], spec["pan"]; st = row["parts"]["steak"]; pn = row["parts"]["pan"]
    R = rot(st["quat_wxyz"]); c = np.asarray(st["pos"], float) + R @ np.array([0.0, 0.0, T["t"] / 2])
    nz = float(R[2, 2]); low = c[2] - (T["D"] / 2 * math.sqrt(max(0.0, 1 - nz * nz)) + T["t"] / 2 * abs(nz))
    floor = pn["pos"][2] + Pn["base_t"]
    r = math.hypot(c[0] - pn["pos"][0], c[1] - pn["pos"][1])
    return nz, c, low - floor, r


def flat_in(row, spec):
    nz, c, low, r = geom(row, spec)
    return (math.degrees(math.acos(max(-1.0, min(1.0, nz)))) > TOL["flipped_deg"] and r <= spec["pan"]["floor_r"] - TOL["inset_mm"] / 1000
            and low <= TOL["flat_mm"] / 1000)


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    first, last = trace[0], trace[-1]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["steak"]["pos"]) - np.array(r0["parts"]["steak"]["pos"]))) / dt
    nz, c, low, r = geom(last, spec)
    ang = math.degrees(math.acos(max(-1.0, min(1.0, nz))))
    preds = {"flipped": {"ok": ang > TOL["flipped_deg"], "raw_face_normal_from_up_deg": round(ang, 1)},
             "in_pan": {"ok": bool(r <= spec["pan"]["floor_r"] - TOL["inset_mm"] / 1000 and low <= TOL["flat_mm"] / 1000),
                        "centre_from_axis_mm": round(1000 * r, 1), "lowest_point_above_floor_mm": round(1000 * low, 1)}}
    forb = {}
    for row in trace:
        for n in touching(row, "steak"):
            if not (n == "pan" or n.startswith(("robot:", "tool:"))):
                forb.setdefault(n, row["t"])
    preds["stayed_in_pan"] = {"ok": not forb, "forbidden_contacts_first_t": forb}
    p0 = first["parts"]["pan"]["pos"]
    dp = max(math.hypot(row["parts"]["pan"]["pos"][0] - p0[0], row["parts"]["pan"]["pos"][1] - p0[1]) for row in trace) * 1000
    pt = max(math.degrees(math.acos(max(-1.0, min(1.0, rot(row["parts"]["pan"]["quat_wxyz"])[2, 2])))) for row in trace)
    preds["pan_ok"] = {"ok": bool(dp < TOL["pan_move_mm"] and pt < TOL["pan_tilt_deg"]), "max_moved_mm": round(dp, 1), "max_tilt_deg": round(pt, 2)}
    tf = last["t"]; win = [row for row in trace if row["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for row in win:
        rob = sorted({f"{n}|{c_}" for n in ("steak", "pan") for c_ in touching(row, n) if c_.startswith(("robot:", "tool:"))})
        if rob or row.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": row["t"], "robot_or_tool": rob, "v_mps": round(row.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    conds = [lambda row: geom(row, spec)[1][2] - (row["parts"]["pan"]["pos"][2] + spec["pan"]["base_t"]) >= TOL["lifted_mm"] / 1000,
             lambda row: geom(row, spec)[0] < 0.0, lambda row: flat_in(row, spec)]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((row["t"] for row in trace if row["t"] >= t_prev and cond(row)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
