#!/usr/bin/env python3
"""Verifier of blue-book-from-packed-shelf: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the blue book lies on the desk (touching only the desk; its centre off the shelf: more than 20 mm in front of
the shelf's front or more than 50 mm beside its sides, and within the desk's free area x 2.50..3.25, y -4.65..-3.12;
lying flat: its cover normal within 15 deg of vertical) AND, for the last >= 1 s, it touches only the desk, nothing of
the robot or its tool touches it and it is still (pose finite differences: |v| < 1 cm/s) AND every other book stays in
the shelf (at the end it touches only the shelf and other books, moved < 25 mm, tilted < 12 deg: a neighbour can lean up
to 11 deg into the empty place) AND over the whole episode the blue book touched nothing but the shelf, the other books,
the desk, the robot and its tools (a brush against the robot's pedestal or the tool station is allowed) AND physics
integrity (parts dynamic with gravity; no undeclared joint). A touch counts from 0.5 N: F, all contact forces of the pair
added up, because the two jaws of a grip cancel in N.

Stages (in order, each a state of the world): blue book pulled out (its centre >= 40 mm in front of where it stood),
out of the shelf (its centre off the shelf), on the desk (touching only the desk, off the shelf), lying flat (on the desk,
flat), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"front_off_mm": 20.0, "side_off_mm": 50.0, "desk_x": [2.50, 3.25], "desk_y": [-4.65, -3.12], "flat_deg": 15.0,
       "still_lin_mps": 0.01, "hold_s": 1.0, "neighbour_move_mm": 25.0, "neighbour_tilt_deg": 12.0, "pulled_mm": 40.0,
       "touch_N": 0.5}
OK_TOUCH = ("shelf_", "book_", "blue_book", "house:desk", "tool:", "robot:", "pedestal", "station")
STAGES = ["blue book pulled out", "out of the shelf", "on the desk", "lying flat", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def flat_deg(q):
    return math.degrees(math.acos(min(1.0, abs(rot(q)[2, 1]))))       # the cover normal (local y) from vertical


def touching(row, part):
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and v["F"] >= TOL["touch_N"]:
            out.add(b if a == part else a)
    return out


def off_shelf(row, sh):
    x, y = row["parts"]["blue_book"]["pos"][:2]
    return bool(x > sh["x_front"] + TOL["front_off_mm"] / 1000 or abs(y - sh["y_c"]) > sh["inner_w"] / 2 + TOL["side_off_mm"] / 1000)


def on_desk(row, sh):
    c = touching(row, "blue_book"); x, y = row["parts"]["blue_book"]["pos"][:2]
    zone = TOL["desk_x"][0] <= x <= TOL["desk_x"][1] and TOL["desk_y"][0] <= y <= TOL["desk_y"][1]
    return bool(c) and all(n.startswith("house:desk") for n in c) and off_shelf(row, sh) and zone


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    sh = spec["shelf"]; others = [b["name"] for b in spec["books"] if b["name"] != "blue_book"]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["blue_book"]["pos"]) - np.array(r0["parts"]["blue_book"]["pos"]))) / dt
    last = trace[-1]; b = last["parts"]["blue_book"]; c = touching(last, "blue_book")
    x, y = b["pos"][:2]
    preds = {"on_desk": {"ok": on_desk(last, sh), "touching": sorted(c), "centre_xy": [round(x, 4), round(y, 4)], "off_shelf": off_shelf(last, sh)},
             "flat": {"ok": bool(flat_deg(b["quat_wxyz"]) < TOL["flat_deg"]), "cover_normal_from_vertical_deg": round(flat_deg(b["quat_wxyz"]), 2)}}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        cr = touching(r, "blue_book")
        if not cr or not all(n.startswith("house:desk") for n in cr) or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "touching": sorted(cr), "v_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    worst, badn = 0.0, {}
    for n in others:
        p0, p1 = np.array(trace[0]["parts"][n]["pos"]), np.array(last["parts"][n]["pos"])
        d = float(np.linalg.norm(p1 - p0)) * 1000; worst = max(worst, d); tl = tilt(last["parts"][n]["quat_wxyz"])
        cs = touching(last, n)
        if d >= TOL["neighbour_move_mm"] or tl >= TOL["neighbour_tilt_deg"] or not all(k.startswith(("shelf_", "book_", "blue_book")) for k in cs):
            badn[n] = {"moved_mm": round(d, 1), "tilt_deg": round(tl, 1), "touching": sorted(cs)}
    preds["neighbours_stay"] = {"ok": not badn, "worst_move_mm": round(worst, 1), "failed": badn}
    forb = {}
    for r in trace:
        for n in touching(r, "blue_book"):
            if not n.startswith(OK_TOUCH):
                forb.setdefault(n, r["t"])
    preds["clean"] = {"ok": not forb, "forbidden_contacts_first_t": forb}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    x0 = trace[0]["parts"]["blue_book"]["pos"][0]
    conds = [lambda r: r["parts"]["blue_book"]["pos"][0] - x0 >= TOL["pulled_mm"] / 1000,
             lambda r: off_shelf(r, sh),
             lambda r: on_desk(r, sh),
             lambda r: on_desk(r, sh) and flat_deg(r["parts"]["blue_book"]["quat_wxyz"]) < TOL["flat_deg"]]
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
