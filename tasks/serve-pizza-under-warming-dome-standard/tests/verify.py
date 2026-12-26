#!/usr/bin/env python3
"""Verifier of serve-pizza-under-warming-dome: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

A touch counts from 0.5 N. Success = the pizza lies on the pizza board (touching nothing else; its centre within 40 mm of
the board's centre; its underside -3..+12 mm from the board's top; tilted less than 10 deg) AND the dome stands on the board over it (touching
nothing but the board; its rim -2..+4 mm from the board's top; tilted less than 5 deg; covering: the horizontal distance
dome-pizza plus the pizza's radius at most 170 mm) AND, for the last >= 1 s, all of this holds,
nothing of the robot or its tool touches the pizza or the dome and both are still (pose finite differences: |v| < 1 cm/s)
AND over the whole episode: the pizza touched nothing but the baking sheet, the board, the dome, the robot and its tools;
the baking sheet was never lifted (< 5 mm) or tipped (< 5 deg); the board never moved more than 30 mm or tipped more
than 5 deg; the dome never touched the floor AND physics integrity (parts dynamic with gravity; no undeclared joint).

Stages (in order, each a state of the world): pizza lifted (its underside >= 10 mm above where it started, clear of the
sheet), pizza on the board, dome lifted (its rim >= 10 mm above the side table), dome over the pizza (covering it, its
rim within 4 mm of the board's top), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md (cover_mm: the dome's inner radius is 167 mm across its flats and 168.4 mm
# in its corners, and the pizza is not quite round: a dome that stands flat round it can read up to about 169 mm)
TOL = {"centre_mm": 40.0, "rest_lo_mm": -3.0, "rest_hi_mm": 12.0, "pizza_tilt_deg": 10.0, "dome_rim_lo_mm": -2.0,
       "dome_rim_hi_mm": 4.0, "dome_tilt_deg": 5.0, "cover_mm": 170.0, "still_lin_mps": 0.01, "hold_s": 1.0,
       "sheet_rise_mm": 5.0, "sheet_tilt_deg": 5.0, "board_shift_mm": 30.0, "board_tilt_deg": 5.0, "lifted_mm": 10.0,
       "contact_N": 0.5}
ALLOWED = ("tray", "board", "dome")                                   # what the pizza may touch, besides the robot and its tools
STAGES = ["pizza lifted", "pizza on the board", "dome lifted", "dome over the pizza", "done"]


def tilt(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def touching(row, part):
    """Names of what `part` touches in this row (the pair contacts of the last 1/30 s). A touch counts from 0.5 N: a pair that
    is only within the contact offset is listed with 0 N."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and v.get("F", 0.0) >= TOL["contact_N"]:
            out.add(b if a == part else a)
    return out


def board_top(row, spec):
    return row["parts"]["board"]["pos"][2] + spec["board"]["t"]


def pizza_on_board(row, spec):
    pz, bd = row["parts"]["pizza"], row["parts"]["board"]
    exy = math.hypot(pz["pos"][0] - bd["pos"][0], pz["pos"][1] - bd["pos"][1]) * 1000
    dz = (pz["pos"][2] - spec["pizza"]["origin_above_underside"] - board_top(row, spec)) * 1000
    tl = tilt(pz["quat_wxyz"]); c = touching(row, "pizza")
    return {"ok": bool(c == {"board"} and exy <= TOL["centre_mm"] and TOL["rest_lo_mm"] <= dz <= TOL["rest_hi_mm"] and tl < TOL["pizza_tilt_deg"]),
            "touching": sorted(c), "centre_offset_mm": round(exy, 1), "underside_above_board_top_mm": round(dz, 1), "tilt_deg": round(tl, 2)}


def dome_over(row, spec, need_contacts=True):
    dm, pz = row["parts"]["dome"], row["parts"]["pizza"]
    dz = (dm["pos"][2] - board_top(row, spec)) * 1000; tl = tilt(dm["quat_wxyz"]); c = touching(row, "dome")
    dd = math.hypot(dm["pos"][0] - pz["pos"][0], dm["pos"][1] - pz["pos"][1]) * 1000
    r = spec["pizza"]["radius"] * 1000
    cov = dd + r <= TOL["cover_mm"]
    rim = TOL["dome_rim_lo_mm"] <= dz <= TOL["dome_rim_hi_mm"] and tl < TOL["dome_tilt_deg"]
    return {"ok": bool(cov and rim and (c == {"board"} or not need_contacts)), "touching": sorted(c),
            "rim_above_board_top_mm": round(dz, 1), "tilt_deg": round(tl, 2), "dome_pizza_xy_mm": round(dd, 1),
            "pizza_radius_mm": round(r, 1), "cover_margin_mm": round(TOL["cover_mm"] - dd - r, 1)}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):                 # speeds by finite differences of the logged poses
        dt = max(r1["t"] - r0["t"], 1e-6)
        for k in ("pizza", "dome"):
            r1["_v_" + k] = float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt
    last = trace[-1]
    preds = {"pizza_on_board": pizza_on_board(last, spec), "dome_over_pizza": dome_over(last, spec)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if not (pizza_on_board(r, spec)["ok"] and dome_over(r, spec)["ok"]) or r.get("_v_pizza", 0.0) >= TOL["still_lin_mps"] \
                or r.get("_v_dome", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False
            bad = {"t": r["t"], "pizza_touching": sorted(touching(r, "pizza")), "dome_touching": sorted(touching(r, "dome")),
                   "pizza_v_mps": round(r.get("_v_pizza", 0.0), 4), "dome_v_mps": round(r.get("_v_dome", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    bad_pz = {}
    for r in trace:
        for n in touching(r, "pizza"):
            if n not in ALLOWED and not n.startswith(("tool:", "robot:")):
                bad_pz.setdefault(n, r["t"])
    preds["pizza_clean"] = {"ok": not bad_pz, "forbidden_contacts_first_t": bad_pz}
    z0 = trace[0]["parts"]["tray"]["pos"][2]
    rise = max(r["parts"]["tray"]["pos"][2] - z0 for r in trace) * 1000; tt = max(tilt(r["parts"]["tray"]["quat_wxyz"]) for r in trace)
    preds["sheet_stays"] = {"ok": bool(rise < TOL["sheet_rise_mm"] and tt < TOL["sheet_tilt_deg"]), "max_rise_mm": round(rise, 1), "max_tilt_deg": round(tt, 2)}
    b0 = trace[0]["parts"]["board"]["pos"]
    sh = max(math.hypot(r["parts"]["board"]["pos"][0] - b0[0], r["parts"]["board"]["pos"][1] - b0[1]) for r in trace) * 1000
    tb = max(tilt(r["parts"]["board"]["quat_wxyz"]) for r in trace)
    preds["board_stays"] = {"ok": bool(sh < TOL["board_shift_mm"] and tb < TOL["board_tilt_deg"]), "max_shift_mm": round(sh, 1), "max_tilt_deg": round(tb, 2)}
    fl = sorted({n for r in trace for n in touching(r, "dome") if n == "floor" or n.startswith("house:floor")})
    preds["dome_never_dropped"] = {"ok": not fl, "floor_contacts": fl}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    p0 = trace[0]["parts"]["pizza"]["pos"][2]; ttop = spec["table"]["top_z"]
    conds = [lambda r: r["parts"]["pizza"]["pos"][2] - p0 >= TOL["lifted_mm"] / 1000 and "tray" not in touching(r, "pizza"),
             lambda r: pizza_on_board(r, spec)["ok"],
             lambda r: r["parts"]["dome"]["pos"][2] - ttop >= TOL["lifted_mm"] / 1000,
             lambda r: dome_over(r, spec, need_contacts=False)["ok"]]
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
