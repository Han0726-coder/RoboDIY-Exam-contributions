#!/usr/bin/env python3
"""Verifier of pizza-service-clear-plate-cover: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the pizza lies on the pizza board (touching nothing else; its centre within 40 mm of the board's centre; its
underside -3..+12 mm from the board's top; tilted less than 10 deg) AND the dome stands on the board over it (touching
nothing but the board; its rim -2..+4 mm from the board's top; tilted less than 5 deg; covering: the horizontal distance
dome-pizza plus the pizza's radius at most the dome's inner radius, 167 mm) AND, for the last >= 1 s, all of this holds,
nothing of the robot or its tool touches the pizza or the dome and both are still (pose finite differences: |v| < 1 cm/s)
AND over the whole episode: the pizza touched nothing but the baking sheet, the board, the dome, the robot and its tools;
the baking sheet was never lifted (< 5 mm) or tipped (< 5 deg); the board never moved more than 30 mm or tipped more
than 5 deg; the dome touched nothing but the board, the side table, the pizza, the robot and its tools AND the board
was cleared first: before the pizza first touches the board, the dome was carried off it (>= 0.5 s touching only the
robot or its tools) and stood still on the side table, touching only it, for >= 1 s AND physics integrity (parts
dynamic with gravity; no undeclared joint).
A touch counts from 0.5 N: the simulator also lists pairs that are only near each other, with 0 N. The island under the
baking sheet does not count while the pizza lies within the sheet's outline: a pizza that falls back into the sheet can
reach the island through the simulated floor of the sheet, which is 2 mm thin.

Stages (in order, each a state of the world): dome off the board (carried, touching only the robot or its tools, its rim
>= 10 mm above the board's top), dome parked (on the side table, touching only it, still), pizza on the board, dome over
the pizza (covering it, its rim within 4 mm of the board's top), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"centre_mm": 40.0, "rest_lo_mm": -3.0, "rest_hi_mm": 12.0, "pizza_tilt_deg": 10.0, "dome_rim_lo_mm": -2.0,
       "dome_rim_hi_mm": 4.0, "dome_tilt_deg": 5.0, "dome_inner_r_mm": 167.0, "still_lin_mps": 0.01, "hold_s": 1.0,
       "sheet_rise_mm": 5.0, "sheet_tilt_deg": 5.0, "board_shift_mm": 30.0, "board_tilt_deg": 5.0, "lifted_mm": 10.0,
       "contact_N": 0.5, "carried_s": 0.5, "parked_s": 1.0}
ALLOWED = ("tray", "board", "dome", "pizza", "tool:", "robot:")       # what the pizza may touch during the episode
DOME_ALLOWED = ("board", "side_table", "pizza", "tool:", "robot:")   # what the dome may touch during the episode
STAGES = ["dome off the board", "dome parked", "pizza on the board", "dome over the pizza", "done"]


def tilt(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (x * x + y * y)))))


def touching(row, part):
    """Names of what `part` touches in this row (the pair contacts of the last 1/30 s) with at least 0.5 N."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and v.get("F", 0.0) >= TOL["contact_N"]:
            out.add(b if a == part else a)
    return out


def rests_only_on(row, part, base):
    """`part` touches `base` and nothing else. The base may show less than 0.5 N: older records list only the most loaded of
    the dome's 24 wall panels, and a light dome weighs 3.4 N."""
    return any(set(k.split("|")) == {part, base} for k in row.get("contacts", {})) and touching(row, part) <= {base}


def in_sheet(row, spec):
    """Does the whole pizza lie within the outline of the baking sheet (seen from above)?"""
    pz, tr, p = row["parts"]["pizza"]["pos"], row["parts"]["tray"], spec["pan"]
    w, x, y, z = tr["quat_wxyz"]; a = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    dx, dy = pz[0] - tr["pos"][0], pz[1] - tr["pos"][1]; r = spec["pizza"]["radius"] - p["flare"]
    return abs(dx * math.cos(a) + dy * math.sin(a)) + r <= p["lx"] / 2 and abs(dy * math.cos(a) - dx * math.sin(a)) + r <= p["ly"] / 2


def board_top(row, spec):
    return row["parts"]["board"]["pos"][2] + spec["board"]["t"]


def pizza_on_board(row, spec):
    pz, bd = row["parts"]["pizza"], row["parts"]["board"]
    exy = math.hypot(pz["pos"][0] - bd["pos"][0], pz["pos"][1] - bd["pos"][1]) * 1000
    dz = (pz["pos"][2] - spec["pizza"]["origin_above_underside"] - board_top(row, spec)) * 1000
    tl = tilt(pz["quat_wxyz"]); c = touching(row, "pizza")
    return {"ok": bool(rests_only_on(row, "pizza", "board") and exy <= TOL["centre_mm"] and TOL["rest_lo_mm"] <= dz <= TOL["rest_hi_mm"] and tl < TOL["pizza_tilt_deg"]),
            "touching": sorted(c), "centre_offset_mm": round(exy, 1), "underside_above_board_top_mm": round(dz, 1), "tilt_deg": round(tl, 2)}


def dome_over(row, spec, need_contacts=True):
    dm, pz = row["parts"]["dome"], row["parts"]["pizza"]
    dz = (dm["pos"][2] - board_top(row, spec)) * 1000; tl = tilt(dm["quat_wxyz"]); c = touching(row, "dome")
    dd = math.hypot(dm["pos"][0] - pz["pos"][0], dm["pos"][1] - pz["pos"][1]) * 1000
    r = spec["pizza"]["radius"] * 1000
    cov = dd + r <= TOL["dome_inner_r_mm"]
    rim = TOL["dome_rim_lo_mm"] <= dz <= TOL["dome_rim_hi_mm"] and tl < TOL["dome_tilt_deg"]
    return {"ok": bool(cov and rim and (rests_only_on(row, "dome", "board") or not need_contacts)), "touching": sorted(c),
            "rim_above_board_top_mm": round(dz, 1), "tilt_deg": round(tl, 2), "dome_pizza_xy_mm": round(dd, 1),
            "pizza_radius_mm": round(r, 1), "cover_margin_mm": round(TOL["dome_inner_r_mm"] - dd - r, 1)}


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
            if not n.startswith(ALLOWED) and not (n.startswith("house:countertop") and in_sheet(r, spec)):
                bad_pz.setdefault(n, r["t"])
    preds["pizza_clean"] = {"ok": not bad_pz, "forbidden_contacts_first_t": bad_pz}
    z0 = trace[0]["parts"]["tray"]["pos"][2]
    rise = max(r["parts"]["tray"]["pos"][2] - z0 for r in trace) * 1000; tt = max(tilt(r["parts"]["tray"]["quat_wxyz"]) for r in trace)
    preds["sheet_stays"] = {"ok": bool(rise < TOL["sheet_rise_mm"] and tt < TOL["sheet_tilt_deg"]), "max_rise_mm": round(rise, 1), "max_tilt_deg": round(tt, 2)}
    b0 = trace[0]["parts"]["board"]["pos"]
    sh = max(math.hypot(r["parts"]["board"]["pos"][0] - b0[0], r["parts"]["board"]["pos"][1] - b0[1]) for r in trace) * 1000
    tb = max(tilt(r["parts"]["board"]["quat_wxyz"]) for r in trace)
    preds["board_stays"] = {"ok": bool(sh < TOL["board_shift_mm"] and tb < TOL["board_tilt_deg"]), "max_shift_mm": round(sh, 1), "max_tilt_deg": round(tb, 2)}
    bad_dm = {}
    for r in trace:
        for n in touching(r, "dome"):
            if not n.startswith(DOME_ALLOWED):
                bad_dm.setdefault(n, r["t"])
    preds["dome_kept"] = {"ok": not bad_dm, "forbidden_contacts_first_t": bad_dm}
    t_pb = next((r["t"] for r in trace if "board" in touching(r, "pizza")), None)    # the pizza first touches the board
    before = [r for r in trace if t_pb is None or r["t"] < t_pb]
    carried = parked = best_c = best_p = 0.0
    for r0, r1 in zip(before[:-1], before[1:]):
        dt = r1["t"] - r0["t"]; c = touching(r1, "dome")
        carried = carried + dt if c and all(n.startswith(("tool:", "robot:")) for n in c) else 0.0
        parked = parked + dt if rests_only_on(r1, "dome", "side_table") and r1.get("_v_dome", 1.0) < TOL["still_lin_mps"] else 0.0
        best_c, best_p = max(best_c, carried), max(best_p, parked)
    off = bool(before) and "board" not in touching(before[-1], "dome")
    preds["board_cleared"] = {"ok": bool(t_pb is not None and best_c >= TOL["carried_s"] and off), "pizza_first_on_board_t": t_pb,
                              "longest_carry_before_s": round(best_c, 2), "dome_off_the_board_then": off}
    preds["dome_parked"] = {"ok": bool(t_pb is not None and best_p >= TOL["parked_s"]), "longest_still_on_side_table_before_s": round(best_p, 2)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    def off_board(r):
        c = touching(r, "dome")
        return bool(c) and all(n.startswith(("tool:", "robot:")) for n in c) and \
            r["parts"]["dome"]["pos"][2] - board_top(r, spec) >= TOL["lifted_mm"] / 1000
    conds = [off_board,
             lambda r: rests_only_on(r, "dome", "side_table") and r.get("_v_dome", 1.0) < TOL["still_lin_mps"],
             lambda r: pizza_on_board(r, spec)["ok"],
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
