#!/usr/bin/env python3
"""Verifier of thaw-the-frozen-cells: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. scene.py's extra_state() describes the numbers in every trace
row (where each part is, relative to where it belongs).

Success = at the end the stopper sits in the dewar, the marked tube stands in the thaw block's free well with its lid open,
the flask stands on the cork mat, the petri dish stands open where it stood, its lid on the bench beside it AND the dish
never came off its mat, the flask never tipped, the neighbours were never pushed hard, none of the stopper, the tube, the
flask and the dish ever touched the bench or the floor AND, for the last >= 1 s, nothing of the robot or its tool touches
any part, nothing is attached, and all stay put AND physics integrity (every part dynamic with gravity; only declared joints).

Stages (in order, each a state of the world that holds at or after the stage before it): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"stopper_up_mm": 2.0, "stopper_off_mm": 4.0, "stopper_tilt_deg": 2.0,
       "well_mm": 2.0, "seat_mm": 2.0, "tube_tilt_deg": 5.0, "lid_open_deg": 90.0,
       "flask_up_mm": 1.0, "flask_off_mm": 25.0, "flask_tilt_deg": 3.0, "spill_deg": 20.0,
       "platelid_off_mm": 95.0, "platelid_up_mm": 3.0, "dish_moved_mm": 15.0, "dish_tilt_deg": 5.0, "dish_lift_mm": 2.0,
       "neighbour_N": 15.0, "force_window_s": 0.1, "still_mm": 1.0, "hold_s": 1.0, "dropped_N": 0.05}
STAGES = ["stopper off the dewar", "marked tube in the thaw block", "stopper back in the dewar", "flask on the cork mat", "tube open", "dish open", "done"]
PARTS = ("stopper", "cryotube", "snaplid", "flask", "dish", "platelid")
NEIGHBOURS = ("dewar neighbour", "block neighbour", "bath neighbour")


def pairs(row):
    for k, v in row.get("contacts", {}).items():
        yield k.split("|"), float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0


def robot_on(row, names):
    """Contact pairs of the robot or its tool with any of `names` that carry a force (> 5 mN), and their sum (N)."""
    hits = [("|".join(n), f) for n, f in pairs(row) if any(p in n for p in names) and any(x.startswith(("tool:", "robot:")) for x in n) and f > 0.005]
    return [h[0] for h in hits], sum(h[1] for h in hits)


def num(row, key):
    v = row.get(key); return 1e3 if v is None else float(v)


def dewar_closed(r):
    return bool(abs(num(r, "stopper_lift_mm")) <= TOL["stopper_up_mm"] and num(r, "stopper_off_mm") <= TOL["stopper_off_mm"] and num(r, "stopper_tilt_deg") <= TOL["stopper_tilt_deg"])


def tube_in_well(r):
    return bool(num(r, "tube_well_mm") <= TOL["well_mm"] and abs(num(r, "tube_above_seat_mm")) <= TOL["seat_mm"] and num(r, "tube_tilt_deg") <= TOL["tube_tilt_deg"])


def tube_open(r):
    return bool(tube_in_well(r) and r.get("tube_lid_popped") and r.get("tube_lid_deg") is not None and float(r["tube_lid_deg"]) > TOL["lid_open_deg"])


def flask_on_mat(r):
    return bool(abs(num(r, "flask_above_mat_mm")) <= TOL["flask_up_mm"] and num(r, "flask_off_mm") <= TOL["flask_off_mm"] and num(r, "flask_tilt_deg") <= TOL["flask_tilt_deg"])


def dish_open(r):
    return bool(r.get("platelid_off_mm") is not None and float(r["platelid_off_mm"]) >= TOL["platelid_off_mm"] and num(r, "platelid_above_bench_mm") <= TOL["platelid_up_mm"]
                and num(r, "dish_moved_mm") <= TOL["dish_moved_mm"] and num(r, "dish_tilt_deg") <= TOL["dish_tilt_deg"] and num(r, "dish_lift_mm") <= TOL["dish_lift_mm"])


PLACED = {"dewar_closed": (dewar_closed, ("stopper_",)), "tube_in_the_thaw_block": (tube_in_well, ("tube_",)), "tube_open": (tube_open, ("tube_lid",)),
          "flask_on_the_cork_mat": (flask_on_mat, ("flask_",)), "dish_open_lid_beside_it": (dish_open, ("dish_", "platelid_"))}


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    final = {name: {"ok": f(last), **{k: v for k, v in last.items() if k.startswith(keys)}} for name, (f, keys) in PLACED.items()}
    lift = max(num(r, "dish_lift_mm") for r in trace); tilt = max(num(r, "flask_tilt_deg") for r in trace)
    final["dish_stays_down"] = {"ok": bool(lift <= TOL["dish_lift_mm"]), "max_lift_mm": round(lift, 2)}
    final["flask_never_tipped"] = {"ok": bool(tilt <= TOL["spill_deg"]), "max_tilt_deg": round(tilt, 2)}
    # pushes on the tubes and flasks that stay: a median over any 0.1 s (one-step spikes do not count)
    fs = [robot_on(r, NEIGHBOURS)[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max(float(np.median(fs[i:i + n])) for i in range(len(fs) - n + 1))
    final["neighbours_left_alone"] = {"ok": bool(peak <= TOL["neighbour_N"]), "peak_median_force_N": round(peak, 2)}
    dropped = {}
    for r in trace:
        for names, f in pairs(r):
            if f > TOL["dropped_N"] and ("bench" in names or "floor" in names):
                for p in PARTS:
                    if p in names and not (p == "platelid" and "bench" in names):       # its lid belongs on the bench
                        dropped.setdefault(p, r["t"])
    final["nothing_dropped"] = {"ok": not dropped, "first_t": dropped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    moved = {p: max(1000.0 * math.dist(r["parts"][p]["pos"], win[0]["parts"][p]["pos"]) for r in win) for p in PARTS}
    for r in win:
        on, _ = robot_on(r, PARTS); off = [k for k, (f, _) in PLACED.items() if not f(r)]
        if on or off or r.get("attached"):
            bad = {"t": r["t"], "contacts": on, "attached": r.get("attached"), "not_in_place": off}; break
    final["released_and_still_1s"] = {"ok": bool(span >= TOL["hold_s"] - 0.04 and bad is None and max(moved.values()) <= TOL["still_mm"]),
                                      "window_s": round(span, 3), "moved_mm": {k: round(v, 2) for k, v in moved.items()}, "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("stopper_off")), tube_in_well, dewar_closed, flask_on_mat, tube_open, dish_open]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
