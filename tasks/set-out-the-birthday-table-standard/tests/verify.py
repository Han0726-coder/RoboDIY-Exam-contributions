#!/usr/bin/env python3
"""Verifier of set-out-the-birthday-table: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. scene.py's extra_state() describes the numbers in every trace
row (where each part is, relative to where it belongs).

Success = at the end the cover stands on the mat, the ring in the sink tray, the candle in the birthday colour in the
holder on the cake, the cork on the saucer, the bottle upright and the muffin tray on the open door, out of the oven AND
the robot and its tool never pushed on the cake with more than 10 N, the bottle never tipped over 30 deg, the muffin tray never
touched by the robot itself nor pushed or pulled by the tool with more than 30 N, the oven's hot walls and rack never
touched AND no part ever dropped on the counter or the floor AND, for the last >= 1 s, everything is in its place, nothing
of the robot or its tool touches any part, nothing is attached, and the parts stay put AND physics integrity (every part dynamic with gravity; only declared joints on them).

Stages (in order, each a state of the world that holds at or after the stage before it): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"mat_r_mm": 14.0, "mat_up_mm": 1.5, "cover_tilt_deg": 2.0,
       "sink_xy_mm": 20.0, "sink_up_mm": 5.0, "ring_tilt_deg": 5.0,
       "hole_r_mm": 3.0, "hole_up_mm": 3.0, "candle_tilt_deg": 10.0,
       "saucer_r_mm": 50.0, "saucer_up_mm": [-2.0, 30.0], "bottle_end_deg": 10.0, "bottle_max_deg": 30.0,
       "tray_out_mm": 5.0, "tray_front_mm": 0.0, "tray_up_mm": 3.0, "tray_tilt_deg": 5.0, "bend_N": 30.0,
       "cake_N": 10.0, "force_window_s": 0.1, "still_mm": 2.0, "hold_s": 1.0,
       "touch_N": 0.5, "light_touch_N": 0.07}   # a touch counts from here; the candle and the cork weigh only 0.08 N
STAGES = ["cover on the mat", "ring in the sink tray", "candle in the holder", "cork on the saucer", "muffin tray on the door", "done"]
PARTS = ("cover", "ring", "candle", "cork", "bottle", "tray")
LIGHT = ("candle", "cork")
RING_H_MM = 60.0
LOOSE = ("cover", "ring", "candle", "cork", "tray")   # may never touch the counter or the floor (the bottle stands on the counter)


def pairs(row, key="F"):
    """The contact pairs of a row: F = all contact forces of the two bodies added up (a touch), N = the push of one on the
    other (records from before platform 0.5.0 have no N: F, which is never smaller)."""
    for k, v in row.get("contacts", {}).items():
        yield k.split("|"), float(v.get(key, v.get("F", 1.0))) if isinstance(v, dict) else 1.0


def is_robot(n):
    return n.startswith(("tool:", "robot:"))


def touch(part):
    return TOL["light_touch_N" if part in LIGHT else "touch_N"]


def robot_on(row, names, own_only=False):
    """Pairs in which the robot or its tool touches one of the named parts; own_only: the robot's own links and stock
    fingers, not a printed tool."""
    who = (lambda x: x.startswith("robot:") or x == "tool:T00") if own_only else is_robot
    return ["|".join(n) for n, f in pairs(row) if any(p in n and f >= touch(p) for p in names) and any(who(x) for x in n)]


def push_on(row, names):
    """How hard the robot and its tool push on the named bodies (N, added over the pairs)."""
    return sum(f for n, f in pairs(row, "N") if any(p in n for p in names) and any(is_robot(x) for x in n))


def median_peak(values):
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    return max(float(np.median(values[i:i + n])) for i in range(len(values) - n + 1))


def num(row, key):
    v = row.get(key); return 1e3 if v is None else float(v)


def cover_on_mat(r):
    return bool(num(r, "cover_mat_r_mm") <= TOL["mat_r_mm"] and abs(num(r, "cover_mat_up_mm")) <= TOL["mat_up_mm"] and num(r, "cover_tilt_deg") <= TOL["cover_tilt_deg"])


def ring_in_sink(r):
    """The ring looks the same upside down: its lower edge is the one that is down."""
    dx, dy, up, tilt = (num(r, "ring_" + k) for k in ("sink_dx_mm", "sink_dy_mm", "sink_up_mm", "tilt_deg"))
    if 90.0 < tilt <= 180.0:
        w, x, y, z = r["parts"]["ring"]["quat_wxyz"]; h = RING_H_MM
        dx, dy, up, tilt = dx + 2 * h * (x * z + w * y), dy + 2 * h * (y * z - w * x), up + h * (1 - 2 * (x * x + y * y)), 180.0 - tilt
    return bool(abs(dx) <= TOL["sink_xy_mm"] and abs(dy) <= TOL["sink_xy_mm"] and abs(up) <= TOL["sink_up_mm"] and tilt <= TOL["ring_tilt_deg"])


def candle_in_holder(r):
    return bool(num(r, "candle_hole_r_mm") <= TOL["hole_r_mm"] and abs(num(r, "candle_hole_up_mm")) <= TOL["hole_up_mm"] and num(r, "candle_tilt_deg") <= TOL["candle_tilt_deg"])


def cork_on_saucer(r):
    lo, hi = TOL["saucer_up_mm"]
    return bool(num(r, "cork_saucer_r_mm") <= TOL["saucer_r_mm"] and lo <= num(r, "cork_saucer_up_mm") <= hi)


def tray_on_door(r):
    return bool(num(r, "tray_moved_mm") < 900.0 and float(r.get("tray_back_out_mm", -1e3)) >= TOL["tray_out_mm"] and float(r.get("tray_front_on_mm", -1e3)) >= TOL["tray_front_mm"]
                and abs(num(r, "tray_up_mm")) <= TOL["tray_up_mm"] and num(r, "tray_tilt_deg") <= TOL["tray_tilt_deg"])


PLACED = {"cover_on_the_mat": (cover_on_mat, "cover_"), "ring_in_the_sink_tray": (ring_in_sink, "ring_"), "candle_in_the_holder": (candle_in_holder, "candle_"),
          "cork_on_the_saucer": (cork_on_saucer, "cork_"), "muffin_tray_on_the_door": (tray_on_door, "tray_")}


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    final = {name: {"ok": f(last), **{k: v for k, v in last.items() if k.startswith(key)}} for name, (f, key) in PLACED.items()}
    peak = median_peak([push_on(r, ("cake", "flower")) for r in trace])
    final["cake_not_pressed"] = {"ok": bool(peak <= TOL["cake_N"]), "peak_median_force_N": round(peak, 2)}
    tmax = max(num(r, "bottle_tilt_deg") for r in trace)
    final["bottle_standing"] = {"ok": bool(num(last, "bottle_tilt_deg") <= TOL["bottle_end_deg"] and tmax <= TOL["bottle_max_deg"]), "end_deg": last.get("bottle_tilt_deg"), "max_deg": round(tmax, 2)}
    burned = sorted({k for r in trace for k in robot_on(r, ("tray",), own_only=True)})
    pull = median_peak([push_on(r, ("tray",)) for r in trace])
    final["muffin_tray_only_by_a_tool"] = {"ok": bool(not burned and pull <= TOL["bend_N"]), "robot_contacts": burned, "peak_median_force_N": round(pull, 2)}
    hot = sorted({"|".join(n) for r in trace for n, f in pairs(r) if ("oven" in n or "oven rack" in n) and any(is_robot(x) for x in n) and f >= TOL["touch_N"]})
    final["hot_oven_untouched"] = {"ok": not hot, "contacts": hot}
    dropped = {}
    for r in trace:
        for names, f in pairs(r):
            for p in names:
                if f >= touch(p) and ((p in LOOSE and ("counter" in names or "floor" in names)) or (p == "bottle" and "floor" in names)):
                    dropped.setdefault(p, r["t"])
    final["nothing_dropped"] = {"ok": not dropped, "first_t": dropped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    moved = {p: max(1000.0 * math.dist(r["parts"][p]["pos"], win[0]["parts"][p]["pos"]) for r in win) for p in PARTS}
    for r in win:
        on = robot_on(r, PARTS); off = [k for k, (f, _) in PLACED.items() if not f(r)]
        if on or off or r.get("attached"):
            bad = {"t": r["t"], "contacts": on, "attached": r.get("attached"), "not_in_place": off}; break
    final["released_and_still_1s"] = {"ok": bool(span >= TOL["hold_s"] - 0.04 and bad is None and max(moved.values()) <= TOL["still_mm"]),
                                      "window_s": round(span, 3), "moved_mm": {k: round(v, 2) for k, v in moved.items()}, "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    stages, t_prev = [], 0.0
    for name, (cond, _) in zip(STAGES[:-1], PLACED.values()):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
