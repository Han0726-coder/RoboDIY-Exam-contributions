#!/usr/bin/env python3
"""Verifier of make-the-breakfast-tray: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. scene.py's extra_state() describes the numbers in every trace
row (where each part is, relative to where it belongs).

Success = at the end the infuser stands in the drip bowl, the lid sits on the teapot, the slice lies on the plate, the
brown egg in the egg cup, the cap in the bin (its crimp let go) and the spoon on the tray AND the egg was never squeezed
harder than its shell takes AND the carafe never tipped over 10 deg and stands where it stood AND none of the parts ever
touched the counter or the floor AND, for the last >= 1 s, nothing of the robot or its tool touches any part, nothing is
attached, and they stay put AND physics integrity (every part dynamic with gravity; only declared joints on them).

Stages (in order, each a state of the world that holds at or after the stage before it): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bowl_r_mm": 35.0, "bowl_up_mm": 5.0, "infuser_tilt_deg": 15.0,
       "lid_rim_mm": 1.0, "lid_tilt_deg": 1.5, "lid_off_mm": 4.0,
       "plate_r_mm": 50.0, "plate_up_mm": 3.0,
       "egg_r_mm": 10.0, "egg_up_mm": 6.0, "egg_tilt_deg": 30.0, "force_window_s": 0.1,
       "bin_xy_mm": 50.0, "bin_up_mm": 45.0,
       "tray_x_mm": 140.0, "tray_y_mm": 210.0, "tray_up_mm": 25.0, "spill_deg": 10.0, "carafe_moved_mm": 30.0,
       "still_mm": 2.0, "hold_s": 1.0, "touch_N": 0.1}      # touch_N: a touch counts from here (the cap weighs 0.12 N)
STAGES = ["lid off the teapot", "infuser in the drip bowl", "lid back on the teapot", "toast on the plate", "egg in the egg cup",
          "cap in the bin", "spoon on the tray", "done"]
PARTS = ("lid", "infuser", "slice", "egg", "cap", "spoon", "carafe")
LOOSE = PARTS[:-1]                            # the parts that may never touch the counter or the floor


def pairs(row):
    for k, v in row.get("contacts", {}).items():
        yield k.split("|"), float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0


def robot_on(row, parts, least=0.005):
    """Contact pairs of the robot or its tool with the parts that carry at least this force (N), and their sum (N)."""
    hits = [("|".join(n), f) for n, f in pairs(row) if any(p in n for p in parts) and any(x.startswith(("tool:", "robot:")) for x in n) and f >= least]
    return [h[0] for h in hits], sum(h[1] for h in hits)


def num(row, key):
    v = row.get(key); return 1e3 if v is None else float(v)


def infuser_in_bowl(r):
    return bool(not r.get("infuser_inside", True) and num(r, "infuser_bowl_r_mm") <= TOL["bowl_r_mm"]
                and num(r, "infuser_above_bowl_mm") <= TOL["bowl_up_mm"] and num(r, "infuser_tilt_deg") <= TOL["infuser_tilt_deg"])


def lid_on(r):
    return bool(abs(num(r, "lid_above_rim_mm")) <= TOL["lid_rim_mm"] and num(r, "lid_tilt_deg") <= TOL["lid_tilt_deg"] and num(r, "lid_off_mm") <= TOL["lid_off_mm"])


def slice_on_plate(r):
    return bool(not r.get("slice_inside", True) and num(r, "slice_plate_r_mm") <= TOL["plate_r_mm"] and num(r, "slice_above_plate_mm") <= TOL["plate_up_mm"]
                and any("slice" in n and "plate" in n and f > 0.005 for n, f in pairs(r)))


def egg_in_cup(r):
    return bool(num(r, "egg_cup_r_mm") <= TOL["egg_r_mm"] and abs(num(r, "egg_cup_up_mm")) <= TOL["egg_up_mm"] and num(r, "egg_tilt_deg") < TOL["egg_tilt_deg"])


def cap_in_bin(r):
    return bool(r.get("cap_unseated") and abs(num(r, "cap_bin_dx_mm")) <= TOL["bin_xy_mm"] and abs(num(r, "cap_bin_dy_mm")) <= TOL["bin_xy_mm"]
                and -2.0 <= num(r, "cap_bin_up_mm") <= TOL["bin_up_mm"])


def spoon_on_tray(r):
    return bool(not r.get("spoon_inside", True) and abs(num(r, "spoon_tray_dx_mm")) <= TOL["tray_x_mm"] and abs(num(r, "spoon_tray_dy_mm")) <= TOL["tray_y_mm"]
                and num(r, "spoon_tray_up_mm") <= TOL["tray_up_mm"])


PLACED = {"infuser_in_the_drip_bowl": (infuser_in_bowl, "infuser_"), "lid_on_the_teapot": (lid_on, "lid_"), "slice_on_the_plate": (slice_on_plate, "slice_"),
          "egg_in_the_egg_cup": (egg_in_cup, "egg_"), "cap_in_the_bin": (cap_in_bin, "cap_"), "spoon_on_the_tray": (spoon_on_tray, "spoon_")}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    final = {name: {"ok": f(last), **{k: v for k, v in last.items() if k.startswith(key)}} for name, (f, key) in PLACED.items()}
    # the squeeze on the egg: a median over any 0.1 s (one-step spikes do not crack it)
    fs = [robot_on(r, ("egg",))[1] for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max(float(np.median(fs[i:i + n])) for i in range(len(fs) - n + 1))
    final["egg_not_cracked"] = {"ok": bool(peak <= float(spec["egg"]["crack_N"])), "peak_median_force_N": round(peak, 2)}
    tmax = max(num(r, "carafe_tilt_deg") for r in trace)
    final["carafe_not_spilled"] = {"ok": bool(tmax <= TOL["spill_deg"] and not last.get("spilled") and num(last, "carafe_moved_mm") <= TOL["carafe_moved_mm"]),
                                   "tilt_max_deg": round(tmax, 2), "moved_mm": last.get("carafe_moved_mm")}
    dropped = {}
    for r in trace:
        for names, f in pairs(r):
            if f >= TOL["touch_N"] and ("counter" in names or "floor" in names):
                for p in LOOSE:
                    if p in names:
                        dropped.setdefault(p, r["t"])
    final["nothing_dropped"] = {"ok": not dropped, "first_t": dropped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    moved = {p: max(1000.0 * math.dist(r["parts"][p]["pos"], win[0]["parts"][p]["pos"]) for r in win) for p in PARTS}
    for r in win:
        on, _ = robot_on(r, PARTS, TOL["touch_N"]); off = [k for k, (f, _) in PLACED.items() if not f(r)]
        if on or off or r.get("attached"):
            bad = {"t": r["t"], "contacts": on, "attached": r.get("attached"), "not_in_place": off}; break
    final["released_and_still_1s"] = {"ok": bool(span >= TOL["hold_s"] - 0.04 and bad is None and max(moved.values()) <= TOL["still_mm"]),
                                      "window_s": round(span, 3), "moved_mm": {k: round(v, 2) for k, v in moved.items()}, "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("lid_free")), infuser_in_bowl, lid_on, slice_on_plate, egg_in_cup, cap_in_bin, spoon_on_tray]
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
