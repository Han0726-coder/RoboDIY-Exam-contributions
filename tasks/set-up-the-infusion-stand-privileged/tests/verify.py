#!/usr/bin/env python3
"""Verifier of set-up-the-infusion-stand: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on the
record the robot service wrote. scene.py's extra_state() describes the numbers in every trace row.

Success = at the end the spike is through the marked port of the green-banded bottle down to its collar, upright, the air vent is
open, the clamp's roller has occluded the tube, the cap disc and the sleeve lie in the waste bin and the two other bottles are closed
AND the bare spike was never touched by anything but the bottle AND the clear chamber and the bottle were never loaded above
their limits AND the other bottles were never touched AND nothing loose ever touched the trolley or the floor AND, for the last >= 1
s, nothing of the robot or its tool touches any part and they stay put AND physics integrity.

Stages (in order, each a state of the world that holds at or after the stage before it): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"collar_up_mm": 1.5, "set_tilt_deg": 3.0, "vent_open_deg": 25.0, "roller_left_mm": 1.5, "bin_xy_mm": 45.0, "bin_up_mm": 60.0,
       "other_caps_moved_mm": 1.0, "other_bottles_N": 1.0, "chamber_N": 6.0, "neck_N": 150.0, "spike_touch_N": 0.05, "force_window_s": 0.1,
       "still_mm": 2.0, "hold_s": 1.0, "dropped_N": 0.05}
STAGES = ["cap disc in the waste bin", "sleeve in the waste bin", "spike through the marked port", "air vent open", "roller at tube occlusion", "done"]
OTHERS = ("other_cap0", "other_cap1")
LOOSE = ("cap", "sleeve", "set", "vent") + OTHERS     # the parts that may never touch the trolley or the floor
PARTS = LOOSE + ("roller",)


def pairs(row):
    for k, v in row.get("contacts", {}).items():
        yield k.split("|"), float(v["N"]) if isinstance(v, dict) else 1.0


def is_robot(n):
    return n.startswith(("tool:", "robot:"))


def num(row, key):
    v = row.get(key); return 1e3 if v is None else float(v)


def in_bin(r, k):
    return bool(abs(num(r, k + "_bin_dx_mm")) <= TOL["bin_xy_mm"] and abs(num(r, k + "_bin_dy_mm")) <= TOL["bin_xy_mm"] and -2.0 <= num(r, k + "_bin_up_mm") <= TOL["bin_up_mm"])


def over_bin(r, k):
    """Is the part's middle inside the bin's outline? A part that drops in can sink through the bin's 3 mm floor for a step or two
    and touch the trolley under it: that is not dropped."""
    return abs(num(r, k + "_bin_dx_mm")) <= TOL["bin_xy_mm"] and abs(num(r, k + "_bin_dy_mm")) <= TOL["bin_xy_mm"]


def cap_in_bin(r):
    return bool(r.get("cap_freed") and in_bin(r, "cap"))


def sleeve_in_bin(r):
    return bool(r.get("sleeve_off") and in_bin(r, "sleeve"))


def spiked(r):
    return bool(r.get("in_port") and abs(num(r, "collar_up_mm")) <= TOL["collar_up_mm"] and num(r, "set_tilt_deg") <= TOL["set_tilt_deg"])


def vent_open(r):
    return num(r, "vent_deg") >= TOL["vent_open_deg"] and r.get("vent_deg") is not None


def clamp_closed(r):
    return abs(num(r, "to_pinch_mm")) <= TOL["roller_left_mm"]


def others_closed(r):
    return num(r, "other_caps_moved_mm") <= TOL["other_caps_moved_mm"]


PLACED = {"spike_through_the_port": (spiked, ("in_port", "collar_", "set_")), "air_vent_open": (vent_open, ("vent_",)), "clamp_closed": (clamp_closed, ("roller_", "to_pinch_")),
          "cap_disc_in_the_bin": (cap_in_bin, ("cap_",)), "sleeve_in_the_bin": (sleeve_in_bin, ("sleeve_",)), "other_bottles_closed": (others_closed, ("other_",))}


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    final = {name: {"ok": bool(f(last)), **{k: v for k, v in last.items() if k.startswith(keys)}} for name, (f, keys) in PLACED.items()}
    for part, metric, limit in (("vent_hinge", "vent_stop_N", 20.0), ("sleeve_wall", "sleeve_squeeze_N", 42.0), ("roller_axle", "axle_N", 42.0)):
        peak = max(sorted(num(row, metric) for row in trace[i:i + 3])[1] for i in range(len(trace) - 2))
        final[part + "_whole"] = {"ok": peak <= limit and part not in last.get("broken", {}), "peak_median": peak, "limit": limit}
    # loads: medians over any 0.1 s (one-step spikes do not break anything)
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    med = lambda fs: [float(np.median(fs[i:i + n])) for i in range(len(fs) - n + 1)]   # noqa: E731
    p = max(med([num(r, "chamber_N") for r in trace])); final["chamber_whole"] = {"ok": bool(p <= TOL["chamber_N"]), "peak_median_force_N": round(p, 2)}
    # on what stands fixed, the smaller of the contact force and the net force at the wrist counts in each row: the sizes of the contact
    # forces of a part that sits tight add up to far more than the arm pushes with
    wrist = [num(r, "wrist_N") for r in trace]
    other = [max((f for q, f in pairs(r) if any(is_robot(x) for x in q) and any(x == "other bottle" or x in OTHERS for x in q)), default=0.0) for r in trace]
    for name, force, lim in (("neck_whole", [num(r, "neck_N") for r in trace], "neck_N"), ("other_bottles_untouched", other, "other_bottles_N")):
        m = med([min(f, w) for f, w in zip(force, wrist)]); k = int(np.argmax(m)); w = trace[k:k + n]
        final[name] = {"ok": bool(m[k] <= TOL[lim]), "peak_median_force_N": round(m[k], 2), "t": w[0]["t"], "contact_N_then": round(float(np.median(force[k:k + n])), 2),
                       "wrist_N_then": round(float(np.median(wrist[k:k + n])), 2), "peak_median_contact_N": round(max(med(force)), 2)}
    spike = med([num(r, "spike_N") for r in trace])
    i = int(np.argmax(spike))
    final["spike_sterile"] = {"ok": spike[i] <= TOL["spike_touch_N"], "peak_median_N": spike[i], "t": trace[i]["t"]}
    dropped = {}
    recent = {part: [0.0, 0.0] for part in LOOSE}
    for r in trace:
        floor_load = dict.fromkeys(LOOSE, 0.0)
        for names, force in pairs(r):
            for part in names:
                if part not in floor_load:
                    continue
                if "floor" in names or ("trolley" in names and not (part in ("cap", "sleeve") and over_bin(r, part))):
                    floor_load[part] = max(floor_load[part], force)
        for part, force in floor_load.items():
            recent[part].append(force)
            if sorted(recent[part])[1] > TOL["dropped_N"]:
                dropped.setdefault(part, r["t"])
            recent[part].pop(0)
    final["nothing_dropped"] = {"ok": not dropped, "first_t": dropped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    moved = {p: max(1000.0 * math.dist(r["parts"][p]["pos"], win[0]["parts"][p]["pos"]) for r in win) for p in PARTS}
    for r in win:
        on = ["|".join(p) for p, f in pairs(r) if f > 0.005 and any(is_robot(x) for x in p) and any(x in PARTS for x in p)]
        off = [k for k, (f, _) in PLACED.items() if not f(r)]
        if on or off or r.get("attached"):
            bad = {"t": r["t"], "contacts": on, "attached": r.get("attached"), "not_in_place": off}; break
    final["released_and_still_1s"] = {"ok": bool(span >= TOL["hold_s"] - 0.04 and bad is None and max(moved.values()) <= TOL["still_mm"]),
                                      "window_s": round(span, 3), "moved_max_mm": round(max(moved.values()), 2), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": set(parts) == set(PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], (cap_in_bin, sleeve_in_bin, spiked, vent_open, clamp_closed)):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
