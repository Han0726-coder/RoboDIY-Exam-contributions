#!/usr/bin/env python3
"""Verifier of load-and-balance-the-centrifuge: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on
the record the robot service wrote. scene.py's extra_state() describes the numbers in every trace row (where each part is, in
the rotor's frame or in the rack; the states of the declared mechanisms).

Success = at the end the orange tube is shut and stands on the cushion of the bore opposite the blue tube, which stands in
a bore too, the yellow tube stands upright in the rack, the rotor lid lies on the rotor with its nut turned on to the seat, the
rotor's brake is off AND the rack, its other tubes and the brake button were never loaded harder than their limits, no tube ever
touched the bench or the floor, nor the rotor lid the floor AND, for the last >= 1 s, all of this holds, nothing of the robot or
its tool touches any part (the rotor among them), nothing is attached and all stay put AND physics integrity.

Stages (in order, each a state of the world that holds at or after the stage before it): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"cap_open_deg": 2.0, "cushion_mm": 1.5, "bore_off_mm": 2.0, "bore_angle_deg": 4.0, "well_off_mm": 7.0, "rack_up_mm": 2.0, "tube_tilt_deg": 12.0,
       "cover_up_mm": 0.5, "cover_off_mm": 2.0, "cover_tilt_deg": 1.0, "nut_deg": 20.0, "rack_N": 60.0, "neighbour_N": 15.0, "button_N": 34.0, "wall_N": 24.0, "crest_reverse_deg": 14.0,
       "crown_N": 21.0, "keeper_pull_N": 9.0, "keeper_park_deg": 18.0, "force_window_s": 0.1, "still_mm": 1.0, "hold_s": 1.0, "dropped_N": 0.05}
CLEAR_MM = 25.0                               # the rotor lid this far above its seat is off the rotor's stud
STAGES = ["rotor lid off", "orange tube shut", "orange tube opposite the balance", "yellow tube in the rack", "rotor lid screwed on", "brake released", "done"]
PARTS = ("rotor", "cover", "wingnut", "orange", "snapcap", "yellow", "balance")
TUBES = ("orange", "snapcap", "yellow", "balance")


def pairs(row):
    for k, v in row.get("contacts", {}).items():
        yield k.split("|"), float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0


def robot(n):
    return n.startswith(("tool:", "robot:"))


def robot_on(row, names):
    """Contact pairs of the robot or its tool with any of `names` that carry a force (> 5 mN), and their sum (N)."""
    hits = [("|".join(n), f) for n, f in pairs(row) if any(p in names for p in n) and any(robot(x) for x in n) and f > 0.005]
    return [h[0] for h in hits], sum(h[1] for h in hits)


def seated(t):
    return bool(abs(t["above_cushion_mm"]) <= TOL["cushion_mm"] and t["bore_off_mm"] <= TOL["bore_off_mm"] and t["bore_angle_deg"] <= TOL["bore_angle_deg"])


def orange_shut(r):
    return bool(r["cap_shut"] and abs(r["cap_deg"]) <= TOL["cap_open_deg"])


def orange_opposite(r):
    return bool(seated(r["orange"]) and seated(r["balance"]) and (r["orange"]["bore"] - r["balance"]["bore"]) % 8 == 4)


def yellow_in_rack(r):
    t = r["yellow"]
    return bool(t["well_off_mm"] <= TOL["well_off_mm"] and abs(t["above_rack_mm"]) <= TOL["rack_up_mm"] and t["tilt_deg"] <= TOL["tube_tilt_deg"])


def cover_on(r):
    return bool(abs(r["cover_up_mm"]) <= TOL["cover_up_mm"] and r["cover_off_mm"] <= TOL["cover_off_mm"] and r["cover_tilt_deg"] <= TOL["cover_tilt_deg"]
                and r["thread_on"] and r["nut_deg"] <= TOL["nut_deg"] and r["keeper_distance_deg"] >= TOL["keeper_park_deg"])


PLACED = {"orange_tube_shut": (orange_shut, ("cap_",)), "orange_opposite_the_balance": (orange_opposite, ("orange", "balance")), "yellow_in_the_rack": (yellow_in_rack, ("yellow",)),
          "rotor_lid_screwed_on": (cover_on, ("cover_", "nut_deg", "thread_on", "keeper_distance_deg")), "brake_released": (lambda r: bool(r["brake_released"]), ("brake_released",))}


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    required = ("crown_plus_N", "crown_minus_N", "keeper_pull_N", "keeper_distance_deg", "wall_N", "button_load_N", "neighbour_load_N", "crest_reverse_deg", "damage")
    if any(any(k not in row for k in required) for row in trace):
        return {"success": False, "predicates": {"damage_record_complete": {"ok": False}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]
    final = {name: {"ok": f(last), **{k: v for k, v in last.items() if k.startswith(keys)}} for name, (f, keys) in PLACED.items()}
    # Each 30 Hz sample integrates eight physics steps. Opposing jaws have separate pair resultants.
    def peak(values):
        return max(sorted(triple)[1] for triple in zip(values, values[1:], values[2:]))

    loads = {"rack_not_overloaded": ("rack_N", [r["contacts"].get("orange|rack", {}).get("N", 0.0) for r in trace]),
             "neighbours_left_alone": ("neighbour_N", [r["neighbour_load_N"] for r in trace]),
             "button_not_forced": ("button_N", [r["button_load_N"] for r in trace]),
             "sample_wall_intact": ("wall_N", [r["wall_N"] for r in trace])}
    faults = {k: t for r in trace for k, t in r["damage"].items()}
    for name, (limit, values) in loads.items():
        highest = peak(values)
        final[name] = {"ok": highest <= TOL[limit], "peak_median_force_N": round(highest, 3)}
    # Judge each crown's complete three-row history before taking the worse of the two.
    crown = max(peak([r[k] for r in trace]) for k in ("crown_plus_N", "crown_minus_N"))
    ear = peak([r["keeper_pull_N"] for r in trace])
    final["wing_crowns_intact"] = {"ok": crown <= TOL["crown_N"], "peak_median_force_N": crown}
    final["keeper_band_intact"] = {"ok": ear <= TOL["keeper_pull_N"], "peak_median_force_N": ear}
    for pred, fault in (("button_not_forced", "button_carrier_cracked"), ("sample_wall_intact", "sample_wall_buckled"),
                        ("wing_crowns_intact", "wing_crown_folded"), ("keeper_band_intact", "keeper_band_torn")):
        final[pred]["first_damage_s"] = faults.get(fault)
        final[pred]["ok"] &= fault not in faults
    reverse = peak([r["crest_reverse_deg"] for r in trace])
    final["nut_lead_intact"] = {"ok": reverse <= TOL["crest_reverse_deg"] and "nut_lead_stripped" not in faults,
                                "peak_reverse_deg": round(reverse, 2), "first_damage_s": faults.get("nut_lead_stripped")}
    dropped = {}
    for r in trace:
        for names, f in pairs(r):
            if f > TOL["dropped_N"] and ("floor" in names or "bench" in names):
                for p in names:
                    if p in TUBES or (p == "cover" and "floor" in names):
                        dropped.setdefault(p, r["t"])
    final["nothing_dropped"] = {"ok": not dropped, "first_t": dropped}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]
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
    conds = [lambda r: r["cover_up_mm"] >= CLEAR_MM or r["cover_off_mm"] >= 60.0, orange_shut, orange_opposite, yellow_in_rack, cover_on, lambda r: bool(r["brake_released"])]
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
