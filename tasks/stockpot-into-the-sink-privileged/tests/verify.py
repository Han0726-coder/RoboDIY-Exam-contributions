#!/usr/bin/env python3
"""Verifier of stockpot-into-the-sink: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: pot_tilt_deg,
pot_tilt_max_deg, pot_dx_mm / pot_dy_mm (the middle of the pot's base from the drain's centre), pot_up_mm (its base
above the sink's floor), pot_lift_mm (above the hob's top), handle_r_off_mm / handle_l_off_mm (each handle's offset
from its riveted place on the pot), torn.

Success = at the end the pot stands in the sink (the middle of its base within 30 mm of the drain's centre, its base
within 2 mm of the sink's floor, tilted at most 2 deg) AND it never tilted more than 5 deg (the soup) AND both handles
stayed riveted on (never more than 3 mm from their places) AND nothing of either arm or its tools ever touched the
pot's body (it is hot: only its handles) AND the pot never touched the counter or the sink's walls AND, for the last
>= 1 s, nothing of either arm or its tools touches the pot or its handles, nothing is attached, and the pot stays put
(it moves at most 2 mm) AND physics integrity (the pot and the handles dynamic with gravity at the end; every joint on
them declared). A touch counts from 0.5 N.

Stages (in order, each a state of the world): pot lifted (its base 10 mm above the hob), over the sink, in the sink,
done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"xy_mm": 30.0, "up_mm": 2.0, "level_deg": 2.0, "spill_tilt_deg": 5.0, "handle_off_mm": 3.0, "touch_N": 0.5,
       "still_mm": 2.0, "hold_s": 1.0, "lifted_mm": 10.0}
STAGES = ["pot lifted", "over the sink", "in the sink", "done"]
POT, HANDLES = ("pot",), ("handle_r", "handle_l")


def robot_forces(row, names):
    """{pair: force} of the contacts of either arm (or its tools) with any of names; the left arm's bodies are named
    robot:L.<link> / tool:L.<tool>. The force is F, all contact forces of the pair added up."""
    return {k: float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0 for k, v in row.get("contacts", {}).items()
            if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k)}


def robot_on(row, names):
    """The pairs of robot_forces that count as a touch."""
    return [k for k, ff in robot_forces(row, names).items() if ff >= TOL["touch_N"]]


def touches(trace, names):
    """For the record: every contact of the robot with names, also one too light to count: peak force, when, how long."""
    out = {}
    for r in trace:
        for k, ff in robot_forces(r, names).items():
            if ff > 0.005:
                o = out.setdefault(k, {"peak_N": 0.0, "t_peak": None, "t_first": r["t"], "rows": 0, "rows_counted": 0})
                o["rows"] += 1; o["rows_counted"] += ff >= TOL["touch_N"]
                if ff > o["peak_N"]:
                    o["peak_N"], o["t_peak"] = round(ff, 3), r["t"]
    return out


def pos(row, part):
    p = row.get("parts", {}).get(part, {}).get("pos")
    return None if p is None else [float(x) for x in p]


def placed(row):
    return bool(math.hypot(float(row.get("pot_dx_mm", 1e3)), float(row.get("pot_dy_mm", 1e3))) <= TOL["xy_mm"]
                and abs(float(row.get("pot_up_mm", 1e3))) <= TOL["up_mm"] and float(row.get("pot_tilt_deg", 90.0)) <= TOL["level_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; final = {}
    final["in_the_sink"] = {"ok": placed(last), **{k: last.get(k) for k in ("pot_dx_mm", "pot_dy_mm", "pot_up_mm", "pot_tilt_deg")}}
    worst = max(float(r.get("pot_tilt_deg", 0.0)) for r in trace)
    final["never_tilted"] = {"ok": worst <= TOL["spill_tilt_deg"], "max_tilt_deg": round(worst, 2)}
    off = {s: max(float(r.get("handle_%s_off_mm" % s, 0.0)) for r in trace) for s in ("r", "l")}
    final["handles_on"] = {"ok": all(v <= TOL["handle_off_mm"] for v in off.values()),
                           "max_offset_mm": {k: round(v, 2) for k, v in off.items()}}
    burns = sorted({k for r in trace for k in robot_on(r, POT)})
    final["only_by_its_handles"] = {"ok": not burns, "contacts": burns, "touches": touches(trace, POT)}
    counter = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                      if "pot" in k.split("|") and ("counter" in k.split("|") or "sink" in k.split("|")) and isinstance(v, dict)
                      and float(v.get("F", 0.0)) >= TOL["touch_N"]})
    final["never_on_the_counter_or_the_sinks_walls"] = {"ok": not counter, "contacts": counter}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = pos(win[0], "pot"); drift = 0.0
    for r in win:
        p = pos(r, "pot")
        if p0 is not None and p is not None:
            drift = max(drift, 1000.0 * math.dist(p, p0))
        k_ = robot_on(r, POT + HANDLES)
        if k_ or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "attached": r.get("attached")}; break
    if drift > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "pot_moved_mm": round(drift, 2),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("pot_lift_mm", 0.0)) >= TOL["lifted_mm"],
             lambda r: math.hypot(float(r.get("pot_dx_mm", 1e3)), float(r.get("pot_dy_mm", 1e3))) <= TOL["xy_mm"],
             placed]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
