#!/usr/bin/env python3
"""Verifier of picture-onto-the-nail: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: frame_up_mm,
wire_above_nail_mm (the wire's middle above the nail's root), wire_y_off_mm (along the wall from the nail),
back_wall_mm (the frame's back's top from the wall's face), roll_deg (the slope of its width).

Success = at the end the frame hangs on the nail: it touches the nail, touches neither the desk nor its stand, its
centre is 200 mm or more above the desk, its wire's middle within 40 mm of the nail along the wall and 0 to 10 mm above
the nail's root (the wire carries it, not an edge of the frame), and its width level within 5 deg AND, for the last >= 1 s, it stays so, nothing of the robot or its tool touches it (and no suction holds
it), and it moves less than 2 mm AND physics integrity (the frame dynamic with gravity at the end). A touch counts from 0.5 N.

Stages (in order, each a state of the world): frame lifted (50 mm), frame at the wall (its back's top within 20 mm of
the wall, touching neither desk nor stand), frame on the nail, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

# every threshold, the same numbers as instruction.md
TOL = {"wire_y_mm": 40.0, "roll_deg": 5.0, "center_above_desk_m": 0.20, "lifted_mm": 50.0, "at_wall_mm": 20.0,
       "still_mm": 2.0, "hold_s": 1.0, "touch_N": 0.5, "wire_above_nail_mm": [0.0, 10.0]}
STAGES = ["frame lifted", "frame at the wall", "frame on the nail", "done"]


def _F(v):
    return float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0


def touching(row, other):
    return any(set(k.split("|")) == {"frame", other} and _F(v) >= TOL["touch_N"] for k, v in row.get("contacts", {}).items())


def robot_on(row):
    """Contact pairs of the robot (or its tool) with the frame that count as a touch."""
    return [k for k, v in row.get("contacts", {}).items()
            if "frame" in k.split("|") and ("tool:" in k or "robot:" in k) and _F(v) >= TOL["touch_N"]]


def clear(row):
    return not touching(row, "desk") and not touching(row, "stand")


def on_nail(row, desk_z):
    c = row["parts"]["frame"]["pos"]; lo, hi = TOL["wire_above_nail_mm"]
    return (touching(row, "nail") and clear(row) and lo <= float(row.get("wire_above_nail_mm", 1e3)) <= hi
            and float(c[2]) >= desk_z + TOL["center_above_desk_m"] and abs(float(row.get("wire_y_off_mm", 1e3))) <= TOL["wire_y_mm"]
            and abs(float(row.get("roll_deg", 90.0))) <= TOL["roll_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    dz = float(spec["worktop_z"]); last = trace[-1]; final = {}
    final["frame_on_nail"] = {"ok": bool(on_nail(last, dz)), "touches_nail": touching(last, "nail"),
                              "touches_desk": touching(last, "desk"), "touches_stand": touching(last, "stand"),
                              "center_z": last["parts"]["frame"]["pos"][2], "wire_y_off_mm": last.get("wire_y_off_mm"),
                              "wire_above_nail_mm": last.get("wire_above_nail_mm"),
                              "roll_deg": last.get("roll_deg")}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    p0 = win[0]["parts"]["frame"]["pos"]; moved = 0.0
    for r in win:
        moved = max(moved, 1000.0 * math.dist(r["parts"]["frame"]["pos"], p0))
        if robot_on(r) or r.get("attached") or not on_nail(r, dz):
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached"), "on_nail": on_nail(r, dz)}; break
    if moved > TOL["still_mm"]:
        hold_ok = False
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "moved_mm": round(moved, 3),
                                      "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("frame_up_mm", 0.0)) >= TOL["lifted_mm"],
             lambda r: float(r.get("back_wall_mm", 1e3)) <= TOL["at_wall_mm"] and clear(r), lambda r: on_nail(r, dz)]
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
