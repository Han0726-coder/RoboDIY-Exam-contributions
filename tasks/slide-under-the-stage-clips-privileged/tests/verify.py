#!/usr/bin/env python3
"""Verifier of slide-under-the-stage-clips: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: slide_dx_mm,
slide_dy_mm (the slide's middle from the optical axis), slide_up_mm (its underside above the stage), slide_yaw_deg,
slide_tilt_deg, slide_under_mm (its back edge beyond the clips' flat parts), clip_l_N, clip_r_N (each clip's push on
the slide).

Success = at the end the slide lies on the stage, its cover glass up (its underside within 0.5 mm of the stage's top,
tilted less than 2 deg) with its middle within 2 mm of the optical axis in x and in y AND both clips press on it (more
than 0.2 N each) AND nothing ever touched the objective (0.5 N or more) AND, for the last >= 1 s, all this holds,
nothing of the robot or its tool touches the slide and it is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the slide never
touched the bench or the floor (a touch of the slide counts from 0.15 N; it weighs 0.2 N) AND physics integrity (the
slide dynamic with gravity at the end; no joint on it; no suction joint left on).

Stages (in order, each a state of the world): slide lifted (10 mm above its tray), slide on the stage, slide under the
clips, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"xy_mm": 2.0, "up_mm": 0.5, "tilt_deg": 2.0, "clip_N": 0.2, "lifted_mm": 10.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10,
       "hold_s": 1.0, "objective_touch_N": 0.5, "slide_touch_N": 0.15}
STAGES = ["slide lifted", "slide on the stage", "slide under the clips", "done"]


def robot_on(row, names):
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if any(n in k.split("|") for n in names) and ("tool:" in k or "robot:" in k) and ff >= TOL["slide_touch_N"]:
            keys.append(k)
    return keys


def placed(row):
    return bool(abs(float(row.get("slide_dx_mm", 1e3))) <= TOL["xy_mm"] and abs(float(row.get("slide_dy_mm", 1e3))) <= TOL["xy_mm"]
                and abs(float(row.get("slide_up_mm", 1e3))) <= TOL["up_mm"] and float(row.get("slide_tilt_deg", 90.0)) < TOL["tilt_deg"])


def clipped(row):
    return bool(float(row.get("clip_l_N", 0.0)) > TOL["clip_N"] and float(row.get("clip_r_N", 0.0)) > TOL["clip_N"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    spec = json.loads((ep / "scene_spec.json").read_text()) if (ep / "scene_spec.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        p0, p1 = np.array(r0["parts"]["slide"]["pos"]), np.array(r1["parts"]["slide"]["pos"])
        q0, q1 = np.array(r0["parts"]["slide"]["quat_wxyz"]), np.array(r1["parts"]["slide"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(p1 - p0)) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["sample_under_objective"] = {"ok": placed(last), **{k: last.get(k) for k in ("slide_dx_mm", "slide_dy_mm", "slide_up_mm", "slide_tilt_deg")}}
    final["under_both_clips"] = {"ok": clipped(last), "clip_l_N": last.get("clip_l_N"), "clip_r_N": last.get("clip_r_N"),
                                 "slide_under_mm": last.get("slide_under_mm")}
    hits = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "objective" in k.split("|")
                   and isinstance(v, dict) and float(v.get("F", 0.0)) >= TOL["objective_touch_N"]})
    final["objective_untouched"] = {"ok": not hits, "contacts": hits}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = robot_on(r, ("slide",))
        if k_ or not placed(r) or not clipped(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "slide_dx_mm": r.get("slide_dx_mm"), "clip_l_N": r.get("clip_l_N"),
                                    "clip_r_N": r.get("clip_r_N")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "slide" in k.split("|") and ("floor" in k.split("|") or "bench" in k.split("|"))
                    and isinstance(v, dict) and float(v.get("F", 0.0)) >= TOL["slide_touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    floor_z = float(spec.get("tray", {}).get("floor_z", 0.8055))
    conds = [lambda r: float(r["parts"]["slide"]["pos"][2]) >= floor_z + TOL["lifted_mm"] / 1000.0,
             lambda r: abs(float(r.get("slide_up_mm", 1e3))) <= TOL["up_mm"] and math.hypot(float(r.get("slide_dx_mm", 1e3)), float(r.get("slide_dy_mm", 1e3))) < 60.0,
             clipped]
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
