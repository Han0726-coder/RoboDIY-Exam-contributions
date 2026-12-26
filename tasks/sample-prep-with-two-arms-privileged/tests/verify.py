#!/usr/bin/env python3
"""Verifier of sample-prep-with-two-arms: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cap_turned_deg,
cap_loosen_deg (the cap's progress from its seat in the loosening direction), thread_engaged, thread_released_once,
thread_catches, tube_spin_deg.

Success = the cap was unscrewed (its thread let go at some time) AND the stir bar is in the tube (its centre inside the
tube's bore, 0.5 mm or more from the bore wall, between the tube's bottom and its shoulder) AND the cap is screwed back
on (its thread engaged at the end, after having been released, and the cap within 30 deg of its seat) AND the tube
stands upright in its rack hole (axis within 1.5 mm of the hole's axis, bottom within 2 mm of its start height, tilt
< 3 deg) AND the robot and its tools never pushed on the graduated cylinder (wall, bottom, foot) with more than 25 N
(contact force N, summed over the pairs; median over any 0.1 s) AND, for the last >= 1 s, all of this holds, nothing of either arm or its tool touches
the cap, the tube or the stir bar (from 0.4 N; 0.1 N on the bar), no vacuum hold, and all three are still (pose finite differences: |v| < 1 cm/s,
|w| < 0.1 rad/s) AND none of them ever touched the floor AND physics integrity (parts dynamic with gravity at the end;
every joint on a part is declared).

Stages (in order, each a state of the world): cap unscrewed, stir bar out of the cylinder (its centre above the
cylinder's rim or beside the cylinder: it may have been taken out before the cap was off), stir bar in the tube, cap screwed back on, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"seat_deg": 30.0, "glass_force_N": 25.0, "bar_in_bore_margin_mm": 0.5, "tube_axis_mm": 1.5, "tube_height_mm": 2.0,
       "tube_tilt_deg": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "touch_N": {"cap": 0.4, "tube": 0.4, "bar": 0.1}}
STAGES = ["cap unscrewed", "stir bar out of the cylinder", "stir bar in the tube", "cap screwed back on", "done"]
PARTS = ("cap", "tube", "bar")


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def cap_on(row):
    return {"ok": bool(row.get("thread_engaged") and row.get("thread_released_once") and abs(row.get("cap_loosen_deg", 1e9)) <= TOL["seat_deg"]),
            "thread_engaged": row.get("thread_engaged"), "was_released": row.get("thread_released_once"), "catches": row.get("thread_catches"),
            "cap_from_seat_deg": row.get("cap_loosen_deg"), "tube_spin_deg": row.get("tube_spin_deg")}


def bar_in_tube(row, spec):
    t = row["parts"]["tube"]; p = np.array(t["pos"]); pb = np.array(row["parts"]["bar"]["pos"])
    loc = R(t["quat_wxyz"]).T @ (pb - p)                      # the bar's centre in the tube's frame (origin: bottom centre)
    rb = math.hypot(loc[0], loc[1]); tt = spec["tube"]; hb = tt["shoulder_z"] - tt["bottom_z"]
    return {"ok": bool(rb <= tt["inner_r"] - TOL["bar_in_bore_margin_mm"] / 1000 and tt["floor_t"] - 0.001 <= loc[2] <= hb),
            "radial_mm": round(rb * 1000, 2), "height_above_tube_bottom_mm": round(loc[2] * 1000, 2)}


def state_preds(row, spec):
    out = {"cap_screwed_on": cap_on(row), "stir_bar_in_tube": bar_in_tube(row, spec)}
    r = spec["rack"]; hx, hy = r["holes_xy"][r["target_index"]]
    t = row["parts"]["tube"]; p = np.array(t["pos"])
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - spec["tube"]["bottom_z"]) * 1000; tl = tilt_deg(t["quat_wxyz"])
    out["tube_upright_in_rack"] = {"ok": bool(lat <= TOL["tube_axis_mm"] and abs(dz) <= TOL["tube_height_mm"] and tl < TOL["tube_tilt_deg"]),
                                   "axis_offset_mm": round(lat, 3), "bottom_rise_mm": round(dz, 3), "tilt_deg": round(tl, 3)}
    return out


def is_robot(name):
    return name.startswith(("tool:", "robot:"))


def touches(row, other):
    """Contact pairs of the cap, the tube or the bar with a body for whose name other(name) holds, from the touch force on."""
    out = []
    for k, v in row.get("contacts", {}).items():
        a, b = k.split("|")
        if any(p in TOL["touch_N"] and other(o) and v["F"] >= TOL["touch_N"][p] for p, o in ((a, b), (b, a))):
            out.append(k)
    return out


def robot_contacts(row):
    return touches(row, is_robot)


def glass_push(row):
    """Push of both arms and their tools on the cylinder (N). Records older than platform 0.5.0 have only F, which is never less."""
    return sum(v.get("N", v["F"]) for k, v in row.get("contacts", {}).items() if "cylinder" in k.split("|") and any(map(is_robot, k.split("|"))))


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = state_preds(trace[-1], spec)
    rel_t = next((r["t"] for r in trace if r.get("thread_released_once")), None)
    final["cap_unscrewed"] = {"ok": bool(rel_t is not None), "first_release_t": rel_t,
                              "max_loosen_deg": round(max(float(r.get("cap_loosen_deg") or 0.0) for r in trace), 1)}
    fs = [glass_push(r) for r in trace]
    gmax = max([sorted(fs[i:i + 3])[1] for i in range(len(fs) - 2)] or [0.0])
    final["glassware_intact"] = {"ok": bool(gmax <= TOL["glass_force_N"]), "peak_force_N_0p1s_median": round(gmax, 2), "raw_max_N": round(max(fs or [0.0]), 2)}
    tch = robot_contacts(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if robot_contacts(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": robot_contacts(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k in touches(r, lambda n: n == "floor")})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": pa, "joints": joints, "declared_joint_changes": audit.get("declared_joint_changes")}
    success = bool(all(v["ok"] for v in final.values()))
    cyl = spec["cylinder"]
    conds = [lambda r: bool(r.get("thread_released_once")),
             lambda r: r["parts"]["bar"]["pos"][2] > cyl["rim_z"] or math.dist(r["parts"]["bar"]["pos"][:2], cyl["center_xy"]) > cyl["inner_d"] / 2 + cyl["wall"],
             lambda r: bar_in_tube(r, spec)["ok"],
             lambda r: cap_on(r)["ok"]]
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
