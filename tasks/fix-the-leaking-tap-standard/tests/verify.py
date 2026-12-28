#!/usr/bin/env python3
"""Verifier of fix-the-leaking-tap: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir)
on the record the robot service wrote. The scene's extra state in every trace row: nut_loose_deg, thread_holds,
screw_loose_deg, clamp_holds, clamp_was_off, snap_holds, cap_was_out, headgear_ / handle_ up_mm, off_mm, tilt_deg (against their
places on the tap), cap_ up_mm, off_mm, tilt_deg (against its place in the handle's recess) and wrist_N (the net force at the wrist).

Success = at the end the worn washer lies in the scrap bin, the new one flat and centred on the valve seat, the headgear on
its landing with an intact O-ring and its nut back at its seat, the handle home with its screw back at its seat, the cap snapped in with its chrome intact AND the seat
was never pressed with more than 60 N, the tap's body never with more than 150 N (in each row the smaller of the contact force and
the net force at the wrist; medians over 0.1 s) AND no part touched the floor AND, for the last >= 1 s, all of this holds, nothing
of the robot touches a part and every part is still AND physics integrity.

Stages (in order, each a state of the world): cap out, handle off, headgear out, old washer in the bin, new washer on the
seat, headgear tight, handle screwed on, cap in, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md; those of handle and cap are wider than the poses in which the scene's screw
# and snap lock them for good (0.6 and 0.5 mm, 3 deg)
TOL = {"washer_axis_mm": 1.0, "washer_up_mm": 0.5, "washer_tilt_deg": 1.5, "headgear_up_mm": 0.5, "nut_tight_deg": 30.0, "handle_up_mm": 1.0, "handle_tilt_deg": 4.0,
       "screw_tight_deg": 30.0, "cap_up_mm": 1.0, "cap_tilt_deg": 4.0, "seat_force_N": 60.0, "body_force_N": 150.0, "force_window_s": 0.1,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["cap out", "handle off", "headgear out", "old washer in the bin", "new washer on the seat", "headgear tight", "handle screwed on", "cap in", "done"]
PARTS = ("cap", "handle", "screw", "headgear", "nut", "old_washer", "new_washer")


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (q[1] ** 2 + q[2] ** 2)))))


def in_bin(row, sp):
    b = sp["bin"]; p = np.array(row["parts"]["old_washer"]["pos"]); d = p[:2] - np.array(b["center_xy"])
    return {"ok": bool(abs(d[0]) <= b["inner"][0] / 2 and abs(d[1]) <= b["inner"][1] / 2 and p[2] < b["rim_z"]),
            "off_mm": np.round(1000 * d, 1).tolist(), "up_mm": round(1000 * (p[2] - b["floor_z"]), 1)}


def washer_seated(row, sp):
    w = row["parts"]["new_washer"]; p = w["pos"]; t = sp["tap"]
    off = 1000 * math.hypot(p[0] - t["axis_xy"][0], p[1] - t["axis_xy"][1]); up = 1000 * (p[2] - t["seat_z"]); q = w["quat_wxyz"]
    tl = tilt_deg(q); tl = min(tl, 180.0 - tl)
    if tilt_deg(q) > 90.0:                                    # it may lie on either face: its origin is then on its upper one
        up -= 1000 * sp["new_washer"]["t"]
    return {"ok": bool(off <= TOL["washer_axis_mm"] and abs(up) <= TOL["washer_up_mm"] and tl <= TOL["washer_tilt_deg"]),
            "off_mm": round(off, 3), "up_mm": round(up, 3), "tilt_deg": round(tl, 3)}


def headgear_tight(row, sp):
    up, a = row["headgear_up_mm"], row["nut_loose_deg"]
    return {"ok": bool(row["thread_holds"] and abs(up) <= TOL["headgear_up_mm"] and a <= TOL["nut_tight_deg"]), "up_mm": up, "nut_from_seat_deg": a,
            "thread_holds": row["thread_holds"]}


def handle_on(row, sp):
    up, tl, a = row["handle_up_mm"], row["handle_tilt_deg"], row["screw_loose_deg"]
    return {"ok": bool(row["clamp_holds"] and row["clamp_was_off"] and abs(up) <= TOL["handle_up_mm"] and tl <= TOL["handle_tilt_deg"] and a <= TOL["screw_tight_deg"]),
            "up_mm": up, "tilt_deg": tl, "screw_from_seat_deg": a, "screw_holds": row["clamp_holds"], "was_off": row["clamp_was_off"]}


def cap_in(row, sp):
    return {"ok": bool(row["snap_holds"] and row["cap_was_out"] and abs(row["cap_up_mm"]) <= TOL["cap_up_mm"] and row["cap_tilt_deg"] <= TOL["cap_tilt_deg"]),
            "up_mm": row["cap_up_mm"], "tilt_deg": row["cap_tilt_deg"], "snapped": row["snap_holds"], "was_out": row["cap_was_out"]}


def final_state(row, sp):
    return {"old_washer_in_bin": in_bin(row, sp), "new_washer_seated": washer_seated(row, sp), "headgear_tight": headgear_tight(row, sp),
            "handle_on": handle_on(row, sp), "cap_in": cap_in(row, sp)}


def is_robot(k):
    return "tool:" in k or "robot:" in k


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a part that carry a force (> 5 mN)."""
    return [k for k, v in row.get("contacts", {}).items() if is_robot(k) and any(n in PARTS for n in k.split("|")) and float(v.get("F", 1.0)) > 0.005]


def robot_force(row, target):
    """The robot's push on a static part of the tap: by its own contact, or through a washer that it touches."""
    c = row.get("contacts", {}); held = {n for k in robot_on(row) for n in k.split("|") if n.endswith("washer")}
    return max([float(v["N"]) for k, v in c.items() if target in k.split("|") and (is_robot(k) or held & set(k.split("|")))] or [0.0])


def peak(trace, target):
    """The largest median over 0.1 s (three rows) of the robot's push on `target`: in each row the smaller of the contact force (the pair net push) and the net force at the wrist (the row's mean)."""
    c = [robot_force(r, target) for r in trace]; w = [float(r["wrist_N"]) for r in trace]; f = [min(a, b) for a, b in zip(c, w)]
    med = lambda v: [sorted(v[i:i + 3])[1] for i in range(len(v) - 2)]   # noqa: E731
    m = med(f); i = int(np.argmax(m)); k = i + int(np.argsort(f[i:i + 3])[1])       # k: the row that gives the median
    return {"peak_N": round(m[i], 2), "at_t": trace[k]["t"], "contact_N": round(c[k], 2), "wrist_N": round(w[k], 2), "contact_only_peak_N": round(max(med(c)), 2),
            "raw_max_N": round(max(c), 2)}


def off_tap(row, sp, name, dist_m=0.040):
    p = row["parts"][name]["pos"]; a = sp["tap"]["axis_xy"]
    return math.hypot(p[0] - a[0], p[1] - a[1]) > dist_m


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]
    preds = final_state(last, sp)
    for name, target, lim in (("seat_undamaged", "seat", "seat_force_N"), ("body_undamaged", "tap_body", "body_force_N")):
        pk = peak(trace, target); preds[name] = {"ok": bool(pk["peak_N"] <= TOL[lim]), **pk}
    for name, field, limit in (("oring_intact", "seal_straight_push_N", 20), ("chrome_hard_intact", "cap_hard_N", 15),
                               ("chrome_tpu_intact", "cap_soft_N", 60)):
        loads = [r[field] for r in trace]
        worst, i = max((sorted(loads[i:i + 3])[1], i) for i in range(len(loads) - 2))
        preds[name] = {"ok": worst <= limit, "peak_N": round(worst, 3), "limit_N": limit, "at_t": trace[i + 1]["t"]}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:                                       # speeds by finite differences of the logged poses
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            if k != "old_washer":                                # it may stand on its edge in the bin and rock
                ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt)
        tch = robot_on(r1); fs = [k for k, v in final_state(r1, sp).items() if not v["ok"]]
        if tch or fs or r1.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "floor" in k.split("|") and any(q in PARTS for q in k.split("|")) and float(v.get("F", 0.0)) > TOL["floor_contact_N"]})
    preds["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") for j in joints), "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    conds = [lambda r: r["cap_was_out"] and off_tap(r, sp, "cap"), lambda r: r["clamp_was_off"] and off_tap(r, sp, "handle"), lambda r: off_tap(r, sp, "headgear"),
             lambda r: in_bin(r, sp)["ok"], lambda r: washer_seated(r, sp)["ok"], lambda r: headgear_tight(r, sp)["ok"],
             lambda r: handle_on(r, sp)["ok"], lambda r: cap_in(r, sp)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    success = success and t_prev is not None
    stages.append({"name": "done", "ok": success, "t": tf if success else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
