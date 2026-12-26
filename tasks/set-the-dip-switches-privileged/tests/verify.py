#!/usr/bin/env python3
"""Verifier of set-the-dip-switches: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: switches (each
switch latched OFF 0 / ON 1), knob_mm (each knob's travel from its OFF end, 0-4 mm), n_set (switches at the label's
setting), all_set.

Success = at the end all six switches are at the label's setting (ON, OFF, ON, ON, OFF, ON), each knob within 0.8 mm of
that end of its travel AND no knob was ever pushed with more than 20 N (the push N of the robot and its tools on that
knob, averaged over each 1/30 s row; median over any 0.1 s = 3 rows) AND the driver was not moved (its centre within
10 mm of where it lay, tilted less than 3 deg) AND, for the last >= 1 s, the switches stay set, nothing of the robot or
its tool touches the driver or a knob (from 0.5 N), no vacuum holds them, and the driver is still (|v| < 1 cm/s, |w| <
0.1 rad/s) AND the driver never touched the floor AND physics integrity (parts dynamic with gravity at the end; every
joint on a part is declared).

Stages (in order, each a state of the world): first switch set (one more switch at the label's setting than at the
start), all six set, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"end_mm": 0.8, "travel_mm": 4.0, "max_force_N": 20.0, "force_window_s": 0.1, "driver_move_mm": 10.0,
       "driver_tilt_deg": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "touch_N": 0.5}
CODE = [1, 0, 1, 1, 0, 1]
STAGES = ["first switch set", "all six set", "done"]
PARTS = ("driver",)
KNOBS = tuple(f"switch{k}" for k in range(1, 7))


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def robot_on(row, names):
    """Contact pairs of the robot (or its tool) with any of `names` that count as a touch (F >= 0.5 N), and the push on
    them (N; a record from before platform 0.5.0 has only F), added over the pairs."""
    keys, f = [], 0.0
    for k, v in row.get("contacts", {}).items():
        pair = k.split("|")
        if any(n in pair for n in names) and any(p.startswith(("tool:", "robot:")) for p in pair):
            f += float(v.get("N", v["F"]))
            if v["F"] >= TOL["touch_N"]:
                keys.append(k)
    return keys, f


def set_ok(row):
    sw = row.get("switches") or []; mm = row.get("knob_mm") or []
    if len(sw) != 6 or len(mm) != 6:
        return False
    return all(int(s) == c and abs(float(m) - TOL["travel_mm"] * c) <= TOL["end_mm"] for s, c, m in zip(sw, CODE, mm))


def driver_in_place(row, spec):
    r = row["parts"]["driver"]; p = r["pos"]; c = spec["driver"]["center_xy"]
    d = math.hypot(p[0] - c[0], p[1] - c[1]) * 1000; tl = tilt_deg(r["quat_wxyz"])
    return {"ok": bool(d <= TOL["driver_move_mm"] and tl < TOL["driver_tilt_deg"]), "moved_mm": round(d, 2), "tilt_deg": round(tl, 2)}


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
    last = trace[-1]; final = {}
    final["switches_set"] = {"ok": bool(set_ok(last)), "switches": last.get("switches"), "knob_mm": last.get("knob_mm"),
                             "label": CODE}
    n = max(1, int(round(TOL["force_window_s"] * 30))); peaks = {}
    for kn in KNOBS:                                             # each knob by itself
        fs = [robot_on(r, (kn,))[1] for r in trace]
        peaks[kn] = round(max(float(np.median(fs[i:i + n])) for i in range(len(fs) - n + 1)), 2)
    final["switches_not_broken"] = {"ok": bool(max(peaks.values()) <= TOL["max_force_N"]), "peak_median_push_N": peaks}
    final["driver_in_place"] = driver_in_place(last, spec)
    tch, _ = robot_on(last, ("driver",) + KNOBS)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_lin", 0) < TOL["still_lin_mps"] and last.get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0), 5), "ang_rps": round(last.get("_ang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_, _ = robot_on(r, ("driver",) + KNOBS)
        if k_ or not set_ok(r) or not driver_in_place(r, spec)["ok"] \
                or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "switches": r.get("switches")}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if {"driver", "floor"} == set(k.split("|")) and v["F"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    n0 = int(trace[0].get("n_set", 0))
    conds = [lambda r: int(r.get("n_set", 0)) > n0, lambda r: bool(r.get("all_set"))]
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
