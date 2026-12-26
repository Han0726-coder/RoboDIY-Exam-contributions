#!/usr/bin/env python3
"""Verifier of open-the-pickle-jar: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The thread's angle is the closure ring's (carrier's) turn
relative to the jar since the start, unwrapped at 30 Hz.

Success = the lid was unscrewed (when its lugs left the neck's, it had turned relative to the jar at least to the unlock
angle of the scene minus 3 deg, and at the end the closure ring has turned >= 75 deg: prying or tilting the lid off its
drive does not count) AND at the end the lid is off the jar (not touching the jar or its ring; its rim at least 50 mm
from the jar's body, horizontally) AND the lid lies upright (tilt < 10 deg) on the counter (its bottom edge within 6 mm of
the counter's top, touching only the countertop) AND the jar stands upright (tilt < 10 deg) and moved less than 30 mm AND,
for the last >= 1 s, the lid and the jar are still (|v| < 1 cm/s) and nothing of the robot or its tool touches them AND
the lid was never dropped (it never touched the floor, and never tipped over, tilted > 60 deg, while nothing of the robot
or its tool touched it: a lid pried off tumbles down and lands flat or not by luck) AND physics integrity (parts dynamic
with gravity; no undeclared joint: the thread is declared). A touch counts from 0.5 N.

Stages (in order, each a state of the world): lid turning (the ring turned >= 30 deg), unlocked (the lid turned past the
unlock angle relative to the jar), lid off the jar, lid on the counter, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"release_slack_deg": 3.0, "carrier_min_deg": 75.0, "off_gap_mm": 50.0, "lid_tilt_deg": 10.0, "on_counter_mm": 6.0,
       "jar_tilt_deg": 10.0, "jar_move_mm": 30.0, "still_lin_mps": 0.01, "hold_s": 1.0, "turning_deg": 30.0, "touch_N": 0.5,
       "tipped_deg": 60.0}
STAGES = ["lid turning", "unlocked", "lid off the jar", "lid on the counter", "done"]
JAR = ("jar", "carrier")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def forces(row, part):
    """{other body: its force on the part, N}: F, not N, in which the two jaws of a grip cancel."""
    out = {}
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b):
            out[b if a == part else a] = v["F"]
    return out


def touching(row, part):
    return {n for n, f in forces(row, part).items() if f >= TOL["touch_N"]}


def only_on_countertop(row):
    """The lid lies on the countertop (its 0.9 N can be shared by two pieces of it) and touches nothing else."""
    return any(f > 0 for n, f in forces(row, "lid").items() if n.startswith("house:countertop")) and all(n.startswith("house:countertop") for n in touching(row, "lid"))


def in_jar_frame(p, jar):
    return rot(jar["quat_wxyz"]).T @ (np.array(p) - np.array(jar["pos"]))


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    P = spec["p"]; cz = spec["counter_z"]
    lid_r = P["lid"]["r_out"]
    lug_z, neck_z = P["lid"]["lug"]["dz0"], P["neck_lug"]["z1"]

    def rim_gap(r):
        """Horizontal gap (m) between the lid's rim and the jar's body, a rounded square."""
        x, y, _ = np.abs(in_jar_frame(r["parts"]["lid"]["pos"], r["parts"]["jar"]))
        c = P["body_half"] - P["body_rc"]; qx, qy = x - c, y - c
        return math.hypot(max(qx, 0.0), max(qy, 0.0)) + min(max(qx, qy), 0.0) - P["body_rc"] - lid_r

    def lugs_engaged(r):
        """The lid is on the neck, its lugs not yet above the neck's (10 mm: more than the lid's play on the neck)."""
        x, y, z = in_jar_frame(r["parts"]["lid"]["pos"], r["parts"]["jar"])
        return math.hypot(x, y) < 0.010 and z + lug_z < neck_z

    need = P["unlock_deg"]
    first, last = trace[0], trace[-1]
    # unwrapped turns: the ring relative to the jar (the thread's angle), the lid relative to the jar
    th = rl = 0.0; pj, pc, pl = yaw(first["parts"]["jar"]["quat_wxyz"]), yaw(first["parts"]["carrier"]["quat_wxyz"]), yaw(first["parts"]["lid"]["quat_wxyz"])
    rel_sep = None; th_max = 0.0
    for r in trace:
        yj, yc, yl = yaw(r["parts"]["jar"]["quat_wxyz"]), yaw(r["parts"]["carrier"]["quat_wxyz"]), yaw(r["parts"]["lid"]["quat_wxyz"])
        dj = (yj - pj + 180.0) % 360.0 - 180.0
        th += (yc - pc + 180.0) % 360.0 - 180.0 - dj; rl += (yl - pl + 180.0) % 360.0 - 180.0 - dj
        pj, pc, pl = yj, yc, yl
        r["_th"], r["_rl"] = th, rl; th_max = max(th_max, th)
        if lugs_engaged(r):
            rel_sep = rl
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = max(float(np.linalg.norm(np.array(r1["parts"][n]["pos"]) - np.array(r0["parts"][n]["pos"]))) / dt for n in ("lid", "jar"))
    ok1 = rel_sep is not None and rel_sep >= need - TOL["release_slack_deg"] and th >= TOL["carrier_min_deg"]
    preds = {"unlocked": {"ok": bool(ok1), "thread_final_deg": round(th, 1), "thread_max_deg": round(th_max, 1),
                          "lid_turn_at_separation_deg": None if rel_sep is None else round(rel_sep, 1), "release_angle_deg": need}}
    L, J = last["parts"]["lid"], last["parts"]["jar"]
    gap = rim_gap(last)
    lc = touching(last, "lid")
    preds["lid_off_jar"] = {"ok": not (lc & set(JAR)) and gap >= TOL["off_gap_mm"] / 1000, "gap_mm": round(1000 * gap, 1), "touching": sorted(lc)}
    lt = tilt(L["quat_wxyz"]); zb = L["pos"][2] - cz
    preds["lid_on_counter"] = {"ok": bool(lt < TOL["lid_tilt_deg"] and abs(zb) < TOL["on_counter_mm"] / 1000
                                          and only_on_countertop(last)),
                               "tilt_deg": round(lt, 2), "bottom_above_counter_mm": round(1000 * zb, 1), "touching": sorted(lc)}
    jt = tilt(J["quat_wxyz"]); dj = float(np.linalg.norm(np.array(J["pos"]) - np.array(first["parts"]["jar"]["pos"])))
    preds["jar_in_place"] = {"ok": bool(jt < TOL["jar_tilt_deg"] and dj < TOL["jar_move_mm"] / 1000), "tilt_deg": round(jt, 2), "moved_mm": round(1000 * dj, 1)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        rob = sorted({f"{n}|{c}" for n in ("lid", "jar") for c in touching(r, n) if c.startswith(("robot:", "tool:"))})
        if rob or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "robot_or_tool": rob, "v_max_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    fl = sorted({n for r in trace for n in touching(r, "lid") if n == "floor" or n.startswith("house:floor")})
    tip = next(({"t": r["t"], "tilt_deg": round(tilt(r["parts"]["lid"]["quat_wxyz"]), 1)} for r in trace
                if tilt(r["parts"]["lid"]["quat_wxyz"]) > TOL["tipped_deg"] and not any(n.startswith(("robot:", "tool:")) for n in touching(r, "lid"))), None)
    preds["never_dropped"] = {"ok": not fl and tip is None, "floor_contacts": fl, "tipped_over": tip}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())

    def off(r):
        return not (touching(r, "lid") & set(JAR)) and rim_gap(r) >= TOL["off_gap_mm"] / 1000

    def on_counter(r):
        Lr = r["parts"]["lid"]
        return off(r) and only_on_countertop(r) and abs(Lr["pos"][2] - cz) < TOL["on_counter_mm"] / 1000 and tilt(Lr["quat_wxyz"]) < TOL["lid_tilt_deg"]

    conds = [lambda r: r["_th"] >= TOL["turning_deg"], lambda r: r["_rl"] >= need - TOL["release_slack_deg"], off, on_counter]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
