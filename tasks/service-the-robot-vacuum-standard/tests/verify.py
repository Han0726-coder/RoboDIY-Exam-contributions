#!/usr/bin/env python3
"""Verifier of service-the-robot-vacuum: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row that is used here:
guard_latched, wheel_latched, bristle_Ns (the robot's push on the roller's bristles since the last row), wrist_N (the net force at the wrist).

Success = at the end the guard is on with both latches clicked, the roller lies in its bed with its square end in the drive,
the wheel has clicked in, the hair ring and the pebble lie in the bin (it lies under the wheel, so the wheel was out) AND the robot never
pushed on a latch with more than 60 N (per 1/30 s the smaller of the contact force and the net force at the wrist) nor on the bristles with more than 15 N AND no part touched the floor AND, for the last >= 1 s, all of this
holds, nothing of the robot touches a part and every part is still AND physics integrity.

Stages (each a state of the world, counted from the time the stages it needs were reached, see NEEDS): guard off, roller out, hair
ring in the bin, wheel out, pebble in the bin, wheel back in, roller back in, guard back on, done (= success).
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"guard_up_mm": 0.8, "guard_off_mm": 2.0, "guard_tilt_deg": 1.5, "engaged_mm": 5.0, "axis_mm": 1.5, "roller_tilt_deg": 2.0,
       "wheel_up_mm": 0.8, "wheel_off_mm": 3.0, "wheel_tilt_deg": 2.0, "bin_up_mm": 30.0, "latch_N": 60.0, "bristle_N": 15.0, "window_s": 0.1,
       "hook_tilt_deg": 2.5, "wheel_press_N": 10., "socket_axial_N": 12.,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["guard off", "roller out", "hair ring in the bin", "wheel out", "pebble in the bin", "wheel back in", "roller back in", "guard back on", "done"]
NEEDS = {"roller out": "guard off", "hair ring in the bin": "roller out", "pebble in the bin": "wheel out", "wheel back in": "pebble in the bin",
         "roller back in": "hair ring in the bin", "guard back on": "roller back in"}      # the wheel does not lie under the guard: its jobs may come first
PARTS = ("guard", "latch_a", "latch_b", "roller", "hair", "wheel", "pebble", "spindle")
OUT_M = 0.050                                 # a part this far from its place, up or sideways, is out


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def local(xy, yaw_deg, p):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)); dx, dy = p[0] - xy[0], p[1] - xy[1]
    return np.array([c * dx + s * dy, -s * dx + c * dy])


def angle(c):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


def seat(row, name, xy, z, up, off, tilt):
    p = row["parts"][name]; q = np.array(p["pos"], float)
    g = {"up_mm": 1000 * (q[2] - z), "off_mm": 1000 * math.hypot(q[0] - xy[0], q[1] - xy[1]), "tilt_deg": angle(rot(p["quat_wxyz"])[2, 2])}
    return {"ok": bool(abs(g["up_mm"]) <= up and g["off_mm"] <= off and g["tilt_deg"] <= tilt), **{k: round(float(v), 3) for k, v in g.items()}}


def guard_on(row, sp):
    v = sp["vacuum"]; g = seat(row, "guard", v["center_xy"], v["guard_seat_z"], TOL["guard_up_mm"], TOL["guard_off_mm"], TOL["guard_tilt_deg"])
    g["latched"] = bool(row["guard_latched"]); g["ok"] = g["ok"] and g["latched"]
    return g


def wheel_in(row, sp):
    g = seat(row, "wheel", sp["wheel"]["center_xy"], sp["vacuum"]["underside_z"], TOL["wheel_up_mm"], TOL["wheel_off_mm"], TOL["wheel_tilt_deg"])
    g["latched"] = bool(row["wheel_latched"]); g["ok"] = g["ok"] and g["latched"]
    return g


def roller_in(row, sp):
    """The square end 8.5 mm deep in the drive's socket when the roller is in its place: engaged = 8.5 mm - how far it is out."""
    v = sp["vacuum"]; p = row["parts"]["roller"]; q = np.array(p["pos"], float); x, y = local(v["center_xy"], v["yaw_deg"], q); a = rot(p["quat_wxyz"])[:, 0]
    yaw = math.radians(v["yaw_deg"]); g = {"engaged_mm": 8.5 - 1000 * x, "axis_off_mm": 1000 * math.hypot(y, q[2] - v["axis_z"]), "tilt_deg": angle(a[0] * math.cos(yaw) + a[1] * math.sin(yaw))}
    return {"ok": bool(TOL["engaged_mm"] <= g["engaged_mm"] <= 10.5 and g["axis_off_mm"] <= TOL["axis_mm"] and g["tilt_deg"] <= TOL["roller_tilt_deg"]), **{k: round(float(w), 3) for k, w in g.items()}}


def in_bin(row, sp, name):
    b = sp["bin"]; q = np.array(row["parts"][name]["pos"], float); d = local(b["center_xy"], b["yaw_deg"], q); up = 1000 * (q[2] - b["floor_z"])
    return {"ok": bool(abs(d[0]) <= b["inner"][0] / 2 and abs(d[1]) <= b["inner"][1] / 2 and -2.0 <= up <= TOL["bin_up_mm"]), "off_mm": np.round(1000 * d, 1).tolist(), "up_mm": round(float(up), 1)}


def final_state(row, sp):
    return {"guard_on_and_latched": guard_on(row, sp), "roller_in_the_drive": roller_in(row, sp), "wheel_clicked_in": wheel_in(row, sp),
            "hair_ring_in_the_bin": in_bin(row, sp, "hair"), "pebble_in_the_bin": in_bin(row, sp, "pebble")}


def away(row, name, xy, z):
    q = row["parts"][name]["pos"]
    return bool(math.hypot(q[0] - xy[0], q[1] - xy[1]) > OUT_M or q[2] - z > OUT_M)


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a part that carry a force (> 5 mN)."""
    return [k for k, v in row.get("contacts", {}).items()
            if any(n in PARTS for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v.get("F", 1.0)) > 0.005]


def latch_push(row, name):
    """The robot's push on a latch button, averaged over the row's 1/30 s (N; F is the worst physics step, up to 10 N and more above it on the hard stop)."""
    return sum(float(v.get("N", v["F"])) for k, v in row.get("contacts", {}).items() if name in k.split("|") and ("tool:" in k or "robot:" in k))


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]; n = max(1, int(round(TOL["window_s"] * 30)))
    preds = final_state(last, sp)
    # the latches: per row the smaller of the push on the button (the mean over the row) and the net force at the
    # wrist, the median over any 0.1 s; the bristles: the median over any 0.1 s (a kick of a single row does not count)
    worst, alone = (0.0, None, None), 0.0
    for name in ("latch_a", "latch_b"):
        f = [latch_push(r, name) for r in trace]
        g = [min(a, float(r["wrist_N"])) for a, r in zip(f, trace)]
        for i in range(n - 1, len(f)):
            m = float(np.median(g[i - n + 1:i + 1])); alone = max(alone, float(np.median(f[i - n + 1:i + 1])))
            if m > worst[0]: worst = (m, name, trace[i]["t"])
    preds["latches_not_forced"] = {"ok": bool(worst[0] <= TOL["latch_N"]), "max_N": round(worst[0], 2), "latch": worst[1], "at_t": worst[2], "contact_alone_max_N": round(alone, 2),
                                   "wrist_N_then": next((r["wrist_N"] for r in trace if r["t"] == worst[2]), None)}
    load = np.array([30.0 * float(r.get("bristle_Ns", 0.0)) for r in trace])
    load = np.median([load[k:len(load) - n + 1 + k] for k in range(n)], axis=0); i = int(np.argmax(load))
    preds["bristles_not_squeezed"] = {"ok": bool(load[i] <= TOL["bristle_N"]), "max_N": round(float(load[i]), 2), "at_t": trace[i + n - 1]["t"]}
    for name, flag, fields, limit in (
        ("wheel_hooks_intact", "hooks_intact", ("pull_tilt_deg", "press_tilt_deg"), TOL["hook_tilt_deg"]),
        ("drive_socket_intact", "socket_intact", ("socket_misaligned_N",), TOL["socket_axial_N"]),
    ):
        if any(flag not in r or any(f not in r for f in fields) for r in trace):
            preds[name] = {"ok": False, "reason": "missing integrity record"}
            continue
        bad = next((r for r in trace if not r[flag] or max(r[f] for f in fields) > limit), None)
        preds[name] = {"ok": bad is None, "first_damage_s": bad["t"] if bad else None,
                       **{"max_" + field: max(r[field] for r in trace) for field in fields}}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:                                       # speeds by finite differences of the logged poses
            if k == "spindle" and k not in r0["parts"] and k not in r1["parts"]:
                continue  # legacy records lack the spindle and fail the integrity check
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt)
        tch = robot_on(r1); fs = [k for k, v in final_state(r1, sp).items() if not v["ok"]]
        if tch or fs or r1.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "floor" in k.split("|") and any(q in PARTS for q in k.split("|")) and float(v.get("F", 0.0)) > TOL["floor_contact_N"]})
    preds["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": all(k in parts for k in PARTS) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    v = sp["vacuum"]; w = sp["wheel"]["center_xy"]
    conds = [lambda r: away(r, "guard", v["center_xy"], v["guard_seat_z"]), lambda r: away(r, "roller", v["center_xy"], v["axis_z"]),
             lambda r: in_bin(r, sp, "hair")["ok"], lambda r: away(r, "wheel", w, v["underside_z"]), lambda r: in_bin(r, sp, "pebble")["ok"],
             lambda r: wheel_in(r, sp)["ok"], lambda r: roller_in(r, sp)["ok"], lambda r: guard_on(r, sp)["ok"]]
    cond, at = dict(zip(STAGES, conds)), {}
    for name in STAGES[:-1]:
        t0 = at[NEEDS[name]] if name in NEEDS else 0.0
        at[name] = next((r["t"] for r in trace if r["t"] >= t0 and cond[name](r)), None) if t0 is not None else None
    stages = [{"name": k, "ok": t is not None, "t": t} for k, t in at.items()] + [{"name": "done", "ok": success, "t": tf if success else None}]
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
