#!/usr/bin/env python3
"""Verifier of press-bearing-into-covered-housing: judges the recorded live episode from its files, with no learned judge
and nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the bearing is seated in the housing bore (its lower face within 0.3 mm of the bore shoulder, its axis within
0.5 mm of the bore axis, tilt < 0.5 deg; it is symmetric: either side may be up) AND no brinelling (the axial force the
robot or a tool put on the bearing within 16 mm of its axis, normal + friction, directly or through the cover, never
exceeded 40 N as a mean over any 1/30 s window: impulse / time, so blows count by their impulse) AND the cover is closed
(on its seat within 0.4 mm, axis within 1 mm, tilt < 1 deg, its slots over the screws: yaw within 5.5 deg, mod 180) AND
both screws are tightened back to within 30 deg of their seat after having been loosened (the declared clamp was released
and re-engaged) AND, for the last >= 1 s, all of these hold, nothing of the robot or its tool touches the bearing or the
cover (from 0.5 N), no vacuum holds one, and both are still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND
neither ever touched the floor AND physics integrity (parts dynamic with gravity; every joint on a part is declared).

Stages (in order, each a state of the world): screws loosened (the clamp released), bearing in the bore (its lower face
below the housing's top face, axis within 1 mm of the bore axis), bearing seated, cover closed, screws tight, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"seat_mm": 0.3, "axis_mm": 0.5, "tilt_deg": 0.5, "inner_ring_radius_mm": 16.0, "inner_ring_axial_N": 40.0,
       "inner_ring_window_s": 1 / 30, "cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0, "cover_yaw_deg": 5.5,
       "screw_tight_deg": 30.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "touch_N": 0.5,
       "in_bore_axis_mm": 1.0}
B_W = 0.014
COVER_T = 0.008
STAGES = ["screws loosened", "bearing in the bore", "bearing seated", "cover closed", "screws tight", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def geometry(row, spec):
    """Bearing lower-face centre height above the shoulder (mm), axis offset from the bore axis (mm), tilt (deg). The
    bearing is symmetric: whichever face is down is the lower one."""
    h = spec["housing"]; b = row["parts"]["bearing"]; c = np.array(b["pos"]); R = rot(b["quat_wxyz"])
    up = 1.0 if R[2, 2] >= 0 else -1.0
    bottom = c - up * (R @ np.array([0, 0, B_W / 2]))
    dz = (bottom[2] - h["shoulder_z"]) * 1000
    lat = math.hypot(c[0] - h["center_xy"][0], c[1] - h["center_xy"][1]) * 1000
    tilt = math.degrees(math.acos(min(1.0, abs(R[2, 2]))))
    return dz, lat, tilt, bottom


def seated(row, spec):
    dz, lat, tilt, _ = geometry(row, spec)
    return {"ok": bool(abs(dz) <= TOL["seat_mm"] and lat <= TOL["axis_mm"] and tilt < TOL["tilt_deg"]),
            "above_shoulder_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tilt, 3)}


def cover_preds(row, spec):
    cv = spec["cover"]; hx, hy = spec["housing"]["center_xy"]; c = row["parts"]["cover"]; p = np.array(c["pos"])
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - COVER_T / 2 - cv["seat_z"]) * 1000
    tl = math.degrees(math.acos(max(-1.0, min(1.0, rot(c["quat_wxyz"])[2, 2]))))
    dy = (_yaw(c["quat_wxyz"]) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0; dy = min(abs(dy), abs(abs(dy) - 180.0))
    out = {"cover_closed": {"ok": bool(lat <= TOL["cover_axis_mm"] and abs(dz) <= TOL["cover_seat_mm"] and tl < TOL["cover_tilt_deg"] and dy <= TOL["cover_yaw_deg"]),
                            "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}}
    sd = row.get("screw_deg", [0.0, 0.0])
    out["screws_tight"] = {"ok": bool(row.get("clamp_released_once") and row.get("clamp") and all(a <= TOL["screw_tight_deg"] for a in sd)),
                           "screw_deg": sd, "screw_max_deg": row.get("screw_max_deg"), "clamp_engaged": row.get("clamp"),
                           "clamp_was_released": row.get("clamp_released_once")}
    return out


def on_part(key):
    return bool({"bearing", "cover"} & set(key.split("|")))


def robot_contacts(row):
    """Touches of the robot or its tool on the bearing or the cover (a pair that is only near each other is listed with 0)."""
    return [k for k, v in row.get("contacts", {}).items() if on_part(k) and v["F"] >= TOL["touch_N"]
            and any(n.startswith(("tool:", "robot:")) for n in k.split("|"))]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):                 # velocities by finite differences of the logged poses
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in ("bearing", "cover"):
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang

    preds = {"bearing_seated": seated(trace[-1], spec)}
    # no brinelling: mean axial force on the inner ring over any 1/30 s window = the inner-ring axial impulse of one log
    # row / its duration (sustained pushes and short blows both count by their impulse)
    imp = [float(r.get("inner_ring_axial_impulse_Ns", 0.0)) for r in trace]
    means = [imp[i] / max(trace[i]["t"] - trace[i - 1]["t"], 1e-6) for i in range(1, len(imp))]
    mean = max(means or [0.0]); imax = int(np.argmax(means)) + 1 if means else 0
    peak = max(float(r.get("inner_ring_axial_N", 0.0)) for r in trace)
    preds["no_brinelling"] = {"ok": bool(mean <= TOL["inner_ring_axial_N"]), "inner_ring_axial_N_window_mean": round(mean, 2),
                              "at_t": trace[imax]["t"] if means else None, "single_step_peak_N": round(peak, 2),
                              "impulse_logged": bool(any("inner_ring_axial_impulse_Ns" in r for r in trace))}
    preds.update(cover_preds(trace[-1], spec))
    last = trace[-1]
    tch = robot_contacts(last)
    preds["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch, "vacuum_holds": last.get("attached")}
    preds["still"] = {"ok": bool(last.get("_lin", 0.0) < TOL["still_lin_mps"] and last.get("_ang", 0.0) < TOL["still_ang_rps"]),
                      "lin_mps": round(last.get("_lin", 0.0), 5), "ang_rps": round(last.get("_ang", 0.0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        c = robot_contacts(r); cp = cover_preds(r, spec)
        if c or r.get("attached") or r.get("_lin", 0.0) >= TOL["still_lin_mps"] or r.get("_ang", 0.0) >= TOL["still_ang_rps"] or not seated(r, spec)["ok"] \
                or not all(v["ok"] for v in cp.values()):
            hold_ok = False
            bad = {"t": r["t"], "contacts": c, "lin_mps": round(r.get("_lin", 0.0), 4), "ang_rps": round(r.get("_ang", 0.0), 4)}
            break
    preds["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    ftouch = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                     if on_part(k) and "floor" in k.split("|") and v["F"] > TOL["floor_contact_N"]})
    preds["never_dropped"] = {"ok": bool(not ftouch and min(r["parts"]["bearing"]["pos"][2] for r in trace) > spec["worktop_z"] - 0.02),
                              "floor_contacts": ftouch}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    top = spec["housing"]["top_z"]
    conds = [lambda r: bool(r.get("clamp_released_once")),
             lambda r: geometry(r, spec)[3][2] < top and geometry(r, spec)[1] <= TOL["in_bore_axis_mm"],
             lambda r: seated(r, spec)["ok"], lambda r: cover_preds(r, spec)["cover_closed"]["ok"],
             lambda r: cover_preds(r, spec)["screws_tight"]["ok"]]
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
