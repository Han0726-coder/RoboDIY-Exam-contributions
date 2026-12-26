#!/usr/bin/env python3
"""Verifier of replace-the-blown-blade-fuse: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: blown_lift_mm (the
blown fuse's head bottom above the deck), blown_pulled (its declared grip has let go).

Success = the blown fuse is in the scrap bin (its centre inside the bin's inner footprint and below its rim, its lowest
point within 6 mm of the bin floor) AND a spare of the blown fuse's rating is seated in the emptied socket (its head's
bottom centre within 1.0 mm of the socket's axis and within 0.8 mm of the deck, tilt < 3 deg, its width axis within
5 deg of the socket's) AND, for the last >= 1 s, all of this holds, nothing of the robot or its tool touches a free
fuse (from 0.19 N), no vacuum hold, and every fuse is still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s)
AND no fuse ever touched the floor (from 0.19 N) AND physics integrity (parts dynamic with gravity at the end; every
joint on a part is declared).

Stages (in order, each a state of the world): blown fuse out (its head 5 mm above the deck), blown fuse in the bin, spare
fuse seated, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"seat_axis_mm": 1.0, "seat_height_mm": 0.8, "seat_tilt_deg": 3.0, "seat_yaw_deg": 5.0, "bin_floor_mm": 6.0,
       "out_mm": 5.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.19}   # a touch: from the weight of a fuse (20 g)
STAGES = ["blown fuse out", "blown fuse in the bin", "spare fuse seated", "done"]
HEAD = (0.0051, 0.0191, 0.0120)
BLADE_H = 0.0065
PARTS = ("blown_fuse", "spare_1", "spare_2", "spare_3")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def low_z(c):
    """Lowest point of a fuse (head box over the blade block, frame origin at the head's bottom centre), any orientation."""
    R = rot(c["quat_wxyz"]); p = np.array(c["pos"], float)
    hx, hy, hz = HEAD; bx, by = 0.0020, 0.0075
    pts = [(sx * hx / 2, sy * hy / 2, z) for sx in (-1, 1) for sy in (-1, 1) for z in (0.0, hz)]
    pts += [(sx * bx, sy * by, -BLADE_H) for sx in (-1, 1) for sy in (-1, 1)]
    return float(min((p + R @ np.array(v))[2] for v in pts))


def in_bin(row, spec):
    c = row["parts"]["blown_fuse"]; p = np.array(c["pos"], float); b = spec["bin"]; B = np.array(b["center_xy"])
    low = low_z(c)
    inside = abs(p[0] - B[0]) <= b["inner"][0] / 2 and abs(p[1] - B[1]) <= b["inner"][1] / 2 and p[2] < b["rim_z"]
    return {"ok": bool(inside and low - b["floor_z"] <= TOL["bin_floor_mm"] / 1000),
            "offset_from_bin_centre_mm": [round((p[0] - B[0]) * 1000, 1), round((p[1] - B[1]) * 1000, 1)],
            "lowest_point_above_bin_floor_mm": round((low - b["floor_z"]) * 1000, 2)}


def seated(row, spec, k):
    fb = spec["fusebox"]; tx, ty = fb["target"]["xy"]; c = row["parts"][k]; p = np.array(c["pos"], float)
    lat = math.hypot(p[0] - tx, p[1] - ty) * 1000; dz = (p[2] - fb["deck_z"]) * 1000; tl = tilt_deg(c["quat_wxyz"])
    dyaw = abs((yaw_deg(c["quat_wxyz"]) - fb["yaw_deg"] + 90.0) % 180.0 - 90.0)
    return {"ok": bool(lat <= TOL["seat_axis_mm"] and abs(dz) <= TOL["seat_height_mm"] and tl < TOL["seat_tilt_deg"] and dyaw < TOL["seat_yaw_deg"]),
            "axis_offset_mm": round(lat, 3), "height_above_deck_mm": round(dz, 3), "tilt_deg": round(tl, 2), "yaw_off_deg": round(dyaw, 2)}


def right_spare(spec):
    want = spec["blown"]["rating_A"]
    return next(s["part"] for s in spec["holder"]["slots"] if s["rating_A"] == want)


def state_preds(row, spec):
    k = right_spare(spec); out = {}
    out["blown_fuse_in_bin"] = in_bin(row, spec)
    s = seated(row, spec, k); s["spare"] = k; s["rating_A"] = spec["blown"]["rating_A"]
    out["spare_seated"] = s
    return out


def robot_contacts(row):
    """Contact pairs of the robot (or its tool) with a free fuse, from TOL["touch_N"] on. F, not N: the pushes of two
    jaws that hold a fuse cancel in N."""
    out = []
    for k, v in row.get("contacts", {}).items():
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if set(k.split("|")) & set(PARTS) and ("tool:" in k or "robot:" in k) and f >= TOL["touch_N"]:
            out.append(k)
    return out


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
    others = [s["part"] for s in spec["holder"]["slots"] if s["part"] != right_spare(spec)]
    wrong = [k for k in others if seated(trace[-1], spec, k)["ok"]]
    if wrong:
        final["spare_seated"]["wrong_rating_seated"] = wrong
    tch = robot_contacts(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if robot_contacts(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": robot_contacts(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if set(k.split("|")) & set(PARTS) and "floor" in k.split("|") and isinstance(v, dict) and v.get("F", 0.0) >= TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    deck = spec["fusebox"]["deck_z"]; k = right_spare(spec)
    conds = [lambda r: r["parts"]["blown_fuse"]["pos"][2] - deck >= TOL["out_mm"] / 1000,
             lambda r: in_bin(r, spec)["ok"],
             lambda r: seated(r, spec, k)["ok"]]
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
