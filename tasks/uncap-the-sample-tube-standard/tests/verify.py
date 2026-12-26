#!/usr/bin/env python3
"""Verifier of uncap-the-sample-tube: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: cap_turned_deg
(the cap's rotation relative to the tube, counter-clockwise from above positive), cap_max_deg (the largest progress in
its loosening direction), thread_engaged, tube_spin_deg.

Success = the cap is unscrewed (the declared thread released: the cap turned >= 540 deg relative to the tube in its
loosening direction) AND the cap is in the cap tray (its centre inside the tray's inner footprint and below its rim, its
lowest point within 4 mm of the tray floor) AND the tube stands upright in its rack hole (axis within 1.5 mm of the
hole's axis, bottom within 2 mm of its start height, tilt < 3 deg) AND, for the last >= 1 s, all of this holds, nothing
of either robot arm or its tool touches the cap or the tube (from 0.4 N), no vacuum hold, and both are still (pose finite
differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND neither ever touched the floor (from 0.4 N) AND physics integrity (parts dynamic with
gravity at the end; every joint on a part is declared).

Stages (in order, each a state of the world): cap loosening (turned 90 deg its loosening way relative to the tube),
cap unscrewed, cap off the tube (its bottom 10 mm above the tube's shoulder), cap in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"tube_axis_mm": 1.5, "tube_height_mm": 2.0, "tube_tilt_deg": 3.0, "cap_floor_mm": 4.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.4, "loosening_deg": 90.0, "cap_off_mm": 10.0}
STAGES = ["cap loosening", "cap unscrewed", "cap off the tube", "cap in the tray", "done"]
CAP_R, CAP_H = 0.0155, 0.016
PARTS = ("cap", "tube")


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def cap_centre_low(q, p):
    """Centre and lowest height of the cap (a Ø31 x 16 mm cylinder, frame origin at its bottom centre) in any orientation."""
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    ax = R[:, 2]; rad = CAP_R * math.sqrt(max(0.0, 1 - ax[2] ** 2))
    return p + ax * CAP_H / 2, min(p[2], p[2] + CAP_H * ax[2]) - rad


def cap_in_tray(row, spec):
    c = row["parts"]["cap"]; b = spec["tray"]; B = np.array(b["center_xy"])
    p, low = cap_centre_low(c["quat_wxyz"], np.array(c["pos"]))
    inside = abs(p[0] - B[0]) <= b["inner"][0] / 2 and abs(p[1] - B[1]) <= b["inner"][1] / 2 and p[2] < b["floor_z"] + b["wall_h"]
    return {"ok": bool(inside and low - b["floor_z"] <= TOL["cap_floor_mm"] / 1000),
            "offset_from_tray_centre_mm": [round((p[0] - B[0]) * 1000, 1), round((p[1] - B[1]) * 1000, 1)],
            "lowest_point_above_tray_floor_mm": round((low - b["floor_z"]) * 1000, 2), "cap_tilt_deg": round(tilt_deg(c["quat_wxyz"]), 1)}


def state_preds(row, spec):
    out = {}
    r = spec["rack"]; hx, hy = r["holes_xy"][r["target_index"]]
    out["cap_unscrewed"] = {"ok": bool(not row.get("thread_engaged", True)), "cap_turned_deg": row.get("cap_turned_deg"),
                            "tube_spin_deg": row.get("tube_spin_deg"), "release_after_deg": spec["cap"]["release_deg"]}
    out["cap_in_tray"] = cap_in_tray(row, spec)
    t = row["parts"]["tube"]; p = np.array(t["pos"])
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - spec["tube"]["bottom_z"]) * 1000; tl = tilt_deg(t["quat_wxyz"])
    out["tube_upright_in_rack"] = {"ok": bool(lat <= TOL["tube_axis_mm"] and abs(dz) <= TOL["tube_height_mm"] and tl < TOL["tube_tilt_deg"]),
                                   "axis_offset_mm": round(lat, 3), "bottom_rise_mm": round(dz, 3), "tilt_deg": round(tl, 3)}
    return out


def robot_contacts(row):
    """Contact pairs of either arm (or its tool) with the cap or the tube, from 0.4 N (each part weighs 0.44 N or more).
    Whole names: a tool called tube_clamp is not the tube."""
    return [k for k, v in row.get("contacts", {}).items()
            if set(k.split("|")) & set(PARTS) and any(n.startswith(("tool:", "robot:")) for n in k.split("|")) and v["F"] >= TOL["touch_N"]]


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
                    if set(k.split("|")) & set(PARTS) and "floor" in k.split("|") and v["F"] >= TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints, "declared_joint_changes": audit.get("declared_joint_changes")}
    success = bool(all(v["ok"] for v in final.values()))
    shoulder = spec["tube"]["shoulder_z"]
    conds = [lambda r: float(r.get("cap_max_deg", 0.0)) >= TOL["loosening_deg"],
             lambda r: not r.get("thread_engaged", True),
             lambda r: not r.get("thread_engaged", True) and r["parts"]["cap"]["pos"][2] - shoulder >= TOL["cap_off_mm"] / 1000,
             lambda r: cap_in_tray(r, spec)["ok"]]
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
