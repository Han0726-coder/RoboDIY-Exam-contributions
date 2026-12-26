#!/usr/bin/env python3
"""Verifier of replace-valve-cover-gasket: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the old gasket is in the scrap bin (its centre inside the bin's inner footprint, below its rim) AND the new
gasket is seated in the groove (axis within 0.6 mm of the groove axis, its bottom within 0.4 mm of the groove floor,
tilt < 1.5 deg, either side up) AND the cover is closed (on its seat within 0.4 mm, axis within 1.0 mm, tilt < 1 deg, its slots over the
screws: yaw within 4 deg of the valve's, mod 180) AND both screws are tightened back to within 30 deg of their seat after
having been loosened (the declared clamp was released and re-engaged) AND, for the last >= 1 s, all of these hold,
nothing of the robot or its tool touches a part (from 0.5 N; a gasket, which weighs 0.06 N, from 0.05 N), no vacuum hold, and the cover and the new gasket are still (pose finite
differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND no part touched the floor (same limits) AND physics integrity (parts dynamic with
gravity; every joint on a part is declared: the cover clamp, the suction joint).

Stages (in order, each a state of the world): screws loosened (the clamp released), old gasket in the bin, new gasket
seated, cover closed, screws tight, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"gasket_axis_mm": 0.6, "gasket_floor_mm": 0.4, "gasket_tilt_deg": 1.5, "cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0,
       "cover_yaw_deg": 4.0, "screw_tight_deg": 30.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5, "touch_gasket_N": 0.05}
STAGES = ["screws loosened", "old gasket in the bin", "new gasket seated", "cover closed", "screws tight", "done"]
G_T, COVER_T = 0.0025, 0.008


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def state_preds(row, spec):
    v = spec["valve"]; C = np.array(v["center_xy"]); out = {}
    og = row["parts"]["old_gasket"]; p = np.array(og["pos"]); b = spec["bin"]; B = np.array(b["center_xy"])
    inside = abs(p[0] - B[0]) <= b["inner"][0] / 2 and abs(p[1] - B[1]) <= b["inner"][1] / 2 and p[2] < b["floor_z"] + b["wall_h"]
    out["old_gasket_in_bin"] = {"ok": bool(inside), "offset_from_bin_centre_mm": [round((p[0] - B[0]) * 1000, 1), round((p[1] - B[1]) * 1000, 1)],
                                "height_above_bin_floor_mm": round((p[2] - b["floor_z"]) * 1000, 1)}
    ng = row["parts"]["new_gasket"]; p = np.array(ng["pos"])
    lat = float(np.linalg.norm(p[:2] - C)) * 1000; dz = (p[2] - G_T / 2 - v["groove"]["floor_z"]) * 1000; tl = tilt_deg(ng["quat_wxyz"]); tl = min(tl, 180.0 - tl)   # the ring is the same on both sides
    out["new_gasket_seated"] = {"ok": bool(lat <= TOL["gasket_axis_mm"] and abs(dz) <= TOL["gasket_floor_mm"] and tl < TOL["gasket_tilt_deg"]),
                                "axis_offset_mm": round(lat, 3), "bottom_above_groove_floor_mm": round(dz, 3), "tilt_deg": round(tl, 3)}
    cv = row["parts"]["cover"]; p = np.array(cv["pos"])
    lat = float(np.linalg.norm(p[:2] - C)) * 1000; dz = (p[2] - COVER_T / 2 - v["seat_z"]) * 1000; tl = tilt_deg(cv["quat_wxyz"])
    dy = (yaw_deg(cv["quat_wxyz"]) - v["yaw_deg"] + 180.0) % 360.0 - 180.0; dy = min(abs(dy), abs(abs(dy) - 180.0))
    out["cover_closed"] = {"ok": bool(lat <= TOL["cover_axis_mm"] and abs(dz) <= TOL["cover_seat_mm"] and tl < TOL["cover_tilt_deg"] and dy <= TOL["cover_yaw_deg"]),
                           "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}
    sd = row.get("screw_deg", [0.0, 0.0])
    out["screws_tight"] = {"ok": bool(row.get("clamp_released_once") and row.get("clamp") and all(a <= TOL["screw_tight_deg"] for a in sd)),
                           "screw_deg": sd, "screw_max_deg": row.get("screw_max_deg"), "clamp_engaged": row.get("clamp"), "clamp_was_released": row.get("clamp_released_once")}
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
        for k in ("cover", "new_gasket"):
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = state_preds(trace[-1], spec)
    limit = {"cover": TOL["touch_N"], "old_gasket": TOL["touch_gasket_N"], "new_gasket": TOL["touch_gasket_N"]}
    def touched(r, other):                    # contact pairs of a part (whole names) with something that other(name) picks, from the touch limit on
        return [k for k, v in r.get("contacts", {}).items() for a, b in (k.split("|"), k.split("|")[::-1]) if a in limit and other(b) and v["F"] >= limit[a]]
    def touching(r):
        return touched(r, lambda n: n.startswith(("tool:", "robot:")))
    tch = touching(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if touching(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k in touched(r, lambda n: n == "floor")})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("clamp_released_once")), lambda r: state_preds(r, spec)["old_gasket_in_bin"]["ok"],
             lambda r: state_preds(r, spec)["new_gasket_seated"]["ok"], lambda r: state_preds(r, spec)["cover_closed"]["ok"],
             lambda r: state_preds(r, spec)["screws_tight"]["ok"]]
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
