#!/usr/bin/env python3
"""Verifier of overhaul-the-coolant-pump: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on
the record the robot service wrote.

Success = the old gasket and the worn bearing lie in the scrap bin; the new bearing is seated (its lower face within 0.3 mm
of the bore's shoulder, axis within 0.5 mm of the bore axis, tilt < 1 deg) and its inner ring was never overloaded (axial
force of the robot and its tools within 13.5 mm of its axis, normal + friction, <= 40 N as the mean over any 1/30 s); the new
gasket is seated, either side up (axis within 0.4 mm, bottom within 0.4 mm of the groove floor, tilt < 1.5 deg); the cover is closed (on its
seat within 0.4 mm, axis within 1 mm, tilt < 1 deg, yaw within 6 deg mod 180); both screws are tight (within 30 deg of their
seat after the clamp was released, clamp engaged again); the drain plug was opened (>= 360 deg) and is closed (within 30 deg
of its seat); the drain boss was never pressed with more than 150 N (per 1/30 s the smaller of the contact force on it, which adds up
the sizes of all contact points, and the net force at the wrist; median over any 0.1 s; not while the tool is jammed on the plug, contact force there > 5000 N) AND, for the last >= 1 s, all of
the above holds, nothing of the robot or its tool touches a part or the drain plug, no vacuum hold, and the cover, the new gasket and the new bearing are still
(pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND no part ever touched the floor AND physics integrity.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bearing_seat_mm": 0.3, "bearing_axis_mm": 0.5, "bearing_tilt_deg": 1.0, "inner_ring_axial_N": 40.0, "inner_ring_window_s": 0.0333,
       "gasket_axis_mm": 0.4, "gasket_floor_mm": 0.4, "gasket_tilt_deg": 1.5, "cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0,
       "cover_yaw_deg": 6.0, "screw_tight_deg": 30.0, "drain_open_deg": 360.0, "drain_tight_deg": 30.0, "drain_boss_force_N": 150.0, "hex_jam_N": 5000.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["drain plug opened", "screws loosened", "old gasket in the bin", "worn bearing in the bin", "new bearing seated", "new gasket seated", "cover closed", "screws tight",
          "drain plug closed", "done"]
G_T, COVER_T, B_W = 0.0025, 0.008, 0.012
PARTS = ("cover", "old_gasket", "new_gasket", "worn_bearing", "new_bearing")
INSTALLED = ("cover", "new_gasket", "new_bearing")      # must be still; scrap may settle in the bin (a bearing leaning on the old gasket creeps for minutes)


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def state_preds(row, spec):
    v = spec["pump"]; C = np.array(v["center_xy"]); out = {}
    b = spec["bin"]; B = np.array(b["center_xy"])
    for k in ("old_gasket", "worn_bearing"):
        p = np.array(row["parts"][k]["pos"])
        inside = abs(p[0] - B[0]) <= b["inner"][0] / 2 and abs(p[1] - B[1]) <= b["inner"][1] / 2 and p[2] < b["floor_z"] + b["wall_h"]
        out[k + "_in_bin"] = {"ok": bool(inside), "offset_from_bin_centre_mm": [round((p[0] - B[0]) * 1000, 1), round((p[1] - B[1]) * 1000, 1)],
                              "height_above_bin_floor_mm": round((p[2] - b["floor_z"]) * 1000, 1)}
    nb = row["parts"]["new_bearing"]; p = np.array(nb["pos"]); w, x, y, z = nb["quat_wxyz"]
    ax = np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])      # the bearing's axis; either face may be down
    lat = float(np.linalg.norm(p[:2] - C)) * 1000; dz = (p[2] - B_W / 2 * abs(ax[2]) - spec["bore"]["shoulder_z"]) * 1000
    tl = math.degrees(math.acos(min(1.0, abs(ax[2]))))
    out["new_bearing_seated"] = {"ok": bool(abs(dz) <= TOL["bearing_seat_mm"] and lat <= TOL["bearing_axis_mm"] and tl < TOL["bearing_tilt_deg"]),
                                 "above_shoulder_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tl, 3)}
    ng = row["parts"]["new_gasket"]; p = np.array(ng["pos"])
    lat = float(np.linalg.norm(p[:2] - C)) * 1000; dz = (p[2] - G_T / 2 - v["groove"]["floor_z"]) * 1000; tl = tilt_deg(ng["quat_wxyz"]); tl = min(tl, 180.0 - tl)      # the ring is the same on both sides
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
    vd = row.get("drain_deg", 0.0); vm = row.get("drain_max_deg", 0.0)
    out["drain_closed"] = {"ok": bool(vm >= TOL["drain_open_deg"] and vd <= TOL["drain_tight_deg"]), "drain_deg": vd, "drain_max_deg": vm,
                          "thread_hand": spec["drain"]["thread_hand"]}
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    parts = list(PARTS)
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in INSTALLED:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = state_preds(trace[-1], spec)
    def touching(r):
        return [k for k, v in r.get("contacts", {}).items() if v["F"] > 0 and set(k.split("|")) & {*parts, "drain_plug"} and ("tool:" in k or "robot:" in k)]      # whole names; F = 0: only near
    tch = touching(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if touching(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if set(k.split("|")) & set(parts) and "floor" in k.split("|") and v["F"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    vmax = max(r.get("drain_deg", 0.0) for r in trace)
    final["drain_opened"] = {"ok": bool(vmax >= TOL["drain_open_deg"]), "max_open_deg": round(vmax, 2), "thread_hand": spec["drain"]["thread_hand"],
                            "first_open_t": next((r["t"] for r in trace if r.get("drain_deg", 0.0) >= TOL["drain_open_deg"]), None)}
    fs = []
    for r in trace:
        f, pr, net = 0.0, None, 0.0
        for k, v in r.get("contacts", {}).items():
            if ("tool:" in k or "robot:" in k) and "drain_boss" in k.split("|"):
                f = max(f, v["F"]); n = v.get("N", v["F"])                 # N: the pair's net push; records from before platform 0.5.0 have none
                if pr is None or n > net: net, pr = n, {"t": r["t"], "pair": k, "z": v["z"], "net_push_N": n, "contact_points_N": v["F"], "wrist_N": r["wrist_N"]}
        # turned on against its seat, the hex jams in a socket: boss and wrist then read up to thousands of N without a push. Measured on the hex: jam
        # 6.5 to 57 kN, turning up to 4.1 kN; real pushes on washer and wall with the hex in the socket stay below 3.6 kN but for single rows, so they count
        jam = any(v["F"] > TOL["hex_jam_N"] and "drain_plug" in k.split("|") and ("tool:" in k or "robot:" in k) for k, v in r.get("contacts", {}).items())
        fs.append((0.0 if jam else min(net, r["wrist_N"]), pr, f, net))    # not F, which adds up the sizes of all points: a socket loaded on the plug that only rubs on the wall read twice its push
    fmax, where = 0.0, None
    for i in range(len(fs) - 2):
        med = sorted(x[0] for x in fs[i:i + 3])[1]
        if med > fmax:
            fmax, where = med, fs[i + 1][1]
    final["drain_pocket_undamaged"] = {"ok": bool(fmax <= TOL["drain_boss_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "at": where,
                                      "net_push_on_boss_N_0p1s_median": round(max(sorted(x[3] for x in fs[i:i + 3])[1] for i in range(len(fs) - 2)), 2),      # these three for information
                                      "contact_alone_N_0p1s_median": round(max(sorted(x[2] for x in fs[i:i + 3])[1] for i in range(len(fs) - 2)), 2),
                                      "contact_alone_single_sample_max_N": round(max(x[2] for x in fs), 2)}
    # inner-ring load: impulse / time of every row (1/30 s). Over 0.1 s one fast stroke of a flat punch, through the shoes in 0.03 s, read 36 N and passed
    imp = [float(r.get("inner_ring_axial_impulse_Ns", 0.0)) for r in trace]
    load = [imp[i] / max(trace[i]["t"] - trace[i - 1]["t"], 1e-6) for i in range(1, len(imp))]
    im = int(np.argmax(load))
    final["inner_ring_not_overloaded"] = {"ok": bool(load[im] <= TOL["inner_ring_axial_N"] and "inner_ring_axial_impulse_Ns" in trace[-1]), "peak_N_1_30s_mean": round(load[im], 2),
                                          "at_t": trace[im + 1]["t"], "tool": trace[im + 1]["tool"], "single_step_peak_N": round(max(float(r.get("inner_ring_axial_N", 0.0)) for r in trace), 2)}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    sp = lambda r, k: state_preds(r, spec)[k]["ok"]
    conds = [lambda r: r.get("drain_deg", 0.0) >= TOL["drain_open_deg"], lambda r: bool(r.get("clamp_released_once")),
             lambda r: sp(r, "old_gasket_in_bin"), lambda r: sp(r, "worn_bearing_in_bin"), lambda r: sp(r, "new_bearing_seated"),
             lambda r: sp(r, "new_gasket_seated"), lambda r: sp(r, "cover_closed"),
             lambda r: sp(r, "screws_tight"), lambda r: sp(r, "drain_closed")]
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
