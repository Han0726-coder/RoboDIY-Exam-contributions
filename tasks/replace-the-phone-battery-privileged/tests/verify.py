#!/usr/bin/env python3
"""Verifier of replace-the-phone-battery: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. Besides poses and contacts it reads the scene's extra state in
every trace row: screw_deg (0 at the seat, loosening positive), clamp (the screws hold the cover), cover_unscrewed and
cover_was_off (latched), clips_closed, seat (every part against its seat in the phone: mm along, mm across, mm up, tilt, yaw off),
old_plug_on, new_plug_clicked, flex_torn (latched), glue_pull_N (the pull on the glued battery), chip_N (the robot's push on a
plug's fuse chip, averaged over the 1/30 s like the N of a contact row).

Success requires the cell swap and reassembly, intact adhesive and flexes, six released and still workpieces
plus the two extracted tabs resting on the mat, and a clean physics audit. See state_preds and the 30 Hz damage rows.

usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bin_floor_mm": 15.0, "battery_side_mm": 1.5, "battery_height_mm": 0.5, "battery_tilt_deg": 1.0, "battery_yaw_deg": 3.0, "plug_height_mm": 0.5, "plug_side_mm": 1.0,
       "cover_height_mm": 0.5, "cover_side_mm": 1.3, "cover_yaw_deg": 2.0, "screw_tight_deg": 30.0, "pull_N": 16.0, "strip_pull_N": 18.0, "strip_grip_N": 48.0, "strip_angle_deg": 25.0, "fragile_N": 5.0, "chip_N": 5.0, "plug_N": 40.0,
       "force_window_s": 0.1, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["screws loosened", "cover off", "cable unplugged", "old connector off", "strips out", "old battery in the bin", "new battery in the pocket", "new connector clicked", "cable plugged in", "cover clipped on", "screws tight", "done"]
COVER_HALF, BATT_HALF, BATT_T = (0.080, 0.0385), (0.045, 0.027), 0.007
PARTS = ("cover", "old_battery", "old_plug", "new_battery", "new_plug", "cable_plug", "tab_a", "tab_b")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def corners(st, half, z=0.0):
    R, p = rot(st["quat_wxyz"]), np.array(st["pos"], float)
    return [p + R @ np.array([sx * half[0], sy * half[1], z]) for sx in (-1, 1) for sy in (-1, 1)]


def state_preds(r, spec, mat_support):
    """The conditions on the state of the world in one row."""
    P, seat, out = r["parts"], r["seat"], {}
    b, c = spec["bin"], P["old_battery"]; m = np.array(c["pos"]) + rot(c["quat_wxyz"])[:, 2] * BATT_T / 2
    low = 1000 * (min(v[2] for z in (0.0, BATT_T) for v in corners(c, BATT_HALF, z)) - b["floor_z"])
    out["old_battery_in_bin"] = {"ok": bool(all(abs(m[i] - b["center_xy"][i]) <= b["inner"][i] / 2 for i in (0, 1)) and m[2] < b["rim_z"] and low <= TOL["bin_floor_mm"]),
                                 "offset_mm": [round(1000 * float(m[i] - b["center_xy"][i]), 1) for i in (0, 1)], "lowest_corner_above_floor_mm": round(float(low), 2)}
    x, y, up, tilt, yaw = seat["new_battery"]
    out["new_battery_in_pocket"] = {"ok": bool(math.hypot(x, y) <= TOL["battery_side_mm"] and abs(up) <= TOL["battery_height_mm"] and tilt < TOL["battery_tilt_deg"] and abs(yaw) <= TOL["battery_yaw_deg"]),
                                    "side_mm": round(math.hypot(x, y), 2), "height_mm": up, "tilt_deg": tilt, "yaw_off_deg": yaw}
    x, y, up, tilt, yaw = seat["new_plug"]
    out["new_connector_in"] = {"ok": bool(r["new_plug_clicked"] and abs(up) <= TOL["plug_height_mm"] and math.hypot(x, y) <= TOL["plug_side_mm"]),
                               "clicked": r["new_plug_clicked"], "height_mm": up, "side_mm": round(math.hypot(x, y), 2)}
    x, y, up, _, _ = seat["cable_plug"]
    out["cover_cable_in"] = {"ok": bool(r["cable_was_off"] and r["cable_on"] and abs(up) <= TOL["plug_height_mm"] and math.hypot(x,y) <= TOL["plug_side_mm"]),
                             "clicked": r["cable_on"], "height_mm": up, "side_mm": round(math.hypot(x,y), 2)}
    x, y, _, tilt, yaw = seat["cover"]; ups = [1000 * (v[2] - spec["phone"]["cover_seat_z"]) for v in corners(P["cover"], COVER_HALF)]
    out["cover_closed"] = {"ok": bool(max(abs(u) for u in ups) <= TOL["cover_height_mm"] and math.hypot(x, y) <= TOL["cover_side_mm"] and abs(yaw) <= TOL["cover_yaw_deg"] and all(r["clips_closed"])),
                           "worst_corner_mm": round(float(max(ups, key=abs)), 3), "side_mm": round(math.hypot(x, y), 2), "yaw_off_deg": yaw, "clips_closed": f"{sum(r['clips_closed'])} of {len(r['clips_closed'])}"}
    out["screws_tight"] = {"ok": bool(r["cover_unscrewed"] and r["clamp"] and all(a <= TOL["screw_tight_deg"] for a in r["screw_deg"])),
                           "screw_deg": r["screw_deg"], "were_loosened": r["cover_unscrewed"], "hold_the_cover": r["clamp"]}
    on_mat = []
    for key in ("tab_a", "tab_b"):
        body = P[key]
        centre = np.asarray(body["pos"])
        low = centre[2] - np.abs(rot(body["quat_wxyz"])[2]) @ np.array([.00045, .0032, .0034])
        # A sleeping tab can stop issuing contact reports. Keep its last support
        # until it leaves the mat's height band.
        contact = r["contacts"].get("bench_mat|" + key, {}).get("N", 0.) > 0
        mat_support[key] = bool(abs(low - spec["worktop_z"]) <= .0015 and (contact or mat_support.get(key, False)))
        on_mat.append(mat_support[key])
    out["strips_on_mat"] = {"ok": all(t["out"] for t in r["strips"]) and bool(all(on_mat)), "on_mat": [bool(v) for v in on_mat]}
    return out


def pressed(row, names, force="N"):
    """The robot's and its tools' push on any of `names`, added over the pairs (N: the vector sum averaged over the 1/30 s; F: all
    contact points added up, the worst physics step), and the pairs that touch."""
    keys = [k for k, v in row.get("contacts", {}).items() if set(k.split("|")) & set(names) and v["F"] > 0.005 and any(n.startswith(("tool:", "robot:")) for n in k.split("|"))]
    loads = row.get("jaw_N", {}) if force == "N" else {}
    return sum(loads.get(k, row["contacts"][k][force]) for k in keys), keys


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}}, "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    mat_support = {}
    states = [state_preds(r, spec, mat_support) for r in trace]
    last, final = trace[-1], dict(states[-1])
    final["cover_was_off"] = {"ok": bool(last["cover_was_off"])}
    final["cover_cable_intact"] = {"ok": not any(r["cable_torn"] for r in trace), "max_connected_reach_mm": max((r["cable_reach_mm"] for r in trace if r["cable_on"]), default=0)}
    final["flex_not_torn"] = {"ok": not last["flex_torn"]}
    # forces: the push N, as the median over every 0.1 s window (3 rows at 30 Hz); the cell lift uses the same median
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = lambda f: max(float(np.median(f[i:i + n])) for i in range(len(f) - n + 1))   # noqa: E731
    pull = peak([float(r["glue_pull_N"]) for r in trace])
    final["battery_not_yanked"] = {"ok": bool(not last["cell_bent"] and pull <= TOL["pull_N"]), "peak_pull_N": round(pull, 2)}
    strip_peaks = []
    for i, d in enumerate(spec["strips"]):
        loads = []
        for r in trace:
            t = r["strips"][i]
            loads.append((t["pull_N"], t["angle_deg"] if t["pull_N"] > d["resistance_N"]/2 else 0., t["grip_N"]))
            if t["out"] or t["torn"]:
                break
        windows = np.lib.stride_tricks.sliding_window_view(np.asarray(loads), n, axis=0)
        force, angle, grip = np.median(windows, axis=-1).max(axis=0).tolist()
        strip_peaks.append({"pull_N": force, "loaded_angle_deg": angle, "jaw_load_N": grip})
    final["strips_intact"] = {"ok": all(not t["torn"] for t in last["strips"]) and all(
        v["pull_N"] <= TOL["strip_pull_N"] and v["loaded_angle_deg"] <= TOL["strip_angle_deg"]
        and v["jaw_load_N"] <= TOL["strip_grip_N"] for v in strip_peaks), "peak_medians": strip_peaks}
    for name, names, lim in (("fragile_parts_unharmed", ("fragile",), "fragile_N"), ("fuse_chip_unharmed", None, "chip_N"), ("plugs_not_crushed", ("old_plug", "new_plug", "cable_plug"), "plug_N")):
        p = peak([pressed(r, names)[0] if names else float(r["chip_N"]) for r in trace]); final[name] = {"ok": bool(p <= TOL[lim]), "peak_median_push_N": round(p, 2)}
        if names:                                        # for information: the contact points' forces added up
            final[name]["peak_median_contact_sum_N"] = round(peak([pressed(r, names, "F")[0] for r in trace]), 2)
    # released, still, and all of it held for the last second
    off = set(PARTS) | {"screw0", "screw1", "phone", "fragile"}
    tf = last["t"]; i0 = next(i for i, r in enumerate(trace) if r["t"] >= tf - TOL["hold_s"] - 1e-4); bad = None; vmax = wmax = 0.0
    for i in range(max(i0, 1), len(trace)):
        a, r = trace[i - 1], trace[i]; dt = max(r["t"] - a["t"], 1e-6)
        lin = max(math.dist(r["parts"][k]["pos"], a["parts"][k]["pos"]) for k in PARTS) / dt
        ang = max(2 * math.acos(min(1.0, abs(float(np.dot(r["parts"][k]["quat_wxyz"], a["parts"][k]["quat_wxyz"]))))) for k in PARTS) / dt
        vmax, wmax = max(vmax, lin), max(wmax, ang)
        failed = [k for k, v in states[i].items() if not v["ok"]]; tch = pressed(r, off)[1]
        if bad is None and (failed or tch or r.get("vacuum") or r.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]):
            bad = {"t": r["t"], "failed": failed, "contacts": tch, "lin_mps": round(lin, 4), "ang_rps": round(ang, 3)}
    tch = pressed(last, off)[1]
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(vmax < TOL["still_lin_mps"] and wmax < TOL["still_ang_rps"]), "max_lin_mps": round(vmax, 5), "max_ang_rps": round(wmax, 5)}
    final["hold_1s_final"] = {"ok": bool(bad is None and tf - trace[i0]["t"] >= TOL["hold_s"] - 0.04), "window_s": round(tf - trace[i0]["t"], 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k.split("|") and any(p in k.split("|") for p in PARTS) and v["F"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa, joints = audit.get("parts", {}), audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    holds = lambda name: (lambda i: states[i][name]["ok"])   # noqa: E731
    conds = [lambda i: trace[i]["cover_unscrewed"], lambda i: trace[i]["cover_was_off"], lambda i: trace[i]["cable_was_off"], lambda i: not trace[i]["old_plug_on"], lambda i: all(t["out"] for t in trace[i]["strips"]), holds("old_battery_in_bin"),
             holds("new_battery_in_pocket"), holds("new_connector_in"), holds("cover_cable_in"), holds("cover_closed"), holds("screws_tight")]
    stages, i = [], 0                                    # a stage: its condition holds at or after the time of the stage before it
    for name, cond in zip(STAGES[:-1], conds):
        i = next((k for k in range(i, len(trace)) if cond(k)), None) if i is not None else None
        stages.append({"name": name, "ok": i is not None, "t": trace[i]["t"] if i is not None else None})
    done = bool(success and i is not None)
    stages.append({"name": "done", "ok": done, "t": tf if done else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
