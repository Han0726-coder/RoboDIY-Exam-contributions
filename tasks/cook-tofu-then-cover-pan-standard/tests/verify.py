#!/usr/bin/env python3
"""Verifier of cook-tofu-then-cover-pan (tofu dinner): judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The declared models' state is in the trace rows ('tofu': the oil
coverage, the bonds, crushed, the cuts, the fastest slice; every third row the slices' centres in mm and their tilts).

Success = at the end at least 90 % of the pan's cooking floor within 100 mm of its axis is oiled AND every slice of the
tofu lies in the pan (its centre within 80 mm of the pan's axis, its underside -2..+4 mm from the cooking floor, tilted
less than 10 deg) AND the tofu was never crushed AND it is cut into three equal pieces: exactly the bonds after slices 3
and 7 are cut (slices 0-3, 4-7, 8-11), each while the block was in the pan (every slice's centre within 110 mm of the pan's
axis, below its rim) AND the lid is on the pan (its centre within 10 mm of the pan's axis, its disc's
underside -2..+5 mm from the rim's top (the root of the handle, which it rests on, is 3 to 5 mm higher), tilted less than 3 deg, touching the pan) AND the pan moved less than 25 mm (and
5 mm up or down) from where it came to rest after the bump (1.5 s after the bump ended; from its start if there was no
bump) and never tilted 5 deg or more AND nothing fell (no slice and not the lid ever below z 0.80) AND, for the last >= 1 s,
nothing of the robot or its tool touches the tofu, the pan or the lid (0.5 N or more), every slice moves slower than 1 cm/s and the lid
too AND physics integrity (parts dynamic with gravity, the declared bump block dynamic with gravity disabled; no
undeclared joint).

Stages (in order, each a state of the world): pan oiled, tofu lifted (every slice 20 mm above where it started), tofu in
the pan, cut in three in the pan, pan covered, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"oil": 0.90, "lid_axis_mm": 10.0, "lid_low_mm": -2.0, "lid_high_mm": 5.0, "lid_tilt_deg": 3.0, "drop_z": 0.80,
       "settle_after_bump_s": 1.5, "in_pan_r_mm": 80.0, "under_low_mm": -2.0, "under_high_mm": 4.0, "slice_tilt_deg": 10.0, "pan_move_mm": 25.0,
       "pan_z_mm": 5.0, "pan_tilt_deg": 5.0, "still_lin_mps": 0.01, "hold_s": 1.0, "lifted_mm": 20.0, "touch_N": 0.5, "cut_r_mm": 110.0}
STAGES = ["pan oiled", "tofu lifted", "tofu in the pan", "cut in three in the pan", "pan covered", "done"]
DECLARED_GRAVITY_OFF = {"bumper"}
WANT_BONDS = [1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def touching(row, pred):
    out = set()
    for k, v in row.get("contacts", {}).items():
        if v["F"] < TOL["touch_N"]:                              # only near each other, or a trace of a touch
            continue
        a, _, b = k.partition("|")
        if pred(a):
            out.add(b)
        if pred(b):
            out.add(a)
    return out


def in_pan(row, spec):
    tf = row.get("tofu") or {}
    if not tf.get("xyz_mm"):
        return False, {}
    P = np.asarray(tf["xyz_mm"], float) / 1000.0; tl = tf.get("tilt_deg") or [0.0] * len(P)
    pan = row["parts"]["pan"]; floor = pan["pos"][2] + spec["pan"]["base_t"]
    r = np.hypot(P[:, 0] - pan["pos"][0], P[:, 1] - pan["pos"][1]) * 1000
    under = (P[:, 2] - spec["tofu"]["size"][2] / 2 - floor) * 1000
    ok = bool(np.all(r <= TOL["in_pan_r_mm"]) and np.all(under >= TOL["under_low_mm"]) and np.all(under <= TOL["under_high_mm"])
              and max(tl) < TOL["slice_tilt_deg"])
    return ok, {"max_from_axis_mm": round(float(r.max()), 1), "underside_mm": [round(float(under.min()), 1), round(float(under.max()), 1)],
                "max_tilt_deg": round(float(max(tl)), 1)}


def cuts_in_pan(rows, spec):
    """Was the whole block in the pan (over its floor, below its rim) when each of the two bonds was cut?"""
    want = [b for b, on in enumerate(WANT_BONDS) if not on]; done = {}; P = None
    for r in rows:
        if r["tofu"].get("xyz_mm"):
            P = np.asarray(r["tofu"]["xyz_mm"], float)           # every third row
        for b in want:
            if b not in done and not r["tofu"]["bonds"][b] and P is not None:
                c = np.asarray(r["parts"]["pan"]["pos"], float) * 1000
                done[b] = bool(np.all(np.hypot(P[:, 0] - c[0], P[:, 1] - c[1]) <= TOL["cut_r_mm"])
                               and np.all(P[:, 2] > c[2]) and np.all(P[:, 2] < c[2] + spec["pan"]["lip_h"] * 1000))
    return len(done) == len(want) and all(done.values())


def lid_on(row, spec):
    pan, lid = row["parts"]["pan"], row["parts"]["lid"]
    rim = pan["pos"][2] + spec["pan"]["lip_h"]
    off = math.hypot(lid["pos"][0] - pan["pos"][0], lid["pos"][1] - pan["pos"][1]) * 1000; dz = (lid["pos"][2] - rim) * 1000
    tl = tilt(lid["quat_wxyz"])
    return (off <= TOL["lid_axis_mm"] and TOL["lid_low_mm"] <= dz <= TOL["lid_high_mm"] and tl < TOL["lid_tilt_deg"]), off, dz, tl


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    rows = [r for r in trace if isinstance(r.get("tofu"), dict) and "bonds" in r["tofu"]]
    xyz_rows = [r for r in rows if r["tofu"].get("xyz_mm")]
    if len(trace) < 40 or not xyz_rows:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "model_rows": len(rows)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    first, last = trace[0], trace[-1]; tl = rows[-1]["tofu"]; tf = last["t"]
    preds = {"oiled": {"ok": float(tl["oil"]) >= TOL["oil"], "coverage": tl["oil"], "required": TOL["oil"]}}
    ok, det = in_pan(xyz_rows[-1], spec)
    preds["tofu_in_pan"] = {"ok": ok, "at_t": xyz_rows[-1]["t"], **det}
    crushed_t = next((r["t"] for r in rows if int(r["tofu"].get("crushed", 0))), None)
    preds["not_crushed"] = {"ok": crushed_t is None, "crushed_t": crushed_t}
    cut_ok = cuts_in_pan(rows, spec)
    preds["three_pieces"] = {"ok": list(tl["bonds"]) == WANT_BONDS and cut_ok, "cut_in_pan": cut_ok, "bonds": tl["bonds"], "cuts": tl.get("cuts"), "wanted": WANT_BONDS}
    t_end = next((r["t"] for r in trace if r.get("bump") == "done"), None)
    p0 = first["parts"]["pan"]
    if t_end is not None:
        later = [r for r in trace if r["t"] >= t_end + TOL["settle_after_bump_s"]]
        if later:
            p0 = later[0]["parts"]["pan"]
    p1 = last["parts"]["pan"]
    dxy = math.hypot(p1["pos"][0] - p0["pos"][0], p1["pos"][1] - p0["pos"][1]) * 1000; dz = abs(p1["pos"][2] - p0["pos"][2]) * 1000
    pt = max(tilt(r["parts"]["pan"]["quat_wxyz"]) for r in trace)
    preds["pan_ok"] = {"ok": bool(dxy < TOL["pan_move_mm"] and dz < TOL["pan_z_mm"] and pt < TOL["pan_tilt_deg"]),
                       "moved_mm": round(dxy, 1), "dz_mm": round(dz, 1), "max_tilt_deg": round(pt, 2), "bump_ended_t": t_end,
                       "bump_started_t": next((r["t"] for r in trace if r.get("bump") in ("push", "back", "done")), None)}
    ok_l, off, dzl, tll = lid_on(last, spec)
    on_pan = any("pan" in touching(r, lambda n: n == "lid") for r in trace[-3:])
    preds["lid_on"] = {"ok": bool(ok_l and on_pan), "off_axis_mm": round(off, 1), "underside_above_rim_mm": round(dzl, 1),
                       "tilt_deg": round(tll, 2), "touching_pan": on_pan}
    low = min([min(np.asarray(r["tofu"]["xyz_mm"], float)[:, 2]) / 1000.0 for r in xyz_rows] + [9.0])
    lowl = min(r["parts"]["lid"]["pos"][2] for r in trace)
    preds["nothing_dropped"] = {"ok": bool(low >= TOL["drop_z"] and lowl >= TOL["drop_z"]), "lowest_slice_z": round(low, 4), "lowest_lid_z": round(lowl, 4)}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        rob = sorted(c for c in touching(r, lambda n: n.startswith("tofu_") or n in ("pan", "lid")) if c.startswith(("robot:", "tool:")))
        v = float((r.get("tofu") or {}).get("vmax", 0.0)); vl = float(np.linalg.norm(r["parts"]["lid"]["linvel"]))
        if rob or v >= TOL["still_lin_mps"] or vl >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "robot_or_tool": rob, "slice_v_mps": round(v, 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and v.get("rigid_body_enabled", True)
                                                            and (v["gravity_disabled"] if k in DECLARED_GRAVITY_OFF else not v["gravity_disabled"]) for k, v in parts.items())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    z0 = np.asarray(xyz_rows[0]["tofu"]["xyz_mm"], float)[:, 2] / 1000.0
    conds = [lambda r: float((r.get("tofu") or {}).get("oil", 0.0)) >= TOL["oil"],
             lambda r: bool((r.get("tofu") or {}).get("xyz_mm")) and bool(np.all(np.asarray(r["tofu"]["xyz_mm"], float)[:, 2] / 1000.0 - z0 >= TOL["lifted_mm"] / 1000)),
             lambda r: in_pan(r, spec)[0],
             lambda r: cut_ok and in_pan(r, spec)[0] and list(r["tofu"]["bonds"]) == WANT_BONDS,
             lambda r: lid_on(r, spec)[0]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in rows if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf,
            "max_pressure_Pa": max(float((r.get("tofu") or {}).get("p", 0.0)) for r in trace)}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
