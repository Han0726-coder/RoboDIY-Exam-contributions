#!/usr/bin/env python3
"""Verifier of oil-pan-and-cut-tofu: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The declared models' state is in the trace rows ('tofu': the oil
coverage, the bonds, crushed, the cuts, the fastest slice; every third row the slices' centres in mm and their tilts).

Success = at the end at least 80 % of the pan's cooking floor within 100 mm of its axis is oiled AND every slice of the
tofu lies in the pan (its centre within 100 mm of the pan's axis, its underside -2..+4 mm from the cooking floor, tilted
less than 10 deg) AND the tofu was never crushed AND it is cut into three equal pieces: exactly the bonds after slices 3
and 7 are cut (slices 0-3, 4-7, 8-11), both in the pan (every slice's centre within the pan's rim at each cut) AND the pan moved less than 25 mm (and 5 mm up or down) and never tilted 5 deg or
more AND, for the last >= 1 s, nothing of the robot or its tool touches the tofu or the pan (a touch counts from 0.5 N) and
every slice moves slower than 1 cm/s AND physics integrity (parts dynamic with gravity; no undeclared joint).

Stages (in order, each a state of the world): pan oiled, tofu lifted (every slice 20 mm above where it started), tofu in
the pan, cut in three in the pan, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"oil": 0.80, "in_pan_r_mm": 100.0, "under_low_mm": -2.0, "under_high_mm": 4.0, "slice_tilt_deg": 10.0, "pan_move_mm": 25.0,
       "pan_z_mm": 5.0, "pan_tilt_deg": 5.0, "still_lin_mps": 0.01, "hold_s": 1.0, "touch_N": 0.5, "lifted_mm": 20.0}
STAGES = ["pan oiled", "tofu lifted", "tofu in the pan", "cut in three in the pan", "done"]
WANT_BONDS = [1, 1, 1, 0, 1, 1, 1, 0, 1, 1, 1]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def touching(row):
    """What of the robot touches the tofu (all slices together) or the pan with at least touch_N. F, not N: the push of two
    jaws on a slice between them cancels in N."""
    f = {}
    for k, c in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        for x, y in ((a, b), (b, a)):
            if x.startswith(("robot:", "tool:")) and (y == "pan" or y.startswith("tofu_")):
                key = (x, "pan" if y == "pan" else "tofu"); f[key] = f.get(key, 0.0) + float(c["F"])
    return sorted(f"{x} on the {y}" for (x, y), v in f.items() if v >= TOL["touch_N"])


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


def cut_in_pan(xyz_rows, spec):
    """Was the tofu within the pan's rim when each of the two bonds opened? (the first row with positions after each cut)"""
    out = {}
    for b, want in enumerate(WANT_BONDS):
        r = next((r for r in xyz_rows if not r["tofu"]["bonds"][b]), None) if not want else None
        if r is not None:
            P = np.asarray(r["tofu"]["xyz_mm"], float); pan = np.asarray(r["parts"]["pan"]["pos"], float) * 1000
            far = float(np.hypot(P[:, 0] - pan[0], P[:, 1] - pan[1]).max())
            out[f"after_{b}"] = {"ok": far <= spec["pan"]["top_r"] * 1000, "t": r["t"], "farthest_slice_mm": round(far, 1)}
    return len(out) == WANT_BONDS.count(0) and all(c["ok"] for c in out.values()), out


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
    cut_ok, cuts = cut_in_pan(xyz_rows, spec)
    preds["three_pieces"] = {"ok": list(tl["bonds"]) == WANT_BONDS and cut_ok, "bonds": tl["bonds"], "cuts": tl.get("cuts"), "wanted": WANT_BONDS,
                             "cut_in_pan": cuts}
    p0, p1 = first["parts"]["pan"], last["parts"]["pan"]
    dxy = math.hypot(p1["pos"][0] - p0["pos"][0], p1["pos"][1] - p0["pos"][1]) * 1000; dz = abs(p1["pos"][2] - p0["pos"][2]) * 1000
    pt = max(tilt(r["parts"]["pan"]["quat_wxyz"]) for r in trace)
    preds["pan_ok"] = {"ok": bool(dxy < TOL["pan_move_mm"] and dz < TOL["pan_z_mm"] and pt < TOL["pan_tilt_deg"]),
                       "moved_mm": round(dxy, 1), "dz_mm": round(dz, 1), "max_tilt_deg": round(pt, 2)}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        rob = touching(r)
        v = float((r.get("tofu") or {}).get("vmax", 0.0))
        if rob or v >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "robot_or_tool": rob, "slice_v_mps": round(v, 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    z0 = np.asarray(xyz_rows[0]["tofu"]["xyz_mm"], float)[:, 2] / 1000.0
    conds = [lambda r: float((r.get("tofu") or {}).get("oil", 0.0)) >= TOL["oil"],
             lambda r: bool((r.get("tofu") or {}).get("xyz_mm")) and bool(np.all(np.asarray(r["tofu"]["xyz_mm"], float)[:, 2] / 1000.0 - z0 >= TOL["lifted_mm"] / 1000)),
             lambda r: in_pan(r, spec)[0],
             lambda r: cut_ok and in_pan(r, spec)[0] and list(r["tofu"]["bonds"]) == WANT_BONDS]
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
