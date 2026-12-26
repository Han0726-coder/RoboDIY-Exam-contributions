#!/usr/bin/env python3
"""Verifier of salad-with-tofu-on-top (tofu salad): judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The salad pieces' centres are in the trace rows (every third
row, in mm, in the order of scene_spec pieces), with per-row summaries the scene computes from the same poses (the
fastest piece, the pieces that ever left the bowl's footprint) and the bump's phase.

Mixing index M: for every piece, the fraction of its 6 nearest pieces (3D, centre to centre) of the other colour,
averaged over all 48 pieces (the unmixed start gives M ~ 0.02; a random mix ~ 0.5).

Success = at the end M >= 0.30 AND nothing is spilled (at the end every piece's centre is within the bowl's inner radius
+ 3 mm of its axis, between its inner floor - 3 mm and its rim top; no piece ever left the bowl's footprint, its centre
farther than the outer wall + 10 mm from the axis) AND the bowl stands (tilt < 5 deg over the last 1 s) and moved less
than 30 mm from where it came to rest after the bump (1.5 s after the bump ended, or its last pose if the episode ended
before that; from its start if there was no bump)
AND the tofu lies on the salad in one piece (every slice's centre within 85 mm of the bowl's axis, its underside at
least 6 mm above the inner floor, its top at least 40 mm below the rim, tilted less than 30 deg, either face up; never crushed, every bond
intact) AND the lid is seated on the bowl (its centre within 4 mm of the bowl's axis, its underside within 2 mm of the rim's
top, tilted < 3 deg, touching the bowl) AND, for the last >= 1 s, nothing of the robot or its tool touches the bowl,
the lid, the salad or the tofu (a touch counts from 0.5 N, on the salad and the tofu from the weight of one piece or one
slice: 0.04 N, 0.16 N; F, since a squeeze between the jaws cancels in N), every piece moves slower than 2 cm/s, the tofu's slices, the lid and the bowl slower than
1 cm/s AND physics
integrity (the bowl and the lid dynamic with gravity, the declared disturbance block dynamic with gravity disabled; no
undeclared joint).

Stages (in order, each a state of the world): mixing under way (M >= 0.15), mixed (M >= 0.30), tofu on the salad, lid
seated on the bowl, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"mix": 0.30, "mix_half": 0.15, "in_bowl_mm": 3.0, "left_mm": 10.0, "bowl_move_mm": 30.0, "bowl_tilt_deg": 5.0,
       "settle_after_bump_s": 1.5, "lid_axis_mm": 4.0, "lid_rim_mm": 2.0, "lid_tilt_deg": 3.0, "piece_still_mps": 0.02,
       "still_lin_mps": 0.01, "hold_s": 1.0, "tofu_axis_mm": 85.0, "tofu_above_floor_mm": 6.0, "tofu_below_rim_mm": 40.0,
       "tofu_tilt_deg": 30.0, "touch_N": 0.5, "touch_salad_N": 0.04, "touch_tofu_N": 0.16}
STAGES = ["mixing under way", "mixed", "tofu on the salad", "lid seated on the bowl", "done"]
DECLARED_GRAVITY_OFF = {"nudger"}


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def touching(row, part):
    """What touches the part in this row (a pair that is only near each other is listed with 0 N)."""
    out = set(); least = TOL["touch_salad_N"] if part == "salad" else TOL["touch_tofu_N"] if part.startswith("tofu_") else TOL["touch_N"]
    for k, c in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and float(c.get("F", 0.0)) >= least:
            out.add(b if a == part else a)
    return out


def mix_index(P, red, k=6):
    P = np.asarray(P, float); red = np.asarray(red, bool)
    D = np.linalg.norm(P[:, None, :] - P[None, :, :], axis=-1); np.fill_diagonal(D, 9.0)
    nn = np.argsort(D, axis=1)[:, :k]
    return float(np.mean(red[nn] != red[:, None]))


def seated(row, spec):
    B, L = spec["bowl"], spec["lid"]
    bp, lp = row["parts"]["bowl"]["pos"], row["parts"]["lid"]["pos"]
    rim = bp[2] + B["base_t"] + B["depth"]
    off = math.hypot(lp[0] - bp[0], lp[1] - bp[1]); dz = lp[2] - rim; tl = tilt(row["parts"]["lid"]["quat_wxyz"])
    return off, dz, tl, (off <= TOL["lid_axis_mm"] / 1000 and abs(dz) <= TOL["lid_rim_mm"] / 1000 and tl < TOL["lid_tilt_deg"])


def tofu_on_salad(row, spec):
    tf = row.get("tofu") or {}
    if not tf.get("xyz_mm"):
        return False, {}
    B = spec["bowl"]; P = np.asarray(tf["xyz_mm"], float) / 1000.0; tl = [min(a, 180.0 - a) for a in tf.get("tilt_deg") or [0.0] * len(P)]
    bp = row["parts"]["bowl"]["pos"]; floor = bp[2] + B["base_t"]; rim = floor + B["depth"]; h = spec["tofu"]["size"][2] / 2
    r = np.hypot(P[:, 0] - bp[0], P[:, 1] - bp[1]) * 1000
    under = (P[:, 2] - h - floor) * 1000; below = (rim - (P[:, 2] + h)) * 1000
    ok = bool(np.all(r <= TOL["tofu_axis_mm"]) and np.all(under >= TOL["tofu_above_floor_mm"]) and np.all(below >= TOL["tofu_below_rim_mm"])
              and max(tl) < TOL["tofu_tilt_deg"])
    return ok, {"max_from_axis_mm": round(float(r.max()), 1), "lowest_underside_above_floor_mm": round(float(under.min()), 1),
                "highest_top_below_rim_mm": round(float(below.min()), 1), "max_tilt_deg": round(float(max(tl)), 1)}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    B = spec["bowl"]
    pieces = spec["pieces"]; red = np.array([p["colour"] == "red" for p in pieces])
    xyz_rows = [r for r in trace if isinstance(r.get("salad"), dict) and r["salad"].get("xyz_mm")]
    if len(trace) < 40 or not xyz_rows or len(xyz_rows[-1]["salad"]["xyz_mm"]) != len(pieces):
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "salad_rows": len(xyz_rows)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    first, last = trace[0], trace[-1]
    tf = last["t"]
    fx = xyz_rows[-1]; P = np.asarray(fx["salad"]["xyz_mm"], float) / 1000.0
    M = mix_index(P, red)
    M0 = mix_index(np.asarray(xyz_rows[0]["salad"]["xyz_mm"], float) / 1000.0, red)
    preds = {"mixed": {"ok": M >= TOL["mix"], "M": round(M, 4), "M_start": round(M0, 4), "required": TOL["mix"],
                       "at_t": fx["t"], "end_t": tf}}
    bp = np.asarray(fx["parts"]["bowl"]["pos"], float); floor = bp[2] + B["base_t"]; rim = floor + B["depth"]
    r = np.hypot(P[:, 0] - bp[0], P[:, 1] - bp[1])
    inside = (r <= B["r_in"] + TOL["in_bowl_mm"] / 1000) & (P[:, 2] >= floor - TOL["in_bowl_mm"] / 1000) & (P[:, 2] <= rim)
    out_now = [pieces[i]["name"] for i in np.nonzero(~inside)[0]]
    left = {}
    for row in trace:
        s = row.get("salad") or {}
        for n, t in (s.get("left") or {}).items():
            left.setdefault(n, t)
    for row in xyz_rows:
        Q = np.asarray(row["salad"]["xyz_mm"], float) / 1000.0; b = row["parts"]["bowl"]["pos"]
        rr = np.hypot(Q[:, 0] - b[0], Q[:, 1] - b[1])
        for i in np.nonzero(rr > B["r_in"] + B["wall"] + TOL["left_mm"] / 1000)[0]:
            left.setdefault(pieces[i]["name"], row["t"])
    preds["no_spill"] = {"ok": not out_now and not left, "outside_bowl_at_end": out_now, "left_bowl_first_t": left}
    t_end = next((row["t"] for row in trace if row.get("bump") == "done"), None)
    t_start = next((row["t"] for row in trace if row.get("bump") in ("push", "back", "done")), None)
    ref = first["parts"]["bowl"]["pos"]
    if t_start is not None:                                       # the bump's push is never charged to the robot, also when the episode ends in it
        later = [row for row in trace if t_end is not None and row["t"] >= t_end + TOL["settle_after_bump_s"]]
        ref = (later[0] if later else last)["parts"]["bowl"]["pos"]
    bl = last["parts"]["bowl"]["pos"]
    dxy = math.hypot(bl[0] - ref[0], bl[1] - ref[1]) * 1000
    win = [row for row in trace if row["t"] >= tf - TOL["hold_s"] - 1e-6]
    tb = max(tilt(row["parts"]["bowl"]["quat_wxyz"]) for row in win)
    preds["bowl_ok"] = {"ok": bool(dxy < TOL["bowl_move_mm"] and tb < TOL["bowl_tilt_deg"]), "moved_mm": round(dxy, 1),
                        "tilt_last_1s_deg": round(tb, 2), "bump_started_t": t_start, "bump_ended_t": t_end,
                        "bump_pushed_mm": round(1000 * math.hypot(ref[0] - first["parts"]["bowl"]["pos"][0], ref[1] - first["parts"]["bowl"]["pos"][1]), 1)}
    trows = [r for r in trace if isinstance(r.get("tofu"), dict) and "bonds" in r["tofu"]]
    txyz = [r for r in trows if r["tofu"].get("xyz_mm")]
    ok_t, det = tofu_on_salad(txyz[-1], spec) if txyz else (False, {})
    preds["tofu_on_salad"] = {"ok": ok_t, "at_t": txyz[-1]["t"] if txyz else None, **det}
    crushed_t = next((r["t"] for r in trows if int(r["tofu"].get("crushed", 0))), None)
    bonds = trows[-1]["tofu"]["bonds"] if trows else []
    preds["tofu_intact"] = {"ok": bool(trows) and crushed_t is None and all(int(b) for b in bonds), "crushed_t": crushed_t, "bonds": bonds}
    off, dz, tl, ok = seated(last, spec)
    on_bowl = any("bowl" in touching(row, "lid") for row in trace[-3:])
    preds["covered"] = {"ok": bool(ok and on_bowl), "lid_off_axis_mm": round(off * 1000, 1), "lid_above_rim_mm": round(dz * 1000, 1),
                        "lid_tilt_deg": round(tl, 2), "touching_bowl": on_bowl}
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for row in win:
        rob = sorted({f"{n}|{c}" for n in ("bowl", "lid", "salad") + tuple(f"tofu_{i}" for i in range(12)) for c in touching(row, n)
                      if c.startswith(("robot:", "tool:"))})
        vp = float((row.get("salad") or {}).get("vmax", 0.0))
        vt = float((row.get("tofu") or {}).get("vmax", 0.0))
        vb = max(float(np.linalg.norm(row["parts"][k]["linvel"])) for k in ("bowl", "lid"))
        if rob or vp >= TOL["piece_still_mps"] or vb >= TOL["still_lin_mps"] or vt >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": row["t"], "robot_or_tool": rob, "piece_v_mps": round(vp, 4), "bowl_lid_v_mps": round(vb, 4),
                                    "tofu_v_mps": round(vt, 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    pi_ok = bool(parts) and all(not v["kinematic"] and v.get("rigid_body_enabled", True)
                                and (v["gravity_disabled"] if k in DECLARED_GRAVITY_OFF else not v["gravity_disabled"]) for k, v in parts.items())
    preds["physics_integrity"] = {"ok": pi_ok and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints, "declared_gravity_off": sorted(DECLARED_GRAVITY_OFF)}
    success = all(p["ok"] for p in preds.values())
    conds = [lambda row: (row.get("salad") or {}).get("M", 0.0) >= TOL["mix_half"],
             lambda row: (row.get("salad") or {}).get("M", 0.0) >= TOL["mix"],
             lambda row: tofu_on_salad(row, spec)[0],
             lambda row: seated(row, spec)[3]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((row["t"] for row in trace if row["t"] >= t_prev and cond(row)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
