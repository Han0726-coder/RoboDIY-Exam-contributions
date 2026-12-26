#!/usr/bin/env python3
"""Verifier of change-the-bike-cassette: judges the recorded live episode from its files, with no learned judge and nothing the
agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on the
record the robot service wrote. The scene's extra state in every trace row: ring_deg (the lock ring's turn from its seat),
ring_threaded, fits, teeth_impulse_Ns and spacer_impulse_Ns (contact impulses of the robot on sprocket teeth and on the spacer since
the last row).

Success = at the end both worn sprockets lie in the scrap bin; on the hub, from below, the new second sprocket, the spacer and the
new smallest sprocket lie flat at their heights, the wide teeth in the wide groove; the lock ring is on its thread at its seat and the
cap is home AND the robot never pushed on a sprocket's teeth with more than 40 N nor on the spacer with more than 15 N (the sizes of
all its contact forces there added up, averaged over 1/30 s, the median over any 0.1 s) AND no part touched the floor AND, for the last >= 1 s, all of this holds, nothing of the robot touches a part and every part is still AND
physics integrity.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"height_mm": 0.3, "axis_mm": 1.2, "spacer_axis_mm": 1.5, "tilt_deg": 1.0, "wide_tooth_deg": 10.0, "ring_height_mm": 0.4, "ring_turn_deg": 20.0,
       "cap_height_mm": 0.5, "cap_tilt_deg": 3.0, "teeth_N": 40.0, "spacer_N": 15.0, "window_s": 0.1,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["axle cap off", "lock ring off", "worn smallest sprocket in the bin", "spacer off", "worn second sprocket in the bin", "new second sprocket seated",
          "spacer on", "new smallest sprocket seated", "lock ring tight", "axle cap home", "done"]
PARTS = ("cap", "lock_ring", "old_small", "spacer", "old_second", "new_second", "new_small")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def geom(row, sp, name, seat, thick=0.0):
    """A part against its place on the hub. With a thickness either face may be down (sprockets, spacer and lock ring are the same both ways up)."""
    p = row["parts"][name]; R = rot(p["quat_wxyz"]); pos = np.array(p["pos"], float); h = sp["hub"]; nz = float(R[2, 2])
    if thick and nz < 0:
        pos = pos + R[:, 2] * thick; nz = -nz
    return {"up_mm": round(1000 * (pos[2] - h["seat_z"] - sp["heights"][seat]), 3), "axis_mm": round(1000 * math.hypot(pos[0] - h["center_xy"][0], pos[1] - h["center_xy"][1]), 3),
            "tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, nz)))), 3), "tooth_off_deg": round(abs((math.degrees(math.atan2(R[1, 0], R[0, 0])) - h["yaw_deg"] + 180.0) % 360.0 - 180.0), 2)}


def in_bin(row, sp, name):
    p = row["parts"][name]; b = sp["bin"]; m = np.array(p["pos"], float) + rot(p["quat_wxyz"])[:, 2] * sp["sizes"]["sprocket_t"] / 2
    d = m[:2] - np.array(b["center_xy"])
    return {"ok": bool(abs(d[0]) <= b["inner"][0] / 2 and abs(d[1]) <= b["inner"][1] / 2 and b["floor_z"] - 0.002 <= m[2] <= b["rim_z"]),
            "off_mm": np.round(1000 * d, 1).tolist(), "above_floor_mm": round(1000 * (m[2] - b["floor_z"]), 1)}


def seated(row, sp, name, seat):
    spacer = name == "spacer"; g = geom(row, sp, name, seat, sp["sizes"]["spacer_t" if spacer else "sprocket_t"])
    ok = abs(g["up_mm"]) <= TOL["height_mm"] and g["axis_mm"] <= TOL["spacer_axis_mm" if spacer else "axis_mm"] and g["tilt_deg"] <= TOL["tilt_deg"]
    return {"ok": bool(ok and (spacer or g["tooth_off_deg"] <= TOL["wide_tooth_deg"])), **{k: v for k, v in g.items() if not (spacer and k == "tooth_off_deg")}}


def ring_tight(row, sp):
    g = geom(row, sp, "lock_ring", "lock_ring", sp["sizes"]["lock_ring_h"]); d = float(row.get("ring_deg", 1e9))
    return {"ok": bool(row.get("ring_threaded") and d <= TOL["ring_turn_deg"] and abs(g["up_mm"]) <= TOL["ring_height_mm"] and g["axis_mm"] <= TOL["axis_mm"] and g["tilt_deg"] <= TOL["tilt_deg"]),
            "turn_from_seat_deg": d, "threaded": row.get("ring_threaded"), "up_mm": g["up_mm"], "axis_mm": g["axis_mm"], "tilt_deg": g["tilt_deg"]}


def cap_home(row, sp):
    g = geom(row, sp, "cap", "cap")
    return {"ok": bool(abs(g["up_mm"]) <= TOL["cap_height_mm"] and g["axis_mm"] <= TOL["axis_mm"] and g["tilt_deg"] <= TOL["cap_tilt_deg"]), "up_mm": g["up_mm"], "axis_mm": g["axis_mm"], "tilt_deg": g["tilt_deg"]}


def off_hub(row, sp, name):
    """Clear of the hub: 60 mm from its axis sideways, or above the axle's end."""
    p = np.array(row["parts"][name]["pos"], float); h = sp["hub"]
    return bool(math.hypot(p[0] - h["center_xy"][0], p[1] - h["center_xy"][1]) > 0.060 or p[2] > h["axle_top_z"])


def final_state(row, sp):
    return {"worn_small_in_bin": in_bin(row, sp, "old_small"), "worn_second_in_bin": in_bin(row, sp, "old_second"), "new_second_seated": seated(row, sp, "new_second", "second"),
            "spacer_on": seated(row, sp, "spacer", "spacer"), "new_small_seated": seated(row, sp, "new_small", "small"), "lock_ring_tight": ring_tight(row, sp), "cap_home": cap_home(row, sp)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a part that carry a force (> 5 mN)."""
    return [k for k, v in row.get("contacts", {}).items()
            if any(n in PARTS for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v.get("F", 1.0)) > 0.005]


def peak_load(trace, key, limit):
    """The largest load over any 0.1 s (3 rows) from the impulses under `key`: the median of the rows' mean forces, so that one step of the
    solver does not count. single_row_max_N: the largest row, for information."""
    t = [trace[0]["t"] - 1 / 30] + [r["t"] for r in trace]; f = np.array([float(r.get(key, 0.0)) / max(b - a, 1 / 60) for r, a, b in zip(trace, t, t[1:])])
    m = np.median(np.stack([f[:-2], f[1:-1], f[2:]]), axis=0); i = int(np.argmax(m))
    return {"ok": bool(m[i] <= limit and key in trace[-1]), "max_N": round(float(m[i]), 2), "at_t": trace[i + 1]["t"], "tool": trace[i + 1]["tool"], "single_row_max_N": round(float(f.max()), 2)}


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]
    preds = final_state(last, sp)
    preds["teeth_spared"] = peak_load(trace, "teeth_impulse_Ns", TOL["teeth_N"])
    preds["spacer_not_bent"] = peak_load(trace, "spacer_impulse_Ns", TOL["spacer_N"])
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:                                       # speeds by finite differences of the logged poses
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
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    conds = [lambda r: off_hub(r, sp, "cap"), lambda r: off_hub(r, sp, "lock_ring"), lambda r: in_bin(r, sp, "old_small")["ok"], lambda r: off_hub(r, sp, "spacer"),
             lambda r: in_bin(r, sp, "old_second")["ok"], lambda r: seated(r, sp, "new_second", "second")["ok"], lambda r: seated(r, sp, "spacer", "spacer")["ok"],
             lambda r: seated(r, sp, "new_small", "small")["ok"], lambda r: ring_tight(r, sp)["ok"], lambda r: cap_home(r, sp)["ok"]]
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
