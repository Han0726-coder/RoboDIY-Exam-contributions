#!/usr/bin/env python3
"""Verifier of smoke-detector-battery-swap: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The detector frame is the detector's pose from the scene spec
(it is fixed); the cover's and the latch's travel are their displacements along the detector's x since the start.

Success = at the end the new battery is seated in the bay (its underside within 1 mm of the bay floor, tilted less than
5 deg, its centre within 1.5 mm of the bay's axis, its end on the latch side at least 0.5 mm under the latch (past the
latch's face, 17.5 mm from the bay's centre), its other end inside the bay, its terminal end (its +x) within 20 deg of
the detector's +x) AND the latch has sprung back over it (within 0.5 mm of its rest position) AND the cover is closed
(within 2 mm) AND the old battery lies in the bin (its centre inside the bin's inner outline, touching only the bin)
AND, for the last >= 1 s, both batteries are still (|v| < 1 cm/s), nothing of the robot or its tool touches either, and
the new one touches only the detector (its body, cover or latch) AND neither battery ever touched the floor (a touch
counts from 0.4 N: a battery weighs 0.44 N) AND physics integrity (parts dynamic with gravity; no undeclared joint: the cover's rail and the latch's spring are declared).

Stages (in order, each a state of the world): cover opened (>= 50 mm), old battery out (its underside 10 mm above the bay
floor), old battery in the bin, new battery seated and latched, done (cover closed and the rest of success).
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"floor_mm": 1.0, "tilt_deg": 5.0, "axis_mm": 1.5, "under_latch_mm": 0.5, "bay_end_mm": 0.5, "terminal_deg": 20.0,
       "latched_mm": 0.5, "cover_closed_mm": 2.0, "bin_inset_mm": 3.0, "still_lin_mps": 0.01, "hold_s": 1.0,
       "cover_open_mm": 50.0, "out_mm": 10.0, "touch_N": 0.4}
STAGES = ["cover opened", "old battery out", "old battery in the bin", "new battery seated and latched", "done"]
DET = ("detector", "cover", "latch")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def touching(row, part, least=TOL["touch_N"]):
    """What pushes on the part with at least `least` newtons (0: also what is only near it)."""
    out = set()
    for k, c in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and c.get("N", c["F"]) >= least:
            out.add(b if a == part else a)
    return out


class Frame:
    def __init__(self, spec):
        d = spec["detector"]; self.d = d
        self.o = np.array([d["xy"][0], d["xy"][1], d["z"]]); a = math.radians(d["yaw_deg"])
        self.ex = np.array([math.cos(a), math.sin(a), 0.0]); self.ey = np.array([-math.sin(a), math.cos(a), 0.0])

    def local(self, p):
        v = np.asarray(p, float) - self.o
        return float(v @ self.ex), float(v @ self.ey), float(v[2])


def travel(row, first, part, F):
    return float((np.asarray(row["parts"][part]["pos"], float) - np.asarray(first["parts"][part]["pos"], float)) @ F.ex)


def seated(row, spec, F):
    B = spec["battery"]; d = spec["detector"]; st = row["parts"]["battery_new"]
    x, y, z = F.local(st["pos"]); R = rot(st["quat_wxyz"])
    tl = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
    bx = R[:, 0]; ang = math.degrees(math.acos(max(-1.0, min(1.0, float(bx[:2] @ F.ex[:2]) / max(1e-9, math.hypot(bx[0], bx[1]))))))
    lo, hi = x - B["L"] / 2, x + B["L"] / 2
    lf = d["latch_face_x"] + TOL["under_latch_mm"] / 1000; e = d["bay_half_x"] + TOL["bay_end_mm"] / 1000
    under = hi >= lf if d["latch_side"] > 0 else lo <= -lf
    ok = (abs(z - d["bay_floor_z"]) <= TOL["floor_mm"] / 1000 and tl < TOL["tilt_deg"] and abs(y) <= TOL["axis_mm"] / 1000
          and under and lo >= -e and hi <= e and ang <= TOL["terminal_deg"])
    return ok, {"x_ends_mm": [round(1000 * lo, 2), round(1000 * hi, 2)], "axis_offset_mm": round(1000 * y, 2),
                "underside_above_bay_floor_mm": round(1000 * (z - d["bay_floor_z"]), 2), "tilt_deg": round(tl, 2),
                "terminal_axis_err_deg": round(ang, 1), "under_latch": bool(under)}


def in_bin(row, spec):
    G = spec["bin"]; b = row["parts"]["bin"]; o = row["parts"]["battery_old"]
    R = rot(b["quat_wxyz"]); v = np.asarray(o["pos"], float) - np.asarray(b["pos"], float)
    u, w = float(v @ R[:, 0]), float(v @ R[:, 1]); lim = G["half"] - TOL["bin_inset_mm"] / 1000
    c = touching(row, "battery_old")
    return abs(u) <= lim and abs(w) <= lim and c <= {"bin"} and "bin" in touching(row, "battery_old", 0.0), c


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    F = Frame(spec); first, last = trace[0], trace[-1]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        for k in ("battery_new", "battery_old"):
            r1["_v_" + k] = float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt
    ok, info = seated(last, spec, F)
    preds = {"seated": dict(ok=bool(ok), latch_side=spec["detector"]["latch_side"], **info)}
    lt = travel(last, first, "latch", F)
    preds["latched"] = {"ok": abs(lt) <= TOL["latched_mm"] / 1000, "latch_travel_mm": round(1000 * lt, 2)}
    ct = travel(last, first, "cover", F)
    preds["cover_closed"] = {"ok": ct <= TOL["cover_closed_mm"] / 1000, "cover_travel_mm": round(1000 * ct, 2)}
    ok4, c4 = in_bin(last, spec)
    preds["old_in_bin"] = {"ok": bool(ok4), "touching": sorted(c4), "old_xy": np.round(last["parts"]["battery_old"]["pos"][:2], 4).tolist()}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        cn, co = touching(r, "battery_new"), touching(r, "battery_old")
        rob = sorted(n for n in cn | co if n.startswith(("robot:", "tool:")))
        if rob or not touching(r, "battery_new", 0.0) or not all(n in DET for n in cn) or r.get("_v_battery_new", 0.0) >= TOL["still_lin_mps"] or r.get("_v_battery_old", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "new_touching": sorted(cn), "robot_or_tool": rob,
                                    "v_new_mps": round(r.get("_v_battery_new", 0.0), 4), "v_old_mps": round(r.get("_v_battery_old", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    fl = sorted({n for r in trace for k in ("battery_new", "battery_old") for n in touching(r, k) if n == "floor" or n.startswith("house:floor")})
    preds["never_dropped"] = {"ok": not fl, "floor_contacts": fl}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    zf = spec["detector"]["bay_floor_z"]
    conds = [lambda r: travel(r, first, "cover", F) >= TOL["cover_open_mm"] / 1000,
             lambda r: F.local(r["parts"]["battery_old"]["pos"])[2] - zf >= TOL["out_mm"] / 1000,
             lambda r: in_bin(r, spec)[0],
             lambda r: seated(r, spec, F)[0] and abs(travel(r, first, "latch", F)) <= TOL["latched_mm"] / 1000]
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
