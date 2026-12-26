#!/usr/bin/env python3
"""Verifier of olives-from-the-stoneware-jar: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The bowl's rim and bottom come from its bounds measured when
the scene was built (in the first rows of the trace), moved with the bowl.

Success = at the end at least 3 olives are in the bowl (each one's centre within the bowl's rim radius minus 10 mm of its
axis and below the rim's top, touching only the bowl and/or other olives) AND nothing is spilled (every olive is in the
bowl or inside the jar: its centre within the jar's body radius + 5 mm of the jar's axis and below its top; no olive ever
touched the floor) AND the jar stands upright (tilt < 10 deg), moved less than 30 mm and was
never tilted by 45 deg or more in the episode (the olives are not poured out) AND the bowl stands upright
(tilt < 15 deg) and moved less than 50 mm AND the lid is back on the jar (its centre within 3 mm of the jar's axis, its
flange's underside within -1.5..+2.5 mm of the lip's top, tilted less than 6 deg, touching only the jar) AND at some
moment the lid was more than 30 mm away from the jar's mouth (wherever the jar then is and leans) AND, for the last >= 1 s, nothing of the robot or its tool
touches any olive, the jar, the bowl or the lid, and all of them are still (|v| < 1 cm/s) AND physics integrity (parts
dynamic with gravity; no undeclared joint). A touch counts from 0.5 N, on the lid from 0.49 N and on an olive from 0.04 N (their
weights): the trace also lists pairs that are only near each other, with 0 N.

Stages (in order, each a state of the world): lid off (more than 30 mm from the mouth), an olive out of the jar (one
olive's centre above the jar's top or outside its body, in the jar's own frame), three olives in the bowl, lid back, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bowl_inset_mm": 10.0, "need": 3, "jar_extra_mm": 5.0, "jar_tilt_deg": 10.0, "jar_move_mm": 30.0, "jar_tilt_ever_deg": 45.0, "bowl_tilt_deg": 15.0,
       "bowl_move_mm": 50.0, "lid_axis_mm": 3.0, "lid_low_mm": -1.5, "lid_high_mm": 2.5, "lid_tilt_deg": 6.0, "lid_away_mm": 30.0,
       "still_lin_mps": 0.01, "hold_s": 1.0, "touch_N": 0.5, "touch_lid_N": 0.49, "touch_olive_N": 0.04}
STAGES = ["lid off", "an olive out of the jar", "three olives in the bowl", "lid back", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def least_N(name):
    return TOL["touch_olive_N"] if name.startswith("olive_") else TOL["touch_lid_N"] if name == "lid" else TOL["touch_N"]


def touching(row, part, any_force=False):
    """The bodies that touch the part (with any_force: also more lightly than what counts as a touch, but not with 0 N)."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        f = v.get("N", v["F"]) if isinstance(v, dict) else v           # records from before platform 0.5.0 have no N
        if part in (a, b) and (f > 0 if any_force else f >= min(least_N(a), least_N(b))):
            out.add(b if a == part else a)
    return out


def in_jar_frame(row, n):
    """The part's distance from the jar's axis and its height above the jar's base (m), in the jar's own frame."""
    J = row["parts"]["jar"]
    x, y, z = rot(J["quat_wxyz"]).T @ (np.asarray(row["parts"][n]["pos"], float) - np.asarray(J["pos"], float))
    return math.hypot(x, y), float(z)


class Bowl:
    def __init__(self, trace):
        g = next((r["geom"]["bowl"] for r in trace[:5] if isinstance(r.get("geom"), dict) and isinstance(r["geom"].get("bowl"), dict)
                  and "lo" in r["geom"]["bowl"]), None) or {"lo": [-0.075, -0.075, -0.040], "hi": [0.075, 0.075, 0.020]}
        self.lo, self.hi = np.array(g["lo"]), np.array(g["hi"])
        self.r = float(min(self.hi[0] - self.lo[0], self.hi[1] - self.lo[1])) / 2

    def holds(self, row, n):
        b = np.asarray(row["parts"]["bowl"]["pos"], float); p = row["parts"][n]["pos"]
        cx, cy = b[0] + (self.lo[0] + self.hi[0]) / 2, b[1] + (self.lo[1] + self.hi[1]) / 2
        cs, own = touching(row, n), lambda c: c == "bowl" or c.startswith("olive_")
        return (math.hypot(p[0] - cx, p[1] - cy) < self.r - TOL["bowl_inset_mm"] / 1000 and p[2] < b[2] + self.hi[2]
                and any(own(c) for c in touching(row, n, any_force=True)) and all(own(c) for c in cs))


def in_jar(row, n, spec):
    jp = row["parts"]["jar"]["pos"]; p = row["parts"][n]["pos"]; J = spec["jar"]
    return math.hypot(p[0] - jp[0], p[1] - jp[1]) < J["body_ri"] + TOL["jar_extra_mm"] / 1000 and jp[2] - 0.002 < p[2] < jp[2] + J["height"]


def lid_back(row, spec):
    jp, lp = row["parts"]["jar"]["pos"], row["parts"]["lid"]["pos"]
    dxy = math.hypot(lp[0] - jp[0], lp[1] - jp[1]); dz = lp[2] - (jp[2] + spec["jar"]["height"])
    lc = touching(row, "lid")
    ok = (dxy <= TOL["lid_axis_mm"] / 1000 and TOL["lid_low_mm"] / 1000 <= dz <= TOL["lid_high_mm"] / 1000
          and tilt(row["parts"]["lid"]["quat_wxyz"]) < TOL["lid_tilt_deg"] and lc <= {"jar"}
          and "jar" in touching(row, "lid", any_force=True))
    return ok, {"off_axis_mm": round(1000 * dxy, 2), "above_lip_mm": round(1000 * dz, 2),
                "tilt_deg": round(tilt(row["parts"]["lid"]["quat_wxyz"]), 2), "touching": sorted(lc)}


def lid_away(row, spec):
    r, z = in_jar_frame(row, "lid")
    return math.hypot(r, z - spec["jar"]["height"]) > TOL["lid_away_mm"] / 1000


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    olives = sorted(n for n in trace[0]["parts"] if n.startswith("olive_"))
    objs = ["jar", "bowl", "lid"] + olives
    B = Bowl(trace); first, last = trace[0], trace[-1]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_vmax"] = max(float(np.linalg.norm(np.array(r1["parts"][n]["pos"]) - np.array(r0["parts"][n]["pos"]))) / dt for n in objs)
    nb = [n for n in olives if B.holds(last, n)]
    preds = {"three_in_bowl": {"ok": len(nb) >= TOL["need"], "olives_in_bowl": len(nb), "which": nb}}
    out = [n for n in olives if not (n in nb or in_jar(last, n, spec))]
    fl = {}
    for r in trace:
        for n in olives:
            if any(c == "floor" or c.startswith("house:floor") for c in touching(r, n)):
                fl.setdefault(n, r["t"])
    preds["no_spill"] = {"ok": not out and not fl, "olives_outside_jar_and_bowl": out, "olives_on_floor_first_t": fl}
    jp0, jp1 = first["parts"]["jar"]["pos"], last["parts"]["jar"]["pos"]
    jd = math.hypot(jp1[0] - jp0[0], jp1[1] - jp0[1]) * 1000; jt = tilt(last["parts"]["jar"]["quat_wxyz"])
    preds["jar_upright"] = {"ok": bool(jt < TOL["jar_tilt_deg"] and jd < TOL["jar_move_mm"]), "tilt_deg": round(jt, 2), "moved_mm": round(jd, 1)}
    jx = max(tilt(r["parts"]["jar"]["quat_wxyz"]) for r in trace)
    preds["jar_never_tipped"] = {"ok": bool(jx < TOL["jar_tilt_ever_deg"]), "max_tilt_deg": round(jx, 1)}
    bp0, bp1 = first["parts"]["bowl"]["pos"], last["parts"]["bowl"]["pos"]
    bd = math.hypot(bp1[0] - bp0[0], bp1[1] - bp0[1]) * 1000; bt = tilt(last["parts"]["bowl"]["quat_wxyz"])
    preds["bowl_ok"] = {"ok": bool(bt < TOL["bowl_tilt_deg"] and bd < TOL["bowl_move_mm"]), "tilt_deg": round(bt, 2), "moved_mm": round(bd, 1)}
    ok, info = lid_back(last, spec)
    preds["lid_back"] = dict(ok=bool(ok), **info)
    ta = next((r["t"] for r in trace if lid_away(r, spec)), None)
    preds["lid_removed"] = {"ok": ta is not None, "first_t": ta}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        rob = sorted({f"{n}|{c}" for n in objs for c in touching(r, n) if c.startswith(("robot:", "tool:"))})
        if rob or r.get("_vmax", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "robot_or_tool": rob, "v_max_mps": round(r.get("_vmax", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())

    def one_out(r):
        return any(d > spec["jar"]["body_ri"] + 0.006 or z > spec["jar"]["height"] for d, z in (in_jar_frame(r, n) for n in olives))

    conds = [lambda r: lid_away(r, spec), one_out, lambda r: sum(B.holds(r, n) for n in olives) >= TOL["need"], lambda r: lid_back(r, spec)[0]]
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
