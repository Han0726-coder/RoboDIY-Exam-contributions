#!/usr/bin/env python3
"""Verifier of open-the-paint-can: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = at the end the lid is off the can (not touching it; its centre at least lid radius + can radius + 10 mm from
the can's axis, horizontally) AND the whole lid lies on the newspaper (its centre within the paper's half-size minus the
lid's radius, in the paper's own frame; touching only the paper; the bottom of its plug within 8 mm of the paper's top)
AND it is upright (top side up, tilted less than 10 deg) AND the newspaper moved less than 50 mm AND, for the last >= 1 s,
the lid is still (pose finite differences: |v| < 1 cm/s) and nothing of the robot or its tool touches it AND the lid never
touched the floor (a touch counts from 0.3 N; the lid weighs 0.34 N) AND physics integrity (parts dynamic with gravity; no undeclared joint: the press fit's snap spots are
declared).

Stages (in order, each a state of the world): lid loosened (its rim raised >= 1.5 mm above the can's top somewhere, or
tilted > 2.5 deg), lid off the can, lid on the newspaper, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"off_can_margin_mm": 10.0, "plug_to_paper_mm": 8.0, "upright_deg": 10.0, "paper_move_mm": 50.0,
       "still_lin_mps": 0.01, "hold_s": 1.0, "touch_N": 0.3, "loosened_mm": 1.5, "loosened_deg": 2.5}
STAGES = ["lid loosened", "lid off the can", "lid on the newspaper", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def touching(row, part, least=TOL["touch_N"]):
    """What the part touches: the contact pairs that carry at least this force (N; the lid weighs 0.34 N). A pair reported
    with no force is a body within the contact offset (the bench under the 2 mm newspaper), not a touch."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if part in (a, b) and f >= least:
            out.add(b if a == part else a)
    return out


def geom(spec):
    P = spec["p"]; R = P["can"]["R"]
    return {"R": R, "R_lid": R + P["lid"]["overhang"], "plug_h": P["lid"]["plug_h"], "paper": P["paper"],
            "axis": spec["can_xyz"][:2], "top": spec["can_xyz"][2] + P["can"]["H"]}


def off_can(row, g):
    L = row["parts"]["lid"]["pos"]
    d = math.hypot(L[0] - g["axis"][0], L[1] - g["axis"][1])
    return ("can" not in touching(row, "lid")) and d >= g["R_lid"] + g["R"] + TOL["off_can_margin_mm"] / 1000, d


def on_paper(row, g):
    L, N = row["parts"]["lid"], row["parts"]["paper"]; PP = g["paper"]
    Rn = rot(N["quat_wxyz"]); d = np.asarray(L["pos"], float) - np.asarray(N["pos"], float)
    lx, ly = float(Rn[:, 0] @ d), float(Rn[:, 1] @ d)
    inside = abs(lx) <= PP["hx"] - g["R_lid"] and abs(ly) <= PP["hy"] - g["R_lid"]
    c = touching(row, "lid"); rests = "paper" in touching(row, "lid", 0.005)      # it may share its weight
    z_bot = L["pos"][2] - g["plug_h"]; ptop = N["pos"][2] + PP["t"]
    ok = inside and rests and c <= {"paper"} and abs(z_bot - ptop) < TOL["plug_to_paper_mm"] / 1000
    return ok, {"paper_frame_xy_mm": [round(1000 * lx, 1), round(1000 * ly, 1)], "inside": bool(inside),
                "plug_bottom_above_paper_mm": round(1000 * (z_bot - ptop), 1), "touching": sorted(c)}


def loosened(row, g):
    L = row["parts"]["lid"]
    zr = L["pos"][2] + g["R_lid"] * math.sin(math.radians(tilt(L["quat_wxyz"])))     # the highest point of its rim's underside
    return zr - g["top"] >= TOL["loosened_mm"] / 1000 or tilt(L["quat_wxyz"]) > TOL["loosened_deg"]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    g = geom(spec)
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["lid"]["pos"]) - np.array(r0["parts"]["lid"]["pos"]))) / dt
    first, last = trace[0], trace[-1]; L = last["parts"]["lid"]
    ok1, d = off_can(last, g)
    preds = {"lid_off_can": {"ok": bool(ok1), "dist_from_can_axis_mm": round(1000 * d, 1), "lid_touches_can": "can" in touching(last, "lid")}}
    ok2, info = on_paper(last, g)
    preds["lid_on_paper"] = dict(ok=bool(ok2), **info)
    preds["lid_upright"] = {"ok": bool(tilt(L["quat_wxyz"]) < TOL["upright_deg"]), "tilt_deg": round(tilt(L["quat_wxyz"]), 2)}
    p0, p1 = first["parts"]["paper"]["pos"], last["parts"]["paper"]["pos"]
    dn = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    preds["paper_in_place"] = {"ok": bool(dn < TOL["paper_move_mm"] / 1000), "displacement_mm": round(1000 * dn, 1)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        cr = touching(r, "lid")
        rob = sorted(n for n in cr if n.startswith(("robot:", "tool:")))
        if rob or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "robot_or_tool": rob, "v_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    fl = sorted({n for r in trace for n in touching(r, "lid") if n == "floor" or n.startswith("house:floor")})
    preds["never_dropped"] = {"ok": not fl, "floor_contacts": fl}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    conds = [lambda r: loosened(r, g), lambda r: off_can(r, g)[0], lambda r: on_paper(r, g)[0]]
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
