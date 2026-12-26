#!/usr/bin/env python3
"""Verifier of fetch-remote-despite-the-cat: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = at the end the remote touches only the tray (released: nothing of the robot or its tool, not the table, not
the floor; a touch counts from 0.5 N) AND its whole footprint (180 x 48 mm with corners rounded by 10 mm, as the case
is, at its final pose) lies inside the tray's inner rectangle (236 x 92 mm, in the tray's frame; 1 mm is allowed) AND
it rests on the tray's floor (its underside within -2..+5 mm of the floor's top, tilted less than 8 deg) AND, for the
last >= 1 s, it is still (pose finite differences: |v| < 1 cm/s) and touches only the tray AND the tray moved less
than 25 mm and turned less than 10 deg since the robot started (the row after the settling), and at the end it touches
only the coffee table (and the remote) AND the sofa never moved more than 30 mm (likewise) AND at some moment the
remote's whole footprint was in front of the sofa's front edge AND physics integrity (parts dynamic with gravity, the
declared paw dynamic with gravity disabled; no undeclared joint). The paw's phases (wait_clear, delay, push, back,
done) are in the trace rows; when it struck and whether it batted the remote back ("pushed") or was stopped by the
robot ("blocked") is reported, not judged.

Stages (in order, each a state of the world): remote in sight (its centre at least 20 mm in front of the sofa's front
edge), cleared (its whole footprint in front of the edge), lifted (its underside 50 mm above the floor), in the tray (the
footprint inside the tray, touching only the tray), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"rest_low_mm": -2.0, "rest_high_mm": 5.0, "tilt_deg": 8.0, "still_lin_mps": 0.01, "hold_s": 1.0,
       "tray_move_mm": 25.0, "tray_turn_deg": 10.0, "sofa_move_mm": 30.0, "in_sight_mm": 20.0, "lifted_mm": 50.0,
       "touch_N": 0.5, "inside_mm": 1.0}
CORNER_R = 0.010          # the remote's rounded corners (scene.add_remote)
STAGES = ["remote in sight", "cleared", "lifted", "in the tray", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, rot(q)[2, 2]))))


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def touching(row, part):
    """What the part touches: the contact pairs that carry at least 0.5 N (the remote weighs 1.2 N, the tray 3.4 N). A pair
    within PhysX's contact offset with no force is near, not touching (on the tray's 2 mm floor the remote is that near
    the table under it)."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        if part in (a, b) and f >= TOL["touch_N"]:
            out.add(b if a == part else a)
    return out


def corners(st, L, W):
    yaw = yaw_of(st["quat_wxyz"]); c, s = math.cos(yaw), math.sin(yaw); p = st["pos"]
    return [(p[0] + c * u - s * v, p[1] + s * u + c * v) for u in (-L / 2, L / 2) for v in (-W / 2, W / 2)]


def inside_tray(row, spec):
    R, T = spec["remote"], spec["tray"]; tr = row["parts"]["tray"]
    ty = yaw_of(tr["quat_wxyz"]); c, s = math.cos(ty), math.sin(ty)
    IX, IY = (T["LX"] - 2 * T["WALL"]) / 2, (T["LY"] - 2 * T["WALL"]) / 2
    worst = -1.0                                     # how far the outline reaches out: the corner circles' centres + their radius
    for x, y in corners(row["parts"]["remote"], R["L"] - 2 * CORNER_R, R["W"] - 2 * CORNER_R):
        dx, dy = x - tr["pos"][0], y - tr["pos"][1]
        u, v = c * dx + s * dy, -s * dx + c * dy
        worst = max(worst, abs(u) + CORNER_R - IX, abs(v) + CORNER_R - IY)
    return worst <= TOL["inside_mm"] / 1000, worst


def in_tray(row, spec):
    return inside_tray(row, spec)[0] and touching(row, "remote") == {"tray"}


def cleared(row, spec):
    R = spec["remote"]
    return max(y for _, y in corners(row["parts"]["remote"], R["L"], R["W"])) < spec["sofa_front_y"]


def sofa_xy(row):
    """The sofa's place (records made before it left the parts list have it there)."""
    return np.array((row["sofa"] if "sofa" in row else row["parts"]["sofa"]["pos"])[:2])


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    T = spec["tray"]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["remote"]["pos"]) - np.array(r0["parts"]["remote"]["pos"]))) / dt
    first = next((r for r in trace if r.get("phase") != "settle"), trace[0]); last = trace[-1]
    rm, tr = last["parts"]["remote"], last["parts"]["tray"]
    c = touching(last, "remote")
    preds = {"in_tray": {"ok": c == {"tray"}, "touching": sorted(c)}}
    ok, worst = inside_tray(last, spec)
    rel = math.degrees((yaw_of(rm["quat_wxyz"]) - yaw_of(tr["quat_wxyz"]) + math.pi / 2) % math.pi - math.pi / 2)
    preds["inside"] = {"ok": bool(ok), "worst_corner_outside_mm": round(1000 * worst, 1), "yaw_vs_tray_deg": round(rel, 1)}
    dz = (rm["pos"][2] - (tr["pos"][2] + T["FLOOR"])) * 1000
    preds["resting"] = {"ok": bool(TOL["rest_low_mm"] <= dz <= TOL["rest_high_mm"] and tilt(rm["quat_wxyz"]) < TOL["tilt_deg"]),
                        "underside_above_tray_floor_mm": round(dz, 1), "tilt_deg": round(tilt(rm["quat_wxyz"]), 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        cr = touching(r, "remote")
        if cr != {"tray"} or r.get("_v", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "touching": sorted(cr), "v_mps": round(r.get("_v", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    t0 = first["parts"]["tray"]
    dtr = math.hypot(tr["pos"][0] - t0["pos"][0], tr["pos"][1] - t0["pos"][1]) * 1000
    dyaw = abs(math.degrees((yaw_of(tr["quat_wxyz"]) - yaw_of(t0["quat_wxyz"]) + math.pi) % (2 * math.pi) - math.pi))
    tc = touching(last, "tray")
    table = any(n.startswith("house:coffee_table") for n in tc)
    preds["tray_stays"] = {"ok": bool(dtr < TOL["tray_move_mm"] and dyaw < TOL["tray_turn_deg"] and table
                                      and all(n.startswith("house:coffee_table") or n == "remote" for n in tc)),
                           "moved_mm": round(dtr, 1), "turned_deg": round(dyaw, 1), "touching": sorted(tc)}
    s0 = sofa_xy(first)
    ds = max(float(np.linalg.norm(sofa_xy(r) - s0)) for r in trace if r["t"] >= first["t"]) * 1000
    preds["sofa_stays"] = {"ok": bool(ds < TOL["sofa_move_mm"]), "max_shift_mm": round(ds, 1)}
    tcl = next((r["t"] for r in trace if cleared(r, spec)), None)
    preds["cleared"] = {"ok": tcl is not None, "first_cleared_t": tcl, "sofa_front_y": spec["sofa_front_y"]}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and v.get("rigid_body_enabled", True)
                                                            and (v["gravity_disabled"] if k == "paw" else not v["gravity_disabled"]) for k, v in parts.items())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    ev = json.loads((ep / "events.json").read_text()) if (ep / "events.json").exists() else []
    paw = {"outcome": next((e["kind"][4:] for e in ev if e.get("kind") in ("paw_pushed", "paw_blocked")), None),
           "start_t": next((r["t"] for r in trace if r.get("paw") in ("push", "back", "done")), None),
           "end_t": next((r["t"] for r in trace if r.get("paw") == "done"), None), "last_phase": last.get("paw")}
    fz = spec["floor_z"]
    conds = [lambda r: r["parts"]["remote"]["pos"][1] <= spec["sofa_front_y"] - TOL["in_sight_mm"] / 1000,
             lambda r: cleared(r, spec),
             lambda r: r["parts"]["remote"]["pos"][2] - fz >= TOL["lifted_mm"] / 1000,
             lambda r: in_tray(r, spec)]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf, "paw": paw}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
