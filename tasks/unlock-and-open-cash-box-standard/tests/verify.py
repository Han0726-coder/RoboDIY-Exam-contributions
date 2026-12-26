#!/usr/bin/env python3
"""Verifier of unlock-and-open-cash-box: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: key_deg (the key's
angle), unlocked (the lock has opened), lid_deg (the lid's angle on its hinge, 0 = closed).

Success = the lock has been opened (the key turned 85 deg the unlocking way) AND the lid is open all the way back (at
least 95 deg on its hinge) AND the box is still where it stood (moved <= 25 mm, tilted < 5 deg) AND, for the last >= 1 s,
all of this holds, nothing of the robot or its tool touches the box, the lid or the key (>= 0.5 N), no vacuum hold, and the box and
the lid are still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND neither ever touched the floor AND physics
integrity (the parts dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): lock open, lid lifted (30 deg), lid open (95 deg), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"lid_open_deg": 95.0, "lid_lifted_deg": 30.0, "box_move_mm": 25.0, "box_tilt_deg": 5.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5, "floor_contact_N": 0.5}
STAGES = ["lock open", "lid lifted", "lid open", "done"]
PARTS = ("box", "lid")


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def box_in_place(row, spec):
    b = row["parts"]["box"]; p = b["pos"]; c = spec["box"]["center_xy"]
    d = math.hypot(p[0] - c[0], p[1] - c[1]) * 1000; tl = tilt_deg(b["quat_wxyz"])
    return {"ok": bool(d <= TOL["box_move_mm"] and tl < TOL["box_tilt_deg"]), "moved_mm": round(d, 2), "tilt_deg": round(tl, 2)}


def lid_open(row):
    a = float(row.get("lid_deg", 0.0))
    return {"ok": bool(a >= TOL["lid_open_deg"]), "lid_deg": round(a, 2)}


def robot_contacts(row):
    """Contact pairs of the robot (or its tool) with the box, the lid or the key that touch (>= 0.5 N)."""
    out = []
    for k, v in row.get("contacts", {}).items():
        f = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if any(n in ("box", "lid", "key") or n.endswith("/Key") for n in names) and ("tool:" in k or "robot:" in k) and f >= TOL["touch_N"]:
            out.append(k)
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = {}
    t_un = next((r["t"] for r in trace if r.get("unlocked")), None)
    final["unlocked"] = {"ok": t_un is not None, "t": t_un, "max_key_deg": round(max(abs(float(r.get("key_deg", 0.0))) for r in trace), 2)}
    final["lid_open"] = lid_open(trace[-1])
    final["box_in_place"] = box_in_place(trace[-1], spec)
    tch = robot_contacts(trace[-1])
    final["released"] = {"ok": bool(not tch and not trace[-1].get("vacuum") and not trace[-1].get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        ok = lid_open(r)["ok"] and box_in_place(r, spec)["ok"]
        if robot_contacts(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not ok:
            hold_ok = False; bad = {"t": r["t"], "lid_deg": r.get("lid_deg"), "contacts": robot_contacts(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if any(p in k.split("|") for p in PARTS) and "floor" in k.split("|") and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints, "declared_joint_changes": audit.get("declared_joint_changes")}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: bool(r.get("unlocked")),
             lambda r: float(r.get("lid_deg", 0.0)) >= TOL["lid_lifted_deg"],
             lambda r: float(r.get("lid_deg", 0.0)) >= TOL["lid_open_deg"]]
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
