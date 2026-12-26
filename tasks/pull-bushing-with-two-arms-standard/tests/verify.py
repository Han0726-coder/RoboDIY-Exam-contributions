#!/usr/bin/env python3
"""Verifier of pull-bushing-with-two-arms: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: bushing_up_mm (the
bushing's underside above its pressed-in place in the hub), bushing_freed (the press fit has let go), hub_lift_mm (the
hub's underside above the bench).

Success = the bushing has come all the way out of the hub (its underside above the hub's top face) AND it stands
upright in the parts tray, either way up (its axis within 15 deg of vertical, its centre inside the tray's walls, its
lower end within 3 mm of the floor) AND the hub never came up off the bench (its underside never more than 3 mm above the bench top) and
stands upright at the end (tilt < 5 deg) AND, for the last >= 1 s, all this holds, nothing of either arm or its tool
touches the bushing or the hub (a touch counts from 0.5 N, on the bushing from its own weight if that is less), and both are still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s) AND
neither touched the floor AND physics integrity (both dynamic with gravity at the end; every joint on them declared).

Stages (in order, each a state of the world): bushing out of the hub, bushing in the tray, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"out_mm": 1.0, "tilt_deg": 15.0, "tray_rest_mm": 3.0, "hub_lift_mm": 3.0, "hub_tilt_deg": 5.0, "still_lin_mps": 0.01,
       "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5, "touch_N": 0.5}
HUB_H = 0.056
STAGES = ["bushing out of the hub", "bushing in the tray", "done"]
PARTS = ("bushing", "hub")


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def hub_axis(q):
    """A part's own z axis (the hub's, the bushing's) in the world."""
    w, x, y, z = q
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def out_of_bore(row, spec):
    """The bushing's underside above the hub's top face (by TOL out_mm), along the hub's axis."""
    h = row["parts"]["hub"]; d = np.array(row["parts"]["bushing"]["pos"], float) - np.array(h["pos"], float)
    return float(d @ hub_axis(h["quat_wxyz"])) >= HUB_H + TOL["out_mm"] / 1000.0


def hub_lift_mm(row, spec):
    return (float(row["parts"]["hub"]["pos"][2]) - spec["worktop_z"]) * 1000.0


def in_tray(row, spec):
    b = row["parts"]["bushing"]; t = spec["tray"]; T = np.array(t["center_xy"])
    ax = hub_axis(b["quat_wxyz"]); e0 = np.array(b["pos"], float); e1 = e0 + spec["bushing"]["length"] * ax   # the tube's two ends
    p = (e0 + e1) / 2; tl = math.degrees(math.acos(min(1.0, abs(float(ax[2])))))                              # a plain tube: either way up
    c, s = math.cos(math.radians(t["yaw_deg"])), math.sin(math.radians(t["yaw_deg"]))
    dx, dy = p[0] - T[0], p[1] - T[1]
    lx, ly = c * dx + s * dy, -s * dx + c * dy                    # in the tray's frame
    ix, iy = t["size"][0] / 2 - 0.004, t["size"][1] / 2 - 0.004    # inside the walls
    inside = abs(lx) <= ix and abs(ly) <= iy
    dz = (min(e0[2], e1[2]) - t["floor_z"]) * 1000
    return {"ok": bool(inside and tl < TOL["tilt_deg"] and -1.0 <= dz <= TOL["tray_rest_mm"]),
            "offset_from_tray_centre_mm": [round(lx * 1000, 1), round(ly * 1000, 1)],
            "underside_above_tray_floor_mm": round(dz, 2), "tilt_deg": round(tl, 2)}


def robot_on(row, spec):
    """Contact pairs of either arm (or its tool) that touch the hub (from 0.5 N) or the bushing (from its own weight, if
    that is less); the left arm's bodies are named robot:L.<link> / tool:L.<tool>."""
    light = min(TOL["touch_N"], 9.81 * spec["bushing"]["mass"])
    keys = []
    for k, v in row.get("contacts", {}).items():
        ff = float(v.get("F", 1.0)) if isinstance(v, dict) else 1.0
        names = k.split("|")
        if ("bushing" in names or "hub" in names) and ("tool:" in k or "robot:" in k) and ff >= (light if "bushing" in names else TOL["touch_N"]):
            keys.append(k)
    return keys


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
    t_o = next((r["t"] for r in trace if out_of_bore(r, spec)), None)
    final["out_of_hub"] = {"ok": t_o is not None, "t": t_o}
    final["in_tray"] = in_tray(trace[-1], spec)
    lifts = [hub_lift_mm(r, spec) for r in trace]; i_max = int(np.argmax(lifts))
    ht = tilt_deg(trace[-1]["parts"]["hub"]["quat_wxyz"])
    final["hub_on_bench"] = {"ok": bool(lifts[i_max] <= TOL["hub_lift_mm"] and ht < TOL["hub_tilt_deg"] and abs(lifts[-1]) <= TOL["hub_lift_mm"]),
                             "max_lift_mm": round(lifts[i_max], 2), "t_max_lift": trace[i_max]["t"], "final_tilt_deg": round(ht, 2)}
    tch = robot_on(trace[-1], spec)
    final["released"] = {"ok": bool(not tch), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_on(r, spec) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not in_tray(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "in_tray": in_tray(r, spec)["ok"], "contacts": robot_on(r, spec)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if ("bushing" in k.split("|") or "hub" in k.split("|")) and "floor" in k.split("|") and isinstance(v, dict) and v.get("F", 0.0) > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: out_of_bore(r, spec), lambda r: in_tray(r, spec)["ok"]]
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
