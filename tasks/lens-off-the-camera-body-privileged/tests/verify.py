#!/usr/bin/env python3
"""Verifier of lens-off-the-camera-body: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: lens_turn_deg (how
far the lens has turned on its bayonet), lens_lift_mm (its flange's underside above the body's top), pad_r_mm (its
middle from the lens pad's middle), pad_up_mm (its underside above the pad's floor), lens_tilt_deg, button_mm (how far
the release button is down).

Success = at the end the lens stands on the lens pad, mount down (its middle within 8 mm of the pad's middle, its
underside within 3 mm of the pad's floor, tilted less than 10 deg) AND the release button was never pressed harder
than 25 N (the push N of both robots and their tools on it, averaged over each 1/30 s row of the contact log and added
over their contact pairs with it, as the median over any 0.1 s window; a record of before platform 0.5.0 has no N: there
F, which is never less, stands in for it) AND, for the last >= 1 s, all this holds, nothing of either arm or its tool
touches the lens (a touch counts from 0.5 N), and the lens is still (|v| < 1 cm/s, |w| < 0.1 rad/s) AND the lens never
touched the bench or the floor (from 0.5 N) AND physics integrity (the lens and the button dynamic with gravity at the
end; every joint on them declared).

Stages (in order, each a state of the world): button pressed (2 mm), lens turned (58 deg), lens off the body (20 mm),
lens on the pad, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"pad_r_mm": 8.0, "pad_up_mm": 3.0, "tilt_deg": 10.0, "button_max_N": 25.0, "force_window_s": 0.1,
       "pressed_mm": 2.0, "turned_deg": 58.0, "off_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5, "floor_contact_N": 0.5}
STAGES = ["button pressed", "lens turned", "lens off the body", "lens on the pad", "done"]


def robot_on(row, name):
    """The contact pairs of either robot or its tool with this part: [(pair, F, N)]."""
    return [(k, float(v["F"]), float(v.get("N", v["F"]))) for k, v in row.get("contacts", {}).items()
            if name in k.split("|") and any(b.startswith(("tool:", "robot:")) for b in k.split("|"))]


def on_pad(row):
    return bool(float(row.get("pad_r_mm", 1e3)) <= TOL["pad_r_mm"] and abs(float(row.get("pad_up_mm", 1e3))) <= TOL["pad_up_mm"]
                and float(row.get("lens_tilt_deg", 90.0)) < TOL["tilt_deg"])


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["lens"]["quat_wxyz"]), np.array(r1["parts"]["lens"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["lens"]["pos"]) - np.array(r0["parts"]["lens"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["lens_on_pad"] = {"ok": on_pad(last), "pad_r_mm": last.get("pad_r_mm"), "pad_up_mm": last.get("pad_up_mm"),
                            "tilt_deg": last.get("lens_tilt_deg")}
    fs = [sum(N for _, _, N in robot_on(r, "button")) for r in trace]; n = max(1, int(round(TOL["force_window_s"] * 30)))
    peak = max((float(np.median(fs[i:i + n])) for i in range(0, max(1, len(fs) - n + 1))), default=0.0)
    final["button_not_forced"] = {"ok": bool(peak <= TOL["button_max_N"]), "peak_median_push_N": round(peak, 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        k_ = [k for k, F, _ in robot_on(r, "lens") if F >= TOL["touch_N"]]
        if k_ or not on_pad(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": k_, "pad_r_mm": r.get("pad_r_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "lens" in k.split("|") and {"floor", "bench"} & set(k.split("|")) and v["F"] >= TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: float(r.get("button_mm", 0.0)) >= TOL["pressed_mm"], lambda r: float(r.get("lens_turn_deg", 0.0)) >= TOL["turned_deg"],
             lambda r: float(r.get("lens_lift_mm", 0.0)) >= TOL["off_mm"], on_pad]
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
