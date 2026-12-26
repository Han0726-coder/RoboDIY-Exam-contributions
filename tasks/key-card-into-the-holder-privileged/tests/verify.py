#!/usr/bin/env python3
"""Verifier of key-card-into-the-holder: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the card stands in the holder's slot (its lower end at least 20 mm below the slot's mouth, within 1.5 mm of
the slot's mid-plane, its centre within 6 mm of the slot's middle along the slot; its plane within 8 deg of the slot's
plane) AND, for the last >= 1 s, it touches only the holder, nothing of the robot or its tool touches it, the vacuum
is off and it is still (pose finite differences: |v| < 1 cm/s) AND over the whole episode the card never touched the floor
and the holder never moved more than 20 mm or tipped more than 5 deg AND physics integrity (parts dynamic with gravity;
no undeclared joint). A touch counts from 0.04 N (the card weighs 0.049-0.059 N): a pair that is only near is listed with 0.

Stages (in order, each a state of the world): card lifted (its centre >= 10 mm above the glass), card in the slot (its
lower end below the mouth, inside the slot), card seated (inserted and aligned as above), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"depth_mm": 20.0, "across_mm": 1.5, "along_mm": 6.0, "plane_deg": 8.0, "still_lin_mps": 0.01, "hold_s": 1.0,
       "holder_shift_mm": 20.0, "holder_tilt_deg": 5.0, "lifted_mm": 10.0, "touch_N": 0.04}
HALF_L = 0.0428
STAGES = ["card lifted", "card in the slot", "card seated", "done"]


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def slot(row, spec):
    th = math.radians(spec["holder"]["slot_deg"]); c, s = math.cos(th), math.sin(th)
    h = row["parts"]["card_holder"]; R = rot(h["quat_wxyz"]); o = np.array(h["pos"])
    return o + R @ np.array([0.0, 0.036 * s, 0.012 + 0.036 * c]), R @ np.array([1.0, 0, 0]), R @ np.array([0.0, c, -s]), R @ np.array([0.0, s, c])


def seat(row, spec):
    m, u, v, w = slot(row, spec)
    c = row["parts"]["key_card"]; M = rot(c["quat_wxyz"]); p = np.array(c["pos"])
    ends = [p + sg * HALF_L * M[:, 0] for sg in (1, -1)]
    low = min(ends, key=lambda e: float((e - m) @ w))
    depth = -float((low - m) @ w) * 1000; across = float((low - m) @ v) * 1000; along = float((p - m) @ u) * 1000
    ang = math.degrees(math.acos(min(1.0, abs(float(M[:, 2] @ v)))))
    ok = depth >= TOL["depth_mm"] and abs(across) <= TOL["across_mm"] and abs(along) <= TOL["along_mm"] and ang < TOL["plane_deg"]
    return {"ok": bool(ok), "depth_mm": round(depth, 1), "across_mm": round(across, 2), "along_mm": round(along, 1), "plane_angle_deg": round(ang, 2)}


def touching(row, part):
    """What pushes on the part with at least touch_N; the holder also below it (its walls share the card's weight)."""
    out = set()
    for k, v in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and (v.get("N", v["F"]) >= TOL["touch_N"] or "card_holder" in (a, b)):
            out.add(b if a == part else a)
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
        dt = max(r1["t"] - r0["t"], 1e-6)
        r1["_v"] = float(np.linalg.norm(np.array(r1["parts"]["key_card"]["pos"]) - np.array(r0["parts"]["key_card"]["pos"]))) / dt
    last = trace[-1]
    preds = {"seated": seat(last, spec)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        c = touching(r, "key_card")
        if c != {"card_holder"} or r.get("_v", 0.0) >= TOL["still_lin_mps"] or r.get("vacuum") or r.get("attached"):
            hold_ok = False; bad = {"t": r["t"], "touching": sorted(c), "v_mps": round(r.get("_v", 0.0), 4), "vacuum": r.get("vacuum")}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    fl = sorted({n for r in trace for n in touching(r, "key_card") if n == "floor" or n.startswith("house:floor")})
    preds["never_dropped"] = {"ok": not fl, "floor_contacts": fl}
    h0 = trace[0]["parts"]["card_holder"]["pos"]
    sh = max(math.hypot(r["parts"]["card_holder"]["pos"][0] - h0[0], r["parts"]["card_holder"]["pos"][1] - h0[1]) for r in trace) * 1000
    tl = max(math.degrees(math.acos(max(-1.0, min(1.0, rot(r["parts"]["card_holder"]["quat_wxyz"])[2, 2])))) for r in trace)
    preds["holder_stays"] = {"ok": bool(sh < TOL["holder_shift_mm"] and tl < TOL["holder_tilt_deg"]), "max_shift_mm": round(sh, 1), "max_tilt_deg": round(tl, 2)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = all(p["ok"] for p in preds.values())
    z0 = trace[0]["parts"]["key_card"]["pos"][2]

    def in_slot(r):
        s = seat(r, spec)
        return s["depth_mm"] > 0 and abs(s["across_mm"]) <= 1.5 and abs(s["along_mm"]) <= 32.0
    conds = [lambda r: r["parts"]["key_card"]["pos"][2] - z0 >= TOL["lifted_mm"] / 1000, in_slot, lambda r: seat(r, spec)["ok"]]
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
