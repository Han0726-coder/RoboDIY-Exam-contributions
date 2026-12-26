#!/usr/bin/env python3
"""Verifier of get-the-ring-from-storage: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. Every trace row carries the scene's measure() (scene.py): for each
pot its middle from its saucer's (pot{k}_off_mm), its foot above the saucer's floor (pot{k}_up_mm) and its tilt; the key's
place in the lock, the lock's angle (key_deg), the lid's (lid_deg), the tray on the mat, the ring in the dish; and the latched
key_revealed, unlocked, lid_opened, ring_out.

Success = the ring lies in the jewellery dish AND the lock was opened with the key AND the lid stands open or is closed again
AND the tray lies flat on the felt mat AND the three pots stand on their saucers AND no pot was ever tipped over AND for the
last >= 1 s all this holds, nothing of the robot or its tool touches a part (TOL touch_*), no vacuum holds one, and they are still AND no
part ever touched the floor AND physics integrity.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"ring_dish_r_mm": 40.0, "ring_dish_up_mm": 10.0, "unlock_deg": 85.0, "lid_open_deg": 95.0, "lid_closed_deg": 3.0, "tray_off_mm": 40.0,
       "tray_up_mm": 3.0, "tray_tilt_deg": 3.0, "pot_off_mm": 15.0, "pot_up_mm": 3.0, "pot_tilt_deg": 5.0, "tipped_deg": 30.0, "pot_lifted_mm": 20.0,
       "key_off_mm": 2.0, "key_seat_mm": 4.0, "key_open_off_mm": 5.0, "key_open_seat_mm": 18.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "touch_N": 0.5, "touch_key_N": 0.25, "touch_ring_N": 0.07}          # a touch counts from these (key and ring: a little less than their weight)
STAGES = ["pot lifted", "key in sight", "key in the lock", "lock open", "lid open", "tray on the mat", "ring in the dish", "pots back", "done"]
POTS = ("pot0", "pot1", "pot2")
PARTS = (*POTS, "key", "lock", "lid", "tray", "ring")
TOUCH = {p: TOL.get(f"touch_{p}_N", TOL["touch_N"]) for p in PARTS}


def ring_in_dish(r):
    return r["ring_dish_r_mm"] <= TOL["ring_dish_r_mm"] and -1.0 <= r["ring_dish_up_mm"] <= TOL["ring_dish_up_mm"]


def lid_ok(r):
    return r["lid_deg"] >= TOL["lid_open_deg"] or r["lid_deg"] <= TOL["lid_closed_deg"]


def tray_on_mat(r):
    return r["tray_mat_off_mm"] <= TOL["tray_off_mm"] and abs(r["tray_mat_up_mm"]) <= TOL["tray_up_mm"] and r["tray_tilt_deg"] <= TOL["tray_tilt_deg"]


def pots_back(r):
    return all(r[k + "_off_mm"] <= TOL["pot_off_mm"] and abs(r[k + "_up_mm"]) <= TOL["pot_up_mm"] and r[k + "_tilt_deg"] < TOL["pot_tilt_deg"] for k in POTS)


def key_in_lock(r):
    """A stage only. Deeper than its seat counts too: in records from before the key had CCD, a dropped key could sink a few mm into the lock."""
    return r["key_lock_off_mm"] <= TOL["key_off_mm"] and -10.0 <= r["key_seat_mm"] <= TOL["key_seat_mm"]


def state_ok(r):
    return ring_in_dish(r) and lid_ok(r) and tray_on_mat(r) and pots_back(r)


def opened_with_key(r):
    """The key's blade (22 mm) is in the keyhole, seated or not: asked of the first row in which the lock is open."""
    return r["key_lock_off_mm"] <= TOL["key_open_off_mm"] and abs(r["key_seat_mm"]) <= TOL["key_open_seat_mm"]


def touches(r):
    """The contact pairs of a row in which a part is touched hard enough to count."""
    return [k for k, v in r.get("contacts", {}).items() if any(v["F"] >= TOUCH[n] for n in k.split("|") if n in TOUCH)]


def robot_on(r):
    """Touches of the robot (or its tool) on a part."""
    return [k for k in touches(r) if "tool:" in k or "robot:" in k]


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    for r0, r1 in zip(win[:-1], win[1:]):                       # speeds from the logged poses
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for b in PARTS:
            a, c = r0["parts"][b], r1["parts"][b]
            lin = max(lin, float(np.linalg.norm(np.subtract(c["pos"], a["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], c["quat_wxyz"]))))) / dt)
        r1["_still"] = lin < TOL["still_lin_mps"] and ang < TOL["still_ang_rps"]
    pick = lambda *ks: {k: last[k] for k in ks}   # noqa: E731
    P = {}
    P["ring_in_dish"] = {"ok": ring_in_dish(last), **pick("ring_dish_r_mm", "ring_dish_up_mm")}
    opened = next((r for r in trace if r["unlocked"]), None); by_key = opened is not None and opened_with_key(opened)
    P["lock_opened"] = {"ok": by_key, "max_key_deg": max(abs(r["key_deg"]) for r in trace),
                        "at_opening": None if opened is None else {k: opened[k] for k in ("t", "key_lock_off_mm", "key_seat_mm")}}
    P["lid_open_or_closed"] = {"ok": lid_ok(last), **pick("lid_deg")}
    P["tray_on_mat"] = {"ok": tray_on_mat(last), **pick("tray_mat_off_mm", "tray_mat_up_mm", "tray_tilt_deg")}
    P["pots_back"] = {"ok": pots_back(last), **pick(*(f"{k}_{f}" for k in POTS for f in ("off_mm", "up_mm", "tilt_deg")))}
    tipped = [k for k in POTS if max(r[k + "_tilt_deg"] for r in trace) > TOL["tipped_deg"]]
    P["no_pot_tipped_over"] = {"ok": not tipped, "tipped": tipped}
    bad = next(({"t": r["t"], "contacts": robot_on(r), "attached": r.get("attached"), "state_ok": state_ok(r), "still": r.get("_still", True)} for r in win
                if robot_on(r) or r.get("attached") or not state_ok(r) or not r.get("_still", True)), None)
    P["released_and_still_1s"] = {"ok": bad is None and win[-1]["t"] - win[0]["t"] >= TOL["hold_s"] - 0.04, "first_violation": bad}
    floor = sorted({k for r in trace for k in touches(r) if "floor" in k.split("|")})
    P["nothing_dropped"] = {"ok": not floor, "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    P["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                              and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = all(v["ok"] for v in P.values())
    conds = [lambda r: max(r[k + "_up_mm"] for k in POTS) >= TOL["pot_lifted_mm"], lambda r: r["key_revealed"], key_in_lock, lambda r: r["unlocked"] and by_key,
             lambda r: r["lid_deg"] >= TOL["lid_open_deg"], tray_on_mat, ring_in_dish, pots_back]
    stages, t0 = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t0 = next((r["t"] for r in trace if r["t"] >= t0 and cond(r)), None) if t0 is not None else None
        stages.append({"name": name, "ok": t0 is not None, "t": t0})
    stages.append({"name": "done", "ok": bool(success and t0 is not None), "t": tf if success and t0 is not None else None})
    return {"success": bool(success), "predicates": P, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
