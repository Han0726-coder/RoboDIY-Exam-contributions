#!/usr/bin/env python3
"""Verifier of repair-the-failed-server-node: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row (scene.py,
extra_state): the plug's way out of its jack and its latch, the load on the jack's floor, the screws' turns, the cover from
its seat, the memory levers, both sticks, the jumper cap.

Success = the blue plug was out of its jack (16 mm) and is latched in it again (at most 1.5 mm out) AND the cover was off
(100 mm from its seat) and is closed (within 2 mm sideways, 0.8 mm in height, 1 deg of tilt, 2 deg of yaw) with both screws
back within 30 deg of their seat AND the failed stick lies in the red bin AND the new stick is latched in its slot (lower
edge within 1 mm of its seat, tilt at most 3 deg) AND the jumper cap came off the pins (6.5 mm) and sits on pins 2-3 (within
0.5 mm, turned at most 10 deg, tilted at most 5 deg) AND the robot and its tools pushed on neither memory lever with more than
40 N (the push averaged over 1/30 s, median over any 0.1 s) AND the plug on the jack's floor with no more than 50 N (the same) AND
no part touched the floor (a touch: 0.5 N, or the part's weight if that is less) AND, for the last >= 1 s, all of
these states hold, nothing of the robot or its tool touches a part, no vacuum holds one and every part is still (|v| < 1
cm/s, |w| < 0.2 rad/s) AND physics integrity.

Stages (in order, each a state of the world): cable unplugged, cover off, failed stick released, failed stick in the bin,
new stick latched, jumper on pins 2-3, cover screwed down, cable plugged in, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"plug_clear_mm": 16.0, "plug_in_mm": 1.5, "cover_off_mm": 100.0, "cover_xy_mm": 2.0, "cover_z_mm": 0.8, "cover_tilt_deg": 1.0, "cover_yaw_deg": 2.0,
       "screw_tight_deg": 30.0, "stick_up_mm": 1.0, "stick_tilt_deg": 3.0, "cap_xy_mm": 0.5, "cap_z_mm": 0.5, "cap_turn_deg": 10.0, "cap_tilt_deg": 5.0,
       "lever_force_N": 40.0, "force_window_s": 0.1, "jack_floor_N": 50.0, "still_lin_mps": 0.01, "still_ang_rps": 0.20, "hold_s": 1.0}
STAGES = ["cable unplugged", "cover off", "failed stick released", "failed stick in the bin", "new stick latched", "jumper on pins 2-3",
          "cover screwed down", "cable plugged in", "done"]
PARTS = ("plug", "cover", "old_stick", "new_stick", "lever_a", "lever_b", "jumper")
# a touch counts from 0.5 N, or from the part's weight if that is less (40, 30, 20 and 2 g; rounded down)
TOUCH_N = {"plug": 0.39, "cover": 0.5, "old_stick": 0.29, "new_stick": 0.29, "lever_a": 0.19, "lever_b": 0.19, "jumper": 0.019}


def of_robot(name):
    return name.startswith(("tool:", "robot:"))


def push_on(row, part):
    """How hard the robot and its tools push on this part in this row (N), added over their contact pairs with it."""
    return sum(float(v["N"]) for k, v in row.get("contacts", {}).items() if part in k.split("|") and any(of_robot(n) for n in k.split("|")))


def touches(row, other):
    """The contact pairs of a part with a body whose name other() accepts that count as a touch."""
    out = []
    for k, v in row.get("contacts", {}).items():
        a, b = k.split("|")
        if any(p in TOUCH_N and other(o) and float(v["F"]) >= TOUCH_N[p] for p, o in ((a, b), (b, a))):
            out.append(k)
    return out


def states(r, spec):
    """The final-state conditions, judged on one row."""
    b = spec["bin"]; m = r["old_mid_xyz"]; c, w = b["center_xy"], b["inner"]
    return {
        "failed_stick_in_bin": {"ok": bool(abs(m[0] - c[0]) <= w[0] / 2 and abs(m[1] - c[1]) <= w[1] / 2 and m[2] < b["rim_z"]), "middle_xyz": m},
        "new_stick_latched": {"ok": bool(r["new_latched"] and abs(r["new_up_mm"]) <= TOL["stick_up_mm"] and r["new_tilt_deg"] <= TOL["stick_tilt_deg"]),
                              "up_mm": r["new_up_mm"], "tilt_deg": r["new_tilt_deg"], "latched": r["new_latched"]},
        "jumper_on_pins_2_3": {"ok": bool(r["cap_off_pins"] and r["cap_target_mm"] <= TOL["cap_xy_mm"] and abs(r["cap_up_mm"]) <= TOL["cap_z_mm"]
                                          and r["cap_turn_deg"] <= TOL["cap_turn_deg"] and r["cap_tilt_deg"] <= TOL["cap_tilt_deg"]),
                               **{k: r[k] for k in ("cap_off_pins", "cap_target_mm", "cap_up_mm", "cap_turn_deg", "cap_tilt_deg")}},
        "cover_closed": {"ok": bool(all(abs(r[k]) <= TOL[k] for k in ("cover_xy_mm", "cover_z_mm", "cover_tilt_deg", "cover_yaw_deg"))),
                         **{k: r[k] for k in ("cover_xy_mm", "cover_z_mm", "cover_tilt_deg", "cover_yaw_deg")}},
        "screws_tight": {"ok": bool(r["cover_opened"] and r["cover_held"] and all(a <= TOL["screw_tight_deg"] for a in r["screw_deg"])),
                         "screw_deg": r["screw_deg"], "cover_held": r["cover_held"], "cover_was_free": r["cover_opened"]},
        "cable_latched": {"ok": bool(r["plug_latched"] and abs(r["plug_out_mm"]) <= TOL["plug_in_mm"]), "plug_out_mm": r["plug_out_mm"], "latched": r["plug_latched"]},
    }


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]; first = lambda cond: next((r["t"] for r in trace if cond(r)), None)   # noqa: E731
    preds = {}
    t_out, t_off = first(lambda r: r["plug_out_mm"] >= TOL["plug_clear_mm"]), first(lambda r: r["cover_xy_mm"] >= TOL["cover_off_mm"])
    preds["cable_was_unplugged"] = {"ok": t_out is not None, "first_t": t_out, "max_out_mm": max(r["plug_out_mm"] for r in trace)}
    preds["cover_was_off"] = {"ok": t_off is not None, "first_t": t_off}
    preds.update(states(last, spec))
    n = max(1, int(round(TOL["force_window_s"] * 30)))
    held = lambda fs: round(max(float(np.median(fs[i:i + n])) for i in range(max(1, len(fs) - n + 1))), 2)   # noqa: E731  the largest 0.1 s median
    peak = {k: held([push_on(r, k) for r in trace]) for k in ("lever_a", "lever_b")}
    preds["levers_not_forced"] = {"ok": bool(max(peak.values()) <= TOL["lever_force_N"]), "peak_median_force_N": peak}
    jack = [float(r.get("contacts", {}).get("jack floor|plug", {}).get("N", 0.0)) for r in trace]
    preds["jack_not_overloaded"] = {"ok": bool(held(jack) <= TOL["jack_floor_N"]), "peak_median_force_N": held(jack), "raw_single_sample_max_N": max(jack)}
    dropped = sorted({k for r in trace for k in touches(r, lambda n: n == "floor")})
    preds["nothing_dropped"] = {"ok": not dropped, "floor_contacts": dropped}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]; span = win[-1]["t"] - win[0]["t"]; bad = None
    for r0, r1 in [(None, win[0])] + list(zip(win[:-1], win[1:])):
        lin = ang = 0.0
        if r0 is not None:                                   # speeds by finite differences of the logged poses
            dt = max(r1["t"] - r0["t"], 1e-6)
            for k in PARTS:
                a, b = r0["parts"][k], r1["parts"][k]
                lin = max(lin, math.dist(a["pos"], b["pos"]) / dt)
                qa, qb = np.array(a["quat_wxyz"]), np.array(b["quat_wxyz"]); qb = qb if float(qa @ qb) >= 0 else -qb
                ang = max(ang, 2.0 * float(np.linalg.norm(qb - qa)) / dt)
        failed = [k for k, v in states(r1, spec).items() if not v["ok"]]; touch = touches(r1, of_robot)
        if failed or touch or r1.get("vacuum") or r1.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]:
            bad = {"t": r1["t"], "failed": failed, "contacts": touch, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(bad is None and span >= TOL["hold_s"] - 0.04), "window_s": round(span, 3), "first_violation": bad}
    pa, joints = audit.get("parts", {}), audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in preds.values()))
    ok = lambda *ks: (lambda r: (lambda s: all(s[k]["ok"] for k in ks))(states(r, spec)))   # noqa: E731
    conds = [lambda r: r["plug_out_mm"] >= TOL["plug_clear_mm"], lambda r: r["cover_xy_mm"] >= TOL["cover_off_mm"], lambda r: bool(r["old_released"]),
             ok("failed_stick_in_bin"), ok("new_stick_latched"), ok("jumper_on_pins_2_3"), ok("cover_closed", "screws_tight"), ok("cable_latched")]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": {**TOL, "touch_N": TOUCH_N}, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
