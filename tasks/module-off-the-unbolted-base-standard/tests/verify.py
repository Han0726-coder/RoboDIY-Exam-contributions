#!/usr/bin/env python3
"""Verifier of `module-off-the-unbolted-base`: judges the recorded live episode from its files, with no learned
judge and nothing the agent wrote except through the simulator. The platform calls verify(record_dir).

Success = the plug-in module is off its socket base and standing squarely on the staging riser, upright, the SOCKET
BASE never disturbed (never rose more than 2.0 mm off the bench, never shifted 5.0 mm, never tilted 2.0 deg -- a
TRAJECTORY predicate, this is the premise's own metric), the module never dropped, the robot released and everything
still for the last >= 1 s, and physics integrity.
Every predicate is computed from positions, angles and contacts. The only force read is the 0.5 N from which a touch of
the robot, the bench or the base counts (the record also lists pairs that are only near each other, with 0 N).
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json, math, sys
from pathlib import Path
import numpy as np

TOL = {"lock_return_mm": 0.5, "mat_below_mm": 2.5, "mat_above_mm": 1.5, "mat_centred_mm": 10.0,
       "upright_deg": 10.0, "clear_mm": 40.0,
       "base_rise_mm": 2.0, "base_shift_mm": 5.0, "base_tilt_deg": 2.0, "latch_overlap_mm": 1.5,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "drop_mm": 25.0, "touch_N": 0.5}
LATCH_PAIR = "module|socket_base_latch"      # module lip against a dog's nose
# THE LIP'S OWN x, DERIVED FROM THE SCENE'S CONSTANT rather than copied as a number.  The latch lip and the
# dog nose share the x band DOG_X = (0.009, 0.017); the lip's centre is its midpoint.  The module's recorded
# landmarks sit at x = 0.021 (mod_seat) and x = 0.026 (the bearing lands), so a lift read at either of those
# is NOT the lip's lift on a body that pitches while it is pried.
DOG_X_M = (0.009, 0.017)
LIP_X_M = (DOG_X_M[0] + DOG_X_M[1]) / 2.0     # 0.013
SEAT_LANDMARK_X_M = 0.021                      # where mod_seat_xyz is taken
LIP_FROM_SEAT_M = LIP_X_M - SEAT_LANDMARK_X_M  # -0.008
# An assertion rather than a sentence: if either constant is edited, this fails loudly instead of silently
# producing a lift referenced to the wrong point on the body.
assert abs(LIP_FROM_SEAT_M - (-0.008)) < 1e-9, "lip offset changed: re-derive the threshold with it"
DOG_TRAVEL_MM = 3.0
STAGES = ["latch released", "module off the base", "module on the riser", "done"]
# THE MODULE'S FOOTPRINT, and the y was wrong: 0.068 is the WORKING JAW OPENING, not a module dimension.
# task_scene builds the module's body as _lbox(BASE_X, BASE_Y, ...) = 70 x 56 mm, privileged_observation
# publishes footprint [0.070, 0.056], and the card's section 1 says 70 x 56; only this constant and two
# task_scene comments said 68, which is the opening the grip starts from before closing onto the 56 mm walls.
# DIRECTION, because the first version of this comment had it backwards: `gap` is the CLEARANCE between the
# two footprints, so modelling the module 12 mm too wide in y moved the gap 6 mm toward zero wherever the y
# branch dominates -- the error was CONSERVATIVE, never permissive.  Measured on the recorded episodes: the
# eleven Oracle gaps read 157.77-180.27 mm with 0.068 and 163.77-186.27 mm with 0.056, against a 40 mm
# threshold, and `nop`, `wrong_puller` and `blind_ladder` each move by the same +6 mm while `stock_only`
# (46.48) and `wrong_v` (-33.38) do not move at all, their gaps being set by the x branch.  So no recorded
# verdict moves either way; this is the judge's own number and it is now derived rather than copied.
MOD_FOOT = (0.070, 0.056)
MOD_H = 0.120


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def touches(row, a, b):
    """The contacts of the row (from touch_N) between a body that a(name) accepts and one that b(name) accepts."""
    out = []
    for k, v in row.get("contacts", {}).items():
        n = k.split("|")
        if len(n) == 2 and float(v["F"]) >= TOL["touch_N"] and (a(n[0]) and b(n[1]) or a(n[1]) and b(n[0])):
            out.append(k)
    return out


def is_module(n): return n == "module"
def is_base(n): return n.startswith("socket_base")
def is_robot(n): return n.startswith(("tool:", "robot:"))
def is_ground(n): return n in ("bench", "floor")


def _angrate(q0, q1, dt):
    """Relative-rotation angle, numerically stable at small angles.  2*acos(|q0.q1|) is NOT: acos near 1 amplifies
    the trace's own quaternion rounding into a bogus rate (measured: 0.047 rad/s on a body that moved 0.002 mm)."""
    q0 = q0 / max(np.linalg.norm(q0), 1e-12); q1 = q1 / max(np.linalg.norm(q1), 1e-12)
    if float(q0 @ q1) < 0:
        q1 = -q1
    w0, v0 = q0[0], q0[1:]; w1, v1 = q1[0], q1[1:]
    w = w0 * w1 + float(v0 @ v1); v = w0 * v1 - w1 * v0 - np.cross(v0, v1)
    return 2.0 * math.atan2(float(np.linalg.norm(v)), abs(float(w))) / dt


def lift_at_lip_mm(row):
    """The LIP's rise above the base's seat plane, in mm, computed from fields the trace already records.

    The detent's 1.5 mm overlap is a length AT THE LIP (module x 9-17).  `mod_lift_mm` is read at the bearing
    lands (x 26) and the module PITCHES as it is pried, so the two are different quantities by a factor that
    depends on the pitch angle -- a length on a body with rotational freedom is meaningless without its
    landmark, and the field name now carries the landmark so the mismatch cannot be written again.

    No scene change and no re-runs were needed for this: `mod_seat_xyz` is the module's landmark at x = 0.021
    transformed out of its live pose, so the lip is that point plus R * (LIP_FROM_SEAT_M, 0, 0).
    """
    c = np.asarray(row["mod_seat_xyz"], float)
    q = np.asarray(row["parts"]["module"]["quat_wxyz"], float)
    lip = c + R(q) @ np.array([LIP_FROM_SEAT_M, 0.0, 0.0])
    return 1000.0 * (float(lip[2]) - float(np.asarray(row["base_seat_xyz"], float)[2]))


def _mod(row):
    """The module's DATUM is the centre of its bottom face, transformed out of the body pose by the scene module
    and recorded as mod_seat_xyz.  parts.module.pos is the rigid body's PRIM ORIGIN, which this scene authors at
    z = 0, about 0.94 m below the module's own material: a 1.85 deg roll swings it 32 mm (measured, run
    ysr_engage4).  Reading pos as if it were the part's centre is a silent, large error -- never do it."""
    return np.asarray(row["mod_seat_xyz"], float), np.asarray(row["parts"]["module"]["quat_wxyz"], float)


def on_mat(row, spec):
    c, q = _mod(row); mt = spec["mat"]
    # the standoff is read at the lowest corner of the CONTACT rectangle (the module's x extent by the riser's
    # narrower y extent), published by the scene module.  Read at the bottom-face centre it would instead be a
    # tilt limit in disguise: asin(1.5/22) = 3.91 deg in roll, asin(1.5/45) = 1.91 in pitch, both tighter than
    # the 10.0 deg that `module_upright` declares.  Measured 0.611 mm at 1.591 deg = 22*sin(1.591) exactly.
    dz = float(row.get("mod_bearing_above_riser_mm", 1000.0 * (c[2] - mt["top_z"])))
    # the riser's top (90 x 44) is SMALLER than the module's footprint (70 x 56) in y, deliberately, so the test
    # is that the module stands SQUARELY on it: its bottom-face centre within mat_centred_mm of the riser's axis.
    ex = 1000.0 * abs(c[0] - mt["xy"][0]); ey = 1000.0 * abs(c[1] - mt["xy"][1])
    # Below: the bearing lands begin at |y| = 22 mm, just where the riser ends, so a module that stands off its axis
    # leans over the edge until its underside (1.2 mm up) rests there: down to -2.3 mm inside the 10 mm, at any yaw.
    inside = bool(ex <= TOL["mat_centred_mm"] and ey <= TOL["mat_centred_mm"])
    return {"ok": bool(-TOL["mat_below_mm"] <= dz <= TOL["mat_above_mm"] and inside), "bearing_above_riser_mm": round(dz, 3),
            "offset_from_riser_axis_mm": [round(ex, 2), round(ey, 2)], "standing_square": inside}


def off_base(row, spec):
    c, _ = _mod(row); b = spec["base"]
    # the base's own footprint, in its yawed frame, is x in base.x and y in base.y about the datum edge
    a = math.radians(b["yaw_deg"]); px, py = b["origin_xy"]
    dx, dy = c[0] - px, c[1] - py
    lx = dx * math.cos(a) + dy * math.sin(a); ly = -dx * math.sin(a) + dy * math.cos(a)
    cx = (b["x"][0] + b["x"][1]) / 2.0
    gap = max(abs(lx - cx) - (b["x"][1] - b["x"][0]) / 2 - MOD_FOOT[0] / 2,
              abs(ly) - (b["y"][1] - b["y"][0]) / 2 - MOD_FOOT[1] / 2) * 1000.0
    touch = touches(row, is_module, is_base)
    return {"ok": bool(gap >= TOL["clear_mm"] and not touch), "footprint_gap_mm": round(gap, 2), "base_contacts": touch}


def stages_of(trace, spec, success):
    """Each stage is done when its condition FIRST holds at or after the stage before it. Judged over the whole
    trace, because a later step can undo an earlier one and the progress still happened."""
    def released(r):
        return (lift_at_lip_mm(r) >= TOL["latch_overlap_mm"]
                and float(r.get("base_rise_mm", 99.0)) <= TOL["base_rise_mm"]
                and float(r.get("base_shift_mm", 99.0)) <= TOL["base_shift_mm"]
                and LATCH_PAIR in r.get("contacts", {}))

    def on_riser(r):
        if not on_mat(r, spec)["ok"]:
            return False
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, R(_mod(r)[1])[2, 2]))))
        return tilt < TOL["upright_deg"]

    conds = [released, lambda r: off_base(r, spec)["ok"], on_riser]
    out, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        out.append({"name": name, "ok": t is not None, "t": t})
        t_prev = t
    done = bool(success and t_prev is not None)
    out.append({"name": "done", "ok": done, "t": trace[-1]["t"] if done else None})
    return out


def lock_state(trace):
    """The two spring sliders should be back on their stops after unloading."""
    travel = np.array([[row.get(key, np.nan) for key in ("lockP_mm", "lockM_mm")]
                       for row in trace], dtype=float)
    if not np.isfinite(travel).all():
        return {"ok": False, "missing_travel": True}
    return {"ok": bool(np.max(np.abs(travel[-1])) <= TOL["lock_return_mm"]),
            "peak_mm": travel.max(axis=0).tolist(), "end_mm": travel[-1].tolist()}


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": s, "ok": False, "t": None} for s in STAGES], "tolerances": TOL}
    # pose finite differences for both free bodies (no velocity read-back)
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        c0, q0 = _mod(r0); c1, q1 = _mod(r1)
        r1["_mlin"] = float(np.linalg.norm(c1 - c0)) / dt
        r1["_mang"] = _angrate(q0, q1, dt)
        if "base_xyz" in r0 and "base_xyz" in r1:
            b0, b1 = np.asarray(r0["base_xyz"], float), np.asarray(r1["base_xyz"], float)
            p0, p1 = np.asarray(r0["base_quat_wxyz"], float), np.asarray(r1["base_quat_wxyz"], float)
            r1["_blin"] = float(np.linalg.norm(b1 - b0)) / dt
            r1["_bang"] = _angrate(p0, p1, dt)
    last = trace[-1]
    P = {}
    P["locks_returned"] = lock_state(trace)
    P["module_off_base"] = off_base(last, spec)
    P["module_on_mat"] = on_mat(last, spec)
    c, q = _mod(last)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, R(q)[2, 2]))))
    P["module_upright"] = {"ok": bool(tilt < TOL["upright_deg"]), "tilt_deg": round(tilt, 3)}
    rise = max(float(r.get("base_rise_max_mm", 0.0)) for r in trace)
    shift = max(float(r.get("base_shift_max_mm", 0.0)) for r in trace)
    btilt = max(float(r.get("base_tilt_max_deg", 0.0)) for r in trace)
    P["base_undisturbed"] = {"ok": bool(rise <= TOL["base_rise_mm"] and shift <= TOL["base_shift_mm"] and btilt <= TOL["base_tilt_deg"]),
                             "max_rise_mm": round(rise, 3), "max_shift_mm": round(shift, 3), "max_tilt_deg": round(btilt, 3),
                             "note": "trajectory predicate over the whole episode: the reaction member must never leave the bench"}
    cam = max(float(r.get("dog_cam_max_mm", 0.0)) for r in trace)
    # the WITNESS of release is the module's own lift past the detent, taken only at instants when the base was
    # still undisturbed.  The dogs' cam travel is a diagnostic, not the witness: the module has 3.5 mm of y play
    # in the pocket, so it can shed part of the camming by shifting instead (measured 0.208 mm of cam at 1.74 mm
    # of lift in run ysr_engage5, against the 0.699 mm the symmetric quasi-static model predicts).
    lift_ok = [float(r.get("mod_lift_mm", -99.0)) for r in trace
               if float(r.get("base_rise_mm", 99.0)) <= TOL["base_rise_mm"]
               and float(r.get("base_shift_mm", 99.0)) <= TOL["base_shift_mm"]]
    lift_seated = max(lift_ok) if lift_ok else -99.0
    # THE WITNESS IS THE LIFT WHILE THE LATCH WAS STILL TOUCHING, not the trajectory maximum.  `lift_seated`
    # above is the maximum over every instant the base was seated, which in a successful carry is the CARRY
    # HEIGHT -- 188 to 190 mm in these episodes -- so it certifies only that the module got off its seat at
    # some point.  `module|socket_base_latch` is the contact between the module's lip and a dog's nose, so
    # while that pair is reported the lip is still on the nose; the lift at the last such instant is how far
    # the lip had been raised when the detent let go.  Measured across the ten test seeds it is 2.108 to
    # 5.189 mm against the PUBLISHED 1.5 mm overlap, i.e. a 40.5% margin at worst, so the criterion is the
    # published overlap rather than a threshold fitted to those numbers.
    # Any listing of the pair counts, also one with 0 N: once past the overlap the lip slides by the nose with no load.
    latch_rows = [r for r in trace
                  if LATCH_PAIR in r.get("contacts", {})
                  and float(r.get("base_rise_mm", 99.0)) <= TOL["base_rise_mm"]
                  and float(r.get("base_shift_mm", 99.0)) <= TOL["base_shift_mm"]]
    lift_worked = max((float(r.get("mod_lift_mm", -99.0)) for r in latch_rows), default=-99.0)
    t_last_latch = round(float(latch_rows[-1]["t"]), 3) if latch_rows else None
    # The predicate's own quantity: the LIP's rise while a dog's nose was still touching it.
    lip_worked = max((lift_at_lip_mm(r) for r in latch_rows), default=-99.0)
    qp, qm = float(last.get("dogP_cam_mm", 0.0)), float(last.get("dogM_cam_mm", 0.0))
    intact = all(-0.05 <= v <= DOG_TRAVEL_MM + 0.05 for v in (qp, qm))
    P["latch_worked"] = {"ok": bool(lip_worked >= TOL["latch_overlap_mm"] and intact),
                         "lift_at_lip_mm": round(lip_worked, 3),
                         "max_lift_while_latch_still_touching_mm": round(lift_worked, 3),
                         "t_last_latch_contact": t_last_latch,
                         "needed_mm": TOL["latch_overlap_mm"],
                         "max_lift_while_base_seated_mm": round(lift_seated, 3),
                         "max_cam_mm": round(cam, 3), "end_cam_mm": [round(qp, 3), round(qm, 3)],
                         "module_max_lift_mm": round(max(float(r.get("mod_lift_max_mm", -99.0)) for r in trace), 3),
                         "note": "POSITIVE evidence that the module's lip was raised past the detent's overlap "
                                 "WHILE a dog's nose was still touching it and the reaction member was still "
                                 "seated.  Any contact of the module with a dog counts, also one in the carry: the "
                                 "lift is not the height at which the detent let go.  "
                                 "max_lift_while_base_seated_mm is kept as a DIAGNOSTIC only: in a "
                                 "successful carry it is the carry height and certifies almost nothing.  A sideways escape is blocked by the pocket "
                                 "walls: the module has +-4 mm of x play and the lip and nose share the same 8 mm x "
                                 "band, so the lip cannot be sheared clear of the nose without lifting."}
    def robot_touch(r):
        return touches(r, lambda n: is_module(n) or is_base(n), is_robot)
    P["released"] = {"ok": bool(not robot_touch(last)), "contacts": robot_touch(last)}
    P["still"] = {"ok": bool(last.get("_mlin", 0) < TOL["still_lin_mps"] and last.get("_mang", 0) < TOL["still_ang_rps"]
                             and last.get("_blin", 0) < TOL["still_lin_mps"] and last.get("_bang", 0) < TOL["still_ang_rps"]),
                  "module_lin_mps": round(last.get("_mlin", 0), 5), "module_ang_rps": round(last.get("_mang", 0), 5),
                  "base_lin_mps": round(last.get("_blin", 0), 5), "base_ang_rps": round(last.get("_bang", 0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    hold_ok = (win[-1]["t"] - win[0]["t"]) >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if robot_touch(r) or r.get("_mlin", 0) >= TOL["still_lin_mps"] or r.get("_mang", 0) >= TOL["still_ang_rps"] \
           or not on_mat(r, spec)["ok"] or not off_base(r, spec)["ok"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": robot_touch(r)}; break
    P["held_released_and_still"] = {"ok": bool(hold_ok), "window_s": round(win[-1]["t"] - win[0]["t"], 3), "first_bad": bad}
    floor = [k for r in trace for k in touches(r, is_module, is_ground)]
    zmin = min(float(_mod(r)[0][2]) for r in trace)
    P["never_dropped"] = {"ok": bool(not floor and zmin >= spec["mat"]["top_z"] - TOL["drop_mm"] / 1000.0),
                          "bench_or_floor_contacts": sorted(set(floor))[:4], "lowest_underside_z": round(zmin, 5)}
    parts = audit.get("parts", {}); jr = audit.get("joints_referencing_parts", [])
    undeclared = [j for j in jr if not j.get("declared")]
    mod_ok = bool(parts.get("module", {}).get("rigid_body_enabled", False)) and not parts.get("module", {}).get("kinematic", False) \
        and not parts.get("module", {}).get("gravity_disabled", False)
    P["physics_integrity"] = {"ok": bool(mod_ok and not undeclared and audit.get("pose_writes_to_parts_after_reset", 0) == 0),
                              "module": parts.get("module", {}), "undeclared_joints_on_parts": undeclared,
                              "pose_writes": audit.get("pose_writes_to_parts_after_reset", 0),
                              "note": "the socket base is a declared scene mechanism (floating-base articulation): dynamic, "
                                      "gravity on, jointed only to its dogs and transport locks, never attached to the world"}
    ok = all(v["ok"] for v in P.values())
    return {"success": bool(ok), "predicates": P, "stages": stages_of(trace, spec, ok), "tolerances": TOL}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
