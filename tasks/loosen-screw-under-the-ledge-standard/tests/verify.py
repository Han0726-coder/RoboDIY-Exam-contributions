#!/usr/bin/env python3
"""Verifier of `loosen-screw-under-the-ledge`: judges the recorded live episode from its files, with no learned
judge and nothing the agent wrote except through the simulator. The platform calls verify(record_dir).

Success = the screw has turned one full turn in its loosening direction, and the turning was done BY A TOOL BEARING
ON ITS FLATS rather than by anything else: of the net rotation, 360 deg remain after every forward degree that was not
turned that way is taken off, so degrees that were wound back never count twice; nothing was driven into the ledge, the
bracket plate or the wall; and at the end the robot has let go and everything is still, for the last >= 1 s.

The screw turns in place: the thread is a revolute joint with a friction torque and no axial travel, so there is no
"removed" state to judge and none is judged. `screw_loosened_deg` comes from the scene module, signed so that a
positive number is the loosening direction whichever hand this seed's thread has.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json, math, sys
from pathlib import Path
import numpy as np

TOL = {"rotation_deg": 360.0, "ledge_force_N": 120.0, "plate_force_N": 120.0, "force_window_s": 0.1,
       "wall_force_N": 120.0, "still_ang_rps": 0.10, "hold_s": 1.0, "engaged_force_N": 0.5,
       "under_ledge_mm": 2.0, "seated_frac_of_head": 0.5,
       "backdrive_deg": 20.0}
STAGES = ["driver under the ledge", "socket on the flats", "screw turned one full turn", "done"]


def robot_on(k, name):
    """Is this contact pair the robot or its tool on the body `name`? Whole names: a tool may be called D_screw_wrench."""
    ends = k.split("|")
    return name in ends and any(e.startswith(("tool:", "robot:")) for e in ends)


def on_flats(row, spec):
    """A robot/tool contact on the screw WHILE the tool has descended over the flats.

    Contact alone is not the witness and an earlier version took it to be. A socket resting on the head's TOP
    face touches the screw and pushes hard -- a real run showed 26 to 162 N there -- while bearing on nothing
    that can carry torque, and that run's stage 2 fired with the screw at 0.000 deg for the whole episode. The
    depth term is what makes the stage mean its own name: the working point must be at least half the flats'
    height below the head's top, which cannot happen while the tool is sitting on it."""
    z = float(np.asarray(row["tcp"], float)[2]) if "tcp" in row else None
    if z is None:
        return []
    sc = spec["screw"]
    need = float(sc["head_top_z"]) - TOL["seated_frac_of_head"] * float(sc["head_h"])
    if z > need:
        return []
    return [k for k, v in row.get("contacts", {}).items()
            if robot_on(k, "screw") and float(v.get("F", 0.0)) > TOL["engaged_force_N"]]


def under_ledge(row, spec):
    """The TCP under the shelf, below its underside: the tool has got into the gap at all.

    The trace row's key is "tcp". An earlier version read "tcp_xyz", which no row carries, so this stage
    could never fire however the arm moved -- and test_stages3.py built its synthetic rows with the same
    invented name, so the local test confirmed the invention rather than catching it. check_trace_keys.py
    now takes the key set from a real trace.jsonl instead of from anyone's memory."""
    if "tcp" not in row:
        return False
    x, y, z = (float(v) for v in row["tcp"])
    lg, (sx, sy), a = spec["ledge"], spec["screw"]["axis_xy"], math.radians(spec["plate"]["yaw_deg"])
    u = (x - sx) * math.cos(a) + (y - sy) * math.sin(a)          # from the screw, in the plate's frame
    v = (y - sy) * math.cos(a) - (x - sx) * math.sin(a)
    return (lg["reach"] - lg["length"] <= u <= lg["reach"] and abs(v) <= lg["half_y"]
            and z <= lg["underside_z"] - TOL["under_ledge_mm"] / 1000.0)


def loosened(row):
    return float(row.get("screw_loosened_deg", 0.0))


def window_median_force(trace, want):
    """Per 1/30 s row the push of the robot and its tools on `want` (N, averaged over the row; added up over the pairs);
    the criterion is the median over each 0.1 s window (3 rows), so a press that lasts counts and a spike does not."""
    fs = []
    for r in trace:
        on = {k: float(v.get("N", v.get("F", 0.0))) for k, v in r.get("contacts", {}).items() if robot_on(k, want)}
        fs.append((sum(on.values()), {"t": r["t"], "pair": max(on, key=on.get)} if on else None))
    raw = max([f for f, _ in fs], default=0.0)
    best, where = 0.0, None
    for i in range(len(fs) - 2):
        med = sorted(x[0] for x in fs[i:i + 3])[1]
        if med > best:
            best, where = med, fs[i + 1][1]
    return best, where, raw


def stages_of(trace, spec, success):
    """Each stage is done when its condition FIRST holds at or after the stage before it, judged over the whole
    trace: a later step may undo an earlier one and the progress still happened."""
    conds = [lambda r: under_ledge(r, spec),
             lambda r: bool(on_flats(r, spec)),
             lambda r: loosened(r) >= TOL["rotation_deg"]]
    out, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        out.append({"name": name, "ok": t is not None, "t": t})
        t_prev = t
    done = bool(success and t_prev is not None)
    out.append({"name": "done", "ok": done, "t": trace[-1]["t"] if done else None})
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": s, "ok": False, "t": None} for s in STAGES], "tolerances": TOL}
    last = trace[-1]
    P = {}

    net = loosened(last)
    peak = max(loosened(r) for r in trace)
    P["screw_loosened"] = {"ok": bool(net >= TOL["rotation_deg"]), "loosened_deg": round(net, 2),
                           "peak_deg": round(peak, 2), "needed_deg": TOL["rotation_deg"],
                           "hand": spec["screw"]["thread_hand"],
                           "note": "signed by the scene module so that positive is this seed's loosening direction; "
                                   "the thread has no pitch, so the screw turns in place and removal is not judged"}

    # the turning must have been done BY A TOOL ON THE FLATS. Walk the trace and credit only the rotation that
    # advanced while a robot/tool contact was bearing on the screw above the engagement force. The forward sum alone
    # would count degrees twice that were wound back and turned again, so the net rotation less the uncredited part
    # must reach the full turn as well.
    credited, uncredited = 0.0, 0.0
    for a, b in zip(trace[:-1], trace[1:]):
        d = loosened(b) - loosened(a)
        if d <= 0:
            continue
        if on_flats(a, spec) or on_flats(b, spec):
            credited += d
        else:
            uncredited += d
    by_tool = min(credited, net - uncredited)
    P["turned_by_the_tool"] = {"ok": bool(by_tool >= TOL["rotation_deg"]), "by_tool_deg": round(by_tool, 2),
                               "credited_deg": round(credited, 2), "uncredited_deg": round(uncredited, 2),
                               "net_minus_uncredited_deg": round(net - uncredited, 2),
                               "needed_deg": TOL["rotation_deg"],
                               "note": "only rotation that advanced while a tool bore on the flats above "
                                       f"{TOL['engaged_force_N']} N is credited. A screw spun by anything else, or "
                                       "by a tool that had already let go, does not count. The smaller of the "
                                       "credited sum and the net rotation less the uncredited part is judged, so "
                                       "degrees that were wound back do not count twice"}

    # the screw must not have been wound back the other way and re-loosened to pad the count
    worst_back = 0.0
    run = 0.0
    for a, b in zip(trace[:-1], trace[1:]):
        d = loosened(b) - loosened(a)
        run = min(0.0, run + d) if d < 0 else 0.0
        worst_back = min(worst_back, run)
    P["not_wound_back"] = {"ok": bool(-worst_back <= TOL["backdrive_deg"]),
                           "worst_reverse_run_deg": round(-worst_back, 2), "cap_deg": TOL["backdrive_deg"],
                           "note": "the longest unbroken run in the tightening direction. Small reversals are the "
                                   "seat's own stop and the tool re-indexing; a large one means the count was padded"}

    lf, lat, lraw = window_median_force(trace, "ledge")
    P["ledge_undamaged"] = {"ok": bool(lf <= TOL["ledge_force_N"]), "median_0p1s_max_N": round(lf, 2),
                            "cap_N": TOL["ledge_force_N"], "at": lat,
                            "raw_single_row_max_N_diagnostic_only": round(lraw, 2)}
    wf, wat, wraw = window_median_force(trace, "wall")
    P["wall_undamaged"] = {"ok": bool(wf <= TOL["wall_force_N"]), "median_0p1s_max_N": round(wf, 2),
                           "cap_N": TOL["wall_force_N"], "at": wat,
                           "raw_single_row_max_N_diagnostic_only": round(wraw, 2),
                           "note": "the channel's far side. It bounds how long the arm may be, so a solver that "
                                   "printed too long an arm leans on it while sweeping"}
    pf, pat, praw = window_median_force(trace, "plate")
    P["plate_undamaged"] = {"ok": bool(pf <= TOL["plate_force_N"]), "median_0p1s_max_N": round(pf, 2),
                            "cap_N": TOL["plate_force_N"], "at": pat,
                            "raw_single_row_max_N_diagnostic_only": round(praw, 2)}

    def touching(r):                              # a pair that is only near each other is listed with 0 N
        return [k for k, v in r.get("contacts", {}).items()
                if robot_on(k, "screw") and float(v.get("F", 0.0)) >= TOL["engaged_force_N"]]

    def angvel(r):
        return float(np.linalg.norm(r["parts"]["screw"]["angvel"]))

    P["released"] = {"ok": not touching(last), "tool_contacts": touching(last)}
    P["still"] = {"ok": bool(angvel(last) < TOL["still_ang_rps"]), "angvel_rps": round(angvel(last), 5)}

    tf = last["t"]
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    hold_ok = (win[-1]["t"] - win[0]["t"]) >= TOL["hold_s"] - 0.04
    bad = None
    for r in win:
        if touching(r) or angvel(r) >= TOL["still_ang_rps"] or loosened(r) < TOL["rotation_deg"]:
            hold_ok = False
            bad = {"t": r["t"], "contacts": touching(r), "loosened_deg": round(loosened(r), 2)}
            break
    P["held_released_and_still"] = {"ok": bool(hold_ok), "window_s": round(win[-1]["t"] - win[0]["t"], 3),
                                    "first_violation": bad}

    parts = audit.get("parts", {})
    jr = audit.get("joints_referencing_parts", [])
    undeclared = [j for j in jr if not j.get("declared")]
    sc = parts.get("screw", {})
    ok_body = bool(sc.get("rigid_body_enabled", True)) and not sc.get("kinematic", False)
    P["physics_integrity"] = {"ok": bool(ok_body and not undeclared
                                         and audit.get("pose_writes_to_parts_after_reset", 0) == 0),
                              "screw": sc, "undeclared_joints_on_parts": undeclared,
                              "pose_writes": audit.get("pose_writes_to_parts_after_reset", 0),
                              "note": "the thread is the one declared joint: a revolute joint with a friction "
                                      "torque and a stop at the seat, no axial travel"}

    ok = all(v["ok"] for v in P.values())
    return {"success": bool(ok), "predicates": P, "stages": stages_of(trace, spec, ok), "tolerances": TOL}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
