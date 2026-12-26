#!/usr/bin/env python3
"""Verifier of loosen-recessed-hex-bolt: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the bolt has turned by a net >= 360 deg in its loosening direction (counter-clockwise seen from above for a
right-hand thread, clockwise for a left-hand thread), unwrapped from the 30 Hz pose log, from the start of the episode to
its end AND the robot and its tool never pressed on the gearbox housing (block, boss, pocket wall and floor, rim, washer)
with more than 150 N (the push on it, N in the contact log, averaged over 1/30 s, as the median over any 0.1 s; while the
tool also touches the bolt, at most what the arm itself pushes with) AND, for
the last >= 1 s, nothing of the robot or its tool touches the bolt or the housing (a touch counts from 0.5 N) and the
bolt is still (angular speed < 0.1 rad/s) AND physics integrity (the bolt is dynamic with gravity; the only joint on it is the
declared thread joint).

Stages (in order, each a state of the world): tool on the bolt head (a tool touches the head below its top face, on its
flats), bolt turned a quarter turn (90 deg net in its loosening direction), bolt turned one full turn (360 deg), done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"rotation_deg": 360.0, "housing_force_N": 150.0, "force_window_s": 0.1, "touch_N": 0.5, "still_ang_rps": 0.10, "hold_s": 1.0,
       "quarter_turn_deg": 90.0, "on_head_below_top_mm": 1.0}
STAGES = ["tool on the bolt head", "bolt turned a quarter turn", "bolt turned one full turn", "done"]


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def robot_on(row, body):
    """The contact pairs of the robot or its tool with `body` in a row, by whole names: {pair: {"F", "N", "z"}}."""
    out = {}
    for k, v in row.get("contacts", {}).items():
        names = k.split("|")
        if body in names and any(n.startswith(("tool:", "robot:")) for n in names):
            out[k] = v
    return out


def arm_push(row):
    """The force (N) that the arm itself pushes with: its joint springs (gain x (commanded - measured angle), at most the
    joint's torque limit) taken to the hand through the arm's Jacobian (Franka Panda, Craig's convention)."""
    q, cmd = np.array(row["q"][:7]), np.array(row["q_cmd"][:7]); lim = np.array([87.0] * 4 + [12.0] * 3)
    tau = np.clip(np.array([4000.0] * 4 + [1800.0] * 3) * (cmd - q), -lim, lim)
    T, axes, orig = np.eye(4), [], []
    for a, d, al, th in zip((0, 0, 0, .0825, -.0825, 0, .088), (.333, 0, .316, 0, .384, 0, 0), (0, -1, 1, 1, -1, 1, 1), q):
        c, s = math.cos(th), math.sin(th); ca, sa = (1, 0) if al == 0 else (0, al)
        T = T @ np.array([[c, -s, 0, a], [s * ca, c * ca, -sa, -d * sa], [s * sa, c * sa, ca, d * ca], [0, 0, 0, 1]])
        axes.append(T[:3, 2]); orig.append(T[:3, 3])
    tip = T[:3, 3] + 0.107 * T[:3, 2]
    J = np.vstack([np.cross(axes, tip - np.array(orig)).T, np.array(axes).T])
    return float(np.linalg.norm(np.linalg.lstsq(J.T, tau, rcond=None)[0][:3]))


def loosening(trace, spec):
    """Net rotation in the loosening direction after each row (deg), unwrapped between consecutive 30 Hz samples."""
    sgn = -1.0 if spec["bolt"]["thread_hand"] == "left" else 1.0
    yaws = [sgn * yaw_deg(r["parts"]["bolt"]["quat_wxyz"]) for r in trace]
    acc, out = 0.0, [0.0]
    for a0, a1 in zip(yaws[:-1], yaws[1:]):
        acc += (a1 - a0 + 180.0) % 360.0 - 180.0
        out.append(acc)
    return out


def on_head(row, spec):
    top = spec["bolt"]["head_top_z"] - TOL["on_head_below_top_mm"] / 1000
    return any("tool:" in k and v["F"] >= TOL["touch_N"] and v["z"] < top for k, v in robot_on(row, "bolt").items())


def stages_of(trace, spec, rot, success):
    conds = [lambda i: on_head(trace[i], spec),
             lambda i: rot[i] >= TOL["quarter_turn_deg"],
             lambda i: rot[i] >= TOL["rotation_deg"]]
    out, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((trace[i]["t"] for i in range(len(trace)) if trace[i]["t"] >= t_prev and cond(i)), None) if t_prev is not None else None
        out.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    out.append({"name": "done", "ok": bool(success and t_prev is not None),
                "t": trace[-1]["t"] if success and t_prev is not None else None})
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    hand = spec["bolt"]["thread_hand"]

    # 1. net rotation in the loosening direction
    rot = loosening(trace, spec)
    tilts = [tilt_deg(r["parts"]["bolt"]["quat_wxyz"]) for r in trace]
    p_rot = {"ok": bool(rot[-1] >= TOL["rotation_deg"]), "net_rotation_deg": round(rot[-1], 2), "max_rotation_deg": round(max(rot), 2),
             "direction": ("clockwise seen from above (left-hand thread)" if hand == "left" else
                           "counter-clockwise seen from above (right-hand thread)"),
             "max_tilt_deg": round(max(tilts), 3)}

    # 2. housing force: per 1/30 s row, the push N of the robot and its tool on the housing, added over their pairs; the
    #    criterion is the median over every 0.1 s window (3 rows). N, not F: a socket jammed on the head reads a huge F.
    #    While the tool is also on the bolt, N counts at most as what the arm pushes with: a socket jammed on the seated
    #    head can read thousands of newtons that nobody pushes with. (A record made before platform 0.5.0 has no N and
    #    cannot be judged here.)
    fs, raw = [], 0.0
    for r in trace:
        on = robot_on(r, "housing"); k = max(on, key=lambda p: on[p]["N"], default=None)
        f = sum(v["N"] for v in on.values()); raw = max(raw, f)
        if f > 0 and any(v["F"] >= TOL["touch_N"] for v in robot_on(r, "bolt").values()):
            f = min(f, arm_push(r))
        fs.append((f, {"t": r["t"], "pair": k, "z": on[k]["z"]} if k else None))
    fmax, at = 0.0, None
    for i in range(len(fs) - 2):
        med = sorted(x[0] for x in fs[i:i + 3])[1]
        if med > fmax:
            fmax, at = med, fs[i + 1][1]
    p_force = {"ok": bool(fmax <= TOL["housing_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "at": at,
               "raw_single_row_max_N": round(raw, 2)}

    # 3-5. released, still, and both for the last >= 1 s
    def touching(r):
        return [k for b in ("bolt", "housing") for k, v in robot_on(r, b).items() if v["F"] >= TOL["touch_N"]]

    def angvel(r):
        return float(np.linalg.norm(r["parts"]["bolt"]["angvel"]))
    last = trace[-1]
    p_rel = {"ok": not touching(last), "tool_contacts": touching(last)}
    p_still = {"ok": bool(angvel(last) < TOL["still_ang_rps"]), "angvel_rps": round(angvel(last), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        if touching(r) or angvel(r) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "contacts": touching(r), "angvel_rps": round(angvel(r), 4)}
            break
    p_hold = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}

    # 6. physics integrity: the bolt is dynamic with gravity; the only joint on it is the declared thread joint
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    ok_parts = bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
    ok_joints = all(j.get("declared") and (j.get("kind") == "task_mechanism" or not j.get("enabled")) for j in joints)
    ok_thread = any(j.get("kind") == "task_mechanism" and j["path"].endswith("ThreadJoint") for j in joints)
    p_int = {"ok": bool(ok_parts and ok_joints and ok_thread), "parts": parts, "joints": joints}

    preds = {"bolt_loosened": p_rot, "pocket_undamaged": p_force, "released": p_rel, "still": p_still,
             "hold_1s_final": p_hold, "physics_integrity": p_int}
    success = all(p["ok"] for p in preds.values())
    return {"success": success, "predicates": preds, "stages": stages_of(trace, spec, rot, success), "tolerances": TOL,
            "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
