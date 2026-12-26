#!/usr/bin/env python3
"""Verifier of swap-the-drone-motor: judges the recorded live episode from its files, with no learned judge and nothing the agent
wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on the
record the robot service wrote. The scene's extra state in every trace row (extra_state in scene.py): screw_deg, nut_deg (how far
each thread is loosened, whatever its hand), nut_on_thread, lid_deg, lid_shut, plug_clicked, tab_N, clamped, g_* (each part against
its seat), the impulses bell_impulse_Ns, blade_impulse_Ns of the robot since the last row and blade_lift_N, its largest push under the blades in one physics step. The poses themselves are judged here.

Success = the worn motor lies in the scrap bin; the new motor stands in its seat, the right way round; both screws are back at
their seat and hold it; the plug has clicked in; the lid is clipped shut; the propeller is on, the nut at its seat; nothing was
overloaded (bell and shaft, blades: the smaller of mean and median over any 0.1 s, so a knock of a single 1/30 s does not count; capacitors, arm); no part touched the floor; and for the last >= 1 s all of the places hold,
nothing of the robot touches a part and every part is still AND physics integrity.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"motor_seat_mm": 0.3, "motor_axis_mm": 0.5, "motor_tilt_deg": 1.0, "motor_yaw_deg": 5.0, "tight_deg": 30.0,
       "plug_in_mm": 1.0, "plug_out_mm": 10.0, "prop_seat_mm": 0.5, "prop_axis_mm": 1.0, "prop_tilt_deg": 1.5,
       "bell_N": 40.0, "blade_N": 5.0, "blade_lift_N": 10.0, "capacitor_N": 5.0, "arm_N": 150.0, "window_s": 0.1,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["propeller nut off", "propeller off", "plug out", "screws undone", "worn motor in the bin", "new motor seated", "screws tight",
          "plug clicked in", "lid shut", "propeller on", "nut tight", "done"]
PARTS = ("nut", "propeller", "plug", "worn_motor", "new_motor")
MOVING = PARTS + ("lid", "screw0", "screw1")               # what the robot must have let go of
COLLAR_UP = 0.0280                                         # the propeller's shoulder above the motor's foot


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def against(row, name, target, yaw_deg):
    """A part against its place: height, sideways (mm), tilt, yaw error (deg)."""
    p = row["parts"][name]; R = rot(p["quat_wxyz"]); d = 1000 * (np.array(p["pos"], float) - np.array(target, float))
    return {"up_mm": round(float(d[2]), 3), "off_mm": round(math.hypot(d[0], d[1]), 3), "tilt_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2])))), 3),
            "yaw_deg": round((math.degrees(math.atan2(R[1, 0], R[0, 0])) - yaw_deg + 180.0) % 360.0 - 180.0, 2)}


def in_bin(row, sp):
    b = sp["bin"]; p = row["parts"]["worn_motor"]; m = np.array(p["pos"]) + rot(p["quat_wxyz"]) @ np.array([0, 0, 0.013]); d = m[:2] - np.array(b["center_xy"])
    return {"ok": bool(abs(d[0]) <= b["inner"][0] / 2 and abs(d[1]) <= b["inner"][1] / 2 and m[2] < b["rim_z"]), "off_mm": np.round(1000 * d, 1).tolist(), "below_rim_mm": round(1000 * (b["rim_z"] - m[2]), 1)}


def motor_in(row, sp):
    a = sp["arm"]; g = against(row, "new_motor", (*a["axis_xy"], a["seat_z"]), a["yaw_deg"])
    return {"ok": bool(abs(g["up_mm"]) <= TOL["motor_seat_mm"] and g["off_mm"] <= TOL["motor_axis_mm"] and g["tilt_deg"] <= TOL["motor_tilt_deg"] and abs(g["yaw_deg"]) <= TOL["motor_yaw_deg"]), **g}


def screws_tight(row, sp):
    return {"ok": bool(all(v <= TOL["tight_deg"] for v in row["screw_deg"]) and row["clamped"] == "new_motor"), "screw_deg": row["screw_deg"], "clamp_holds": row["clamped"]}


def plug_in(row, sp):
    g = against(row, "plug", sp["plug"]["seat_xyz"], sp["plug"]["yaw_deg"])
    return {"ok": bool(row["plug_clicked"] and g["up_mm"] <= TOL["plug_in_mm"]), "clicked": row["plug_clicked"], **g}


def lid_shut(row, sp):
    return {"ok": bool(row["lid_shut"]), "open_deg": row["lid_deg"]}


def prop_on(row, sp):
    """On the shoulder of the new motor in its seat (its bore is D-shaped: it goes down only with its flat on the shaft's)."""
    a = sp["arm"]; g = against(row, "propeller", (*a["axis_xy"], a["seat_z"] + COLLAR_UP), 0.0); del g["yaw_deg"]
    return {"ok": bool(motor_in(row, sp)["ok"] and abs(g["up_mm"]) <= TOL["prop_seat_mm"] and g["off_mm"] <= TOL["prop_axis_mm"] and g["tilt_deg"] <= TOL["prop_tilt_deg"]), **g}


def nut_tight(row, sp):
    return {"ok": bool(row["nut_on_thread"] and row["nut_deg"] <= TOL["tight_deg"]), "on_thread": row["nut_on_thread"], "loosened_deg": row["nut_deg"]}


FINAL = {"worn_motor_in_bin": in_bin, "new_motor_seated": motor_in, "screws_tight": screws_tight, "plug_clicked_in": plug_in, "lid_shut": lid_shut, "propeller_on": prop_on, "nut_tight": nut_tight}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a part, the lid or a screw that carry a force (> 5 mN)."""
    return [k for k, v in row.get("contacts", {}).items() if any(n in MOVING for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v.get("F", 1.0)) > 0.005]


def peak_load(trace, key):
    """The largest force over any 0.1 s (3 rows), from the impulses recorded per row: the smaller of the mean and the median of the same rows, so that one row
    alone (a knock, a jump of the solver) does not count. Returns it, its time and the largest mean, which is only reported."""
    imp = [float(r.get(key, 0.0)) for r in trace]; t = [r["t"] for r in trace]; n = 3
    row = [0.0] + [imp[i] / max(t[i] - t[i - 1], 1 / 30) for i in range(1, len(trace))]
    mean = [sum(imp[i + 1 - n:i + 1]) / max(t[i] - t[i - n], n / 30) for i in range(n, len(trace))]
    f = [min(m, sorted(row[i + 1 - n:i + 1])[1]) for i, m in enumerate(mean, n)]; i = int(np.argmax(f))
    return round(float(f[i]), 2), t[i + n], round(float(max(mean)), 2)


def peak_median(trace, name, key="N"):
    """The largest median over any 0.1 s (3 rows) of the push of the robot and its tools on the static body `name`: N = the net force of a pair,
    averaged over the row's 1/30 s, added over its pairs with the robot. (key F: all contact points added up, the worst physics step; only reported.)"""
    f = [sum(float(v[key]) for k, v in r.get("contacts", {}).items() if name in k.split("|") and any(n.startswith(("tool:", "robot:")) for n in k.split("|"))) for r in trace]
    m = [sorted(f[i:i + 3])[1] for i in range(len(f) - 2)]; i = int(np.argmax(m))
    return round(m[i], 2), trace[i + 1]["t"]


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    last = trace[-1]; tf = last["t"]
    preds = {k: f(last, sp) for k, f in FINAL.items()}
    for name, key, lim in (("bell_and_shaft_not_loaded", "bell_impulse_Ns", "bell_N"), ("blades_not_loaded", "blade_impulse_Ns", "blade_N")):
        f, t, m = peak_load(trace, key); preds[name] = {"ok": bool(f <= TOL[lim] and key in last), "peak_N_0p1s": f, "at_t": t, "largest_mean_N": m}
    shoulder = sp["arm"]["seat_z"] + COLLAR_UP                # and never freed by a tug under its blades: until it has first been 1 mm up
    n = next((i for i, r in enumerate(trace) if 1000 * (r["parts"]["propeller"]["pos"][2] - shoulder) > 1.0), len(trace) - 1)
    lift = max(float(r["blade_lift_N"]) for r in trace[:n + 1]); p = preds["blades_not_loaded"]; p.update(ok=bool(p["ok"] and lift <= TOL["blade_lift_N"]), push_from_below_on_shaft_N=lift)
    for name, body, lim in (("capacitors_undamaged", "capacitor", "capacitor_N"), ("arm_undamaged", "arm", "arm_N")):
        f, t = peak_median(trace, body); preds[name] = {"ok": bool(f <= TOL[lim]), "peak_N_0p1s_median": f, "at_t": t, "contact_points_added_N": peak_median(trace, body, "F")[0]}
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:                                       # speeds by finite differences of the logged poses
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt)
        tch = robot_on(r1); fs = [k for k, f in FINAL.items() if not f(r1, sp)["ok"]]
        if tch or fs or r1.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "floor" in k.split("|") and any(q in PARTS for q in k.split("|")) and float(v.get("F", 0.0)) > TOL["floor_contact_N"]})
    preds["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    a = sp["arm"]; hub = a["seat_z"] + COLLAR_UP

    def prop_away(r):
        p = r["parts"]["propeller"]["pos"]; return math.hypot(p[0] - a["axis_xy"][0], p[1] - a["axis_xy"][1]) > 0.06 or p[2] > hub + 0.030
    ok = lambda name: lambda r: FINAL[name](r, sp)["ok"]   # noqa: E731
    conds = [lambda r: not r["nut_on_thread"], prop_away,
             lambda r: 1000 * (r["parts"]["plug"]["pos"][2] - sp["plug"]["seat_xyz"][2]) >= TOL["plug_out_mm"] or against(r, "plug", sp["plug"]["seat_xyz"], 0.0)["off_mm"] > 20.0,
             lambda r: r["clamped"] is None, ok("worn_motor_in_bin"), ok("new_motor_seated"), ok("screws_tight"), ok("plug_clicked_in"), ok("lid_shut"), ok("propeller_on"), ok("nut_tight")]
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
