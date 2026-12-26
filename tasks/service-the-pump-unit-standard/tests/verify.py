#!/usr/bin/env python3
"""Verifier of service-the-pump-unit: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. The scene's extra state in every trace row: vent_deg, screw_deg
(loosening angles, whatever the thread hand), clamp, clamp_released_once, nut_loosened_deg, cap_free, lug_spread_mm,
ring_spread, old_fit, new_fit, hub_out_impulse_Ns (the vertical impulse the robot put on the new pulley's top face outside
its 18 mm hub radius since the last row), wrist_N (the net force the wrist sensor reads, mean over the row).

Success = at the end
  valve: the old gasket is in the scrap bin, the new one seated in its groove, the cover closed, both screws tight (after the
  clamp was released), the vent plug closed after having been opened a full turn (the load on the vent boss is measured, not judged);
  shaft: the guard cap and the old pulley lie on the mat, the circlip and the old key in the parts tray, the new key stands
  in its pocket, the new pulley sits on its seat with its slot over the key, never pressed outside its hub over 40 N;
  and for the last >= 1 s all of this holds, nothing of the robot touches a part or the vent plug, no vacuum holds one and
  every part is still; no part ever touched the floor; physics integrity.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"gasket_axis_mm": 0.4, "gasket_floor_mm": 0.4, "gasket_tilt_deg": 1.5, "cover_seat_mm": 0.4, "cover_axis_mm": 1.0, "cover_tilt_deg": 1.0,
       "cover_yaw_deg": 5.0, "screw_tight_deg": 30.0, "vent_open_deg": 360.0, "vent_tight_deg": 30.0,
       "mat_up_mm": 60.0, "tray_up_mm": 15.0, "key_up_mm": 1.5, "key_axis_mm": 1.5, "key_tilt_deg": 10.0,
       "seat_mm": 0.8, "axis_mm": 1.0, "tilt_deg": 2.0, "slot_yaw_deg": 15.0, "hub_out_N": 40.0, "window_s": 0.1,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["vent plug opened", "screws loosened", "cover off", "old gasket in the bin", "new gasket seated", "cover closed", "screws tight",
          "vent plug closed", "guard cap off", "circlip off the shaft", "old pulley off", "old key in the tray", "new key in",
          "new pulley seated", "done"]
PARTS = ("cover", "old_gasket", "new_gasket", "cap", "nut", "ring", "lug_l", "lug_r", "old_pulley", "old_key", "new_pulley", "new_key")
G_T, COVER_T = 0.0025, 0.008                  # gasket and cover thickness


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(row, name):
    """Position, rotation, tilt (deg) and yaw (deg) of a part."""
    p = row["parts"][name]; R = rot(p["quat_wxyz"])
    return np.array(p["pos"], float), R, math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2])))), math.degrees(math.atan2(R[1, 0], R[0, 0]))


# ---------------------------------------------------------------------------------------------------------- the valve
def valve_state(row, sp):
    v = sp["valve"]; C = np.array(v["center_xy"]); out = {}
    p, _, _, _ = pose(row, "old_gasket"); b = sp["bin"]; d = p[:2] - np.array(b["center_xy"])
    out["old_gasket_in_bin"] = {"ok": bool(abs(d[0]) <= b["inner"][0] / 2 and abs(d[1]) <= b["inner"][1] / 2 and p[2] < b["floor_z"] + b["wall_h"]),
                                "off_mm": np.round(1000 * d, 1).tolist(), "above_bin_floor_mm": round(1000 * (p[2] - b["floor_z"]), 1)}
    p, _, tl, _ = pose(row, "new_gasket"); tl = min(tl, 180.0 - tl); lat = 1000 * float(np.linalg.norm(p[:2] - C)); dz = 1000 * (p[2] - G_T / 2 - v["groove"]["floor_z"])
    out["new_gasket_seated"] = {"ok": bool(lat <= TOL["gasket_axis_mm"] and abs(dz) <= TOL["gasket_floor_mm"] and tl < TOL["gasket_tilt_deg"]),
                                "axis_mm": round(lat, 3), "above_groove_floor_mm": round(dz, 3), "tilt_deg": round(tl, 3)}
    p, _, tl, yaw = pose(row, "cover"); lat = 1000 * float(np.linalg.norm(p[:2] - C)); dz = 1000 * (p[2] - COVER_T / 2 - v["seat_z"])
    dy = abs((yaw - v["yaw_deg"] + 90.0) % 180.0 - 90.0)                # the cover is symmetric under a half turn
    out["cover_closed"] = {"ok": bool(lat <= TOL["cover_axis_mm"] and abs(dz) <= TOL["cover_seat_mm"] and tl < TOL["cover_tilt_deg"] and dy <= TOL["cover_yaw_deg"]),
                           "axis_mm": round(lat, 3), "above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}
    sd = row.get("screw_deg", [0.0, 0.0])
    out["screws_tight"] = {"ok": bool(row.get("clamp_released_once") and row.get("clamp") and all(a <= TOL["screw_tight_deg"] for a in sd)),
                           "screw_deg": sd, "clamp": row.get("clamp"), "clamp_was_released": row.get("clamp_released_once")}
    vd, vm = row.get("vent_deg", 0.0), row.get("vent_max_deg", 0.0)
    out["vent_closed"] = {"ok": bool(vm >= TOL["vent_open_deg"] and vd <= TOL["vent_tight_deg"]), "vent_deg": vd, "vent_max_deg": vm}
    return out


def cover_off(row, sp):
    """Off the valve: 60 mm from its axis sideways, or the cover's underside above the valve's top face."""
    p = np.array(row["parts"]["cover"]["pos"], float); v = sp["valve"]
    return bool(math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]) > 0.060 or p[2] - COVER_T / 2 > v["top_z"])


# ---------------------------------------------------------------------------------------------------------- the shaft
def middle(row, name, h):
    p, R, _, _ = pose(row, name)
    return p + R @ np.array([0.0, 0.0, h / 2])


def in_box(m, centre, size, z0, up_mm):
    """Is the point m over the rectangle and at most up_mm above z0?"""
    d = m[:2] - np.array(centre); up = 1000 * (m[2] - z0)
    return {"ok": bool(abs(d[0]) <= size[0] / 2 and abs(d[1]) <= size[1] / 2 and -2.0 <= up <= up_mm),
            "off_mm": np.round(1000 * d, 1).tolist(), "up_mm": round(up, 1)}


def on_mat(row, sp, name):
    h = sp["cap"]["h"] if name == "cap" else sp["pulley"]["h"]
    return in_box(middle(row, name, h), sp["mat"]["center_xy"], sp["mat"]["size"], sp["mat"]["top_z"], TOL["mat_up_mm"])


def in_tray(row, sp, name):
    h = 0.0012 if name == "ring" else sp["key"]["size"][2]
    return in_box(middle(row, name, h), sp["parts_tray"]["center_xy"], sp["parts_tray"]["inner"], sp["parts_tray"]["floor_z"], TOL["tray_up_mm"])


def key_in(row, sp):
    p, R, tl, _ = pose(row, "new_key"); k = sp["pocket"]
    if R[2, 2] < 0:                                                      # the key is the same upside down: its foot is then its other end
        p = p + R[:, 2] * sp["key"]["size"][2]; tl = 180.0 - tl
    up = 1000 * (p[2] - k["floor_z"]); off = 1000 * math.hypot(p[0] - k["center_xy"][0], p[1] - k["center_xy"][1])
    return {"ok": bool(abs(up) <= TOL["key_up_mm"] and off <= TOL["key_axis_mm"] and tl <= TOL["key_tilt_deg"]),
            "up_mm": round(up, 2), "off_mm": round(off, 2), "tilt_deg": round(tl, 2)}


def pulley_geom(row, sp, name="new_pulley"):
    p, _, tl, yaw = pose(row, name); s = sp["shaft"]
    return {"up_mm": round(1000 * (p[2] - s["seat_z"]), 3), "axis_mm": round(1000 * math.hypot(p[0] - s["center_xy"][0], p[1] - s["center_xy"][1]), 3),
            "tilt_deg": round(tl, 3), "slot_off_deg": round(abs((yaw - s["key_deg"] + 180.0) % 360.0 - 180.0), 2)}


def seated(row, sp):
    g = pulley_geom(row, sp)
    return {"ok": bool(abs(g["up_mm"]) <= TOL["seat_mm"] and g["axis_mm"] <= TOL["axis_mm"] and g["tilt_deg"] <= TOL["tilt_deg"]
                       and g["slot_off_deg"] <= TOL["slot_yaw_deg"]), **g}


def off_shaft(row, sp, name):
    """Clear of the shaft: 40 mm from its axis sideways, or its underside above the stud's end."""
    p = np.array(row["parts"][name]["pos"], float); s = sp["shaft"]
    return bool(math.hypot(p[0] - s["center_xy"][0], p[1] - s["center_xy"][1]) > 0.040 or p[2] > s["stud_top_z"])


def shaft_state(row, sp):
    return {"cap_on_mat": on_mat(row, sp, "cap"), "old_pulley_on_mat": on_mat(row, sp, "old_pulley"), "circlip_in_tray": in_tray(row, sp, "ring"),
            "old_key_in_tray": in_tray(row, sp, "old_key"), "new_key_in": key_in(row, sp), "new_pulley_seated": seated(row, sp)}


# -------------------------------------------------------------------------------------------------------- the episode
def final_state(row, sp):
    return {**valve_state(row, sp), **shaft_state(row, sp)}


def robot_on(row):
    """Contact pairs of the robot (or its tool) with a part or the vent plug that carry a force (> 5 mN)."""
    return [k for k, v in row.get("contacts", {}).items()
            if any(n in PARTS + ("vent_plug",) for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v.get("F", 1.0)) > 0.005]


def boss_load(trace):
    """The largest load of the robot on the vent boss as the median over any 0.1 s (3 rows). In each row the smaller of two
    numbers counts: the contact log's force (the sizes of all contact points' forces added up, the worst of 8 physics steps: a
    tight socket reads thousands of newtons) and the net force at the wrist."""
    f = [max([v["F"] for k, v in r.get("contacts", {}).items() if "vent_boss" in k.split("|") and ("tool:" in k or "robot:" in k)] or [0.0]) for r in trace]
    w = [float(r.get("wrist_N", 0.0)) for r in trace]; g = [min(a, b) for a, b in zip(f, w)]
    med = lambda x: [sorted(x[i:i + 3])[1] for i in range(len(x) - 2)]   # noqa: E731
    m = med(g); i = int(np.argmax(m))
    return {"max_N": round(m[i], 2), "at_t": trace[i + 1]["t"], "contact_N_then": round(f[i + 1], 2),
            "wrist_N_then": round(w[i + 1], 2), "contact_max_N": round(max(med(f)), 2), "wrist_max_N": round(max(med(w)), 2)}


def outside_hub_load(trace):
    """The load on the new pulley outside its hub: the mean over any 0.1 s (3 rows)."""
    imp = np.cumsum([0.0] + [float(r.get("hub_out_impulse_Ns", 0.0)) for r in trace]); n = 3
    dt = np.array([max(trace[i]["t"] - trace[max(i - n, 0)]["t"], n / 30) for i in range(len(trace))])
    load = np.array([imp[i + 1] - imp[max(i + 1 - n, 0)] for i in range(len(trace))]) / dt; i = int(np.argmax(load))
    return {"ok": bool(load[i] <= TOL["hub_out_N"]), "max_outside_hub_N": round(float(load[i]), 2), "at_t": trace[i]["t"]}


def released_and_still(trace, sp):
    """Over the last 1 s: every final condition holds, nothing of the robot on a part, no vacuum hold, every part still."""
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:                                       # speeds by finite differences of the logged poses
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt)
        tch = robot_on(r1); fs = [k for k, v in final_state(r1, sp).items() if not v["ok"]]; vac = bool(r1.get("vacuum") or r1.get("attached"))
        if tch or fs or vac or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "vacuum": vac, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    return {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    preds = final_state(trace[-1], sp)
    preds["pressed_on_hub_only"] = outside_hub_load(trace)
    preds["released_and_still_1s"] = released_and_still(trace, sp)
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if "floor" in k.split("|") and any(q in PARTS for q in k.split("|")) and float(v.get("F", 0.0)) > TOL["floor_contact_N"]})
    preds["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    v = lambda k: (lambda r: valve_state(r, sp)[k]["ok"])   # noqa: E731
    conds = [lambda r: r.get("vent_deg", 0.0) >= TOL["vent_open_deg"], lambda r: bool(r.get("clamp_released_once")), lambda r: cover_off(r, sp),
             v("old_gasket_in_bin"), v("new_gasket_seated"), v("cover_closed"), v("screws_tight"), v("vent_closed"),
             lambda r: off_shaft(r, sp, "cap"), lambda r: off_shaft(r, sp, "ring"), lambda r: off_shaft(r, sp, "old_pulley"),
             lambda r: in_tray(r, sp, "old_key")["ok"], lambda r: key_in(r, sp)["ok"], lambda r: seated(r, sp)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": trace[-1]["t"] if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": trace[-1]["t"],
            "measured": {"vent_boss_load": boss_load(trace)}}             # printed, not judged: a wedged socket reads over 1000 N


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
