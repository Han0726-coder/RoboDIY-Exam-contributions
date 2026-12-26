#!/usr/bin/env python3
"""Verifier of prepare-the-digestion-run: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success = the used (brown) stir bar lies in the wash tray AND the clean (white) one on the floor of the vessel's bore AND
the cap, unscrewed, lies in the green tray AND the open tube hangs upright in the vessel, its collar on the holder ring,
and was never tilted, let fall or pressed on the way AND the lid is back on its seat AND both screws are tight again after
having been loosened, each by a full turn or more with the lid on its seat AND the robot never pressed on the vessel with
more than 25 N AND all of this held for the last
>= 1 s with everything released and still AND nothing ever touched the floor AND physics integrity (parts dynamic with
gravity, every joint on a part declared). The numbers are in TOL, the same as in instruction.md.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bar_margin_mm": 2.0, "bar_floor_mm": 5.0, "cap_floor_mm": 4.0, "tube_axis_mm": 2.0, "tube_seat_mm": 1.0, "tube_tilt_deg": 3.0,
       "open_tilt_deg": 15.0, "tube_fall_mps": 0.05, "tube_press_N": 25.0, "vessel_force_N": 25.0,
       "lid_seat_mm": 0.4, "lid_axis_mm": 1.0, "lid_tilt_deg": 1.0, "lid_yaw_deg": 6.0, "screw_tight_deg": 30.0, "screw_turn_deg": 360.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.04, "floor_contact_N": 0.5}
STAGES = ["lid screws loosened", "used stir bar out of the vessel", "used stir bar in the wash tray", "clean stir bar in the vessel",
          "sample tube out of the rack", "cap unscrewed", "cap in the green tray", "open tube in the holder ring", "lid closed", "screws tight", "done"]
PARTS = ("old_bar", "clean_bar", "lid", "tube", "cap")
LID_T, COLLAR_Z, CAP_R, CAP_H = 0.008, 0.060, 0.0125, 0.020      # as in scene.py


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, R(q)[2, 2]))))


def yaw(q):
    return math.degrees(math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))


def in_tray(p, tray, margin=0.0):
    d = [abs(p[i] - tray["center_xy"][i]) for i in (0, 1)]
    return all(d[i] <= tray["inner"][i] / 2 - margin for i in (0, 1)) and tray["floor_z"] - 0.001 <= p[2] <= tray["floor_z"] + tray["wall_h"]


def used_bar(row, spec):
    p = row["parts"]["old_bar"]["pos"]; t = spec["wash_tray"]
    return {"ok": bool(in_tray(p, t, TOL["bar_margin_mm"] / 1000)), "offset_mm": [round(1000 * (p[i] - t["center_xy"][i]), 1) for i in (0, 1)], "above_floor_mm": round(1000 * (p[2] - t["floor_z"]), 2)}


def clean_bar(row, spec):
    p = row["parts"]["clean_bar"]["pos"]; v = spec["vessel"]
    rad = math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]); dz = 1000 * (p[2] - v["floor_z"])
    return {"ok": bool(rad <= v["bore_d"] / 2 and 0.0 <= dz <= TOL["bar_floor_mm"]), "off_axis_mm": round(1000 * rad, 2), "centre_above_floor_mm": round(dz, 2)}


def cap_in_tray(row, spec):
    c = row["parts"]["cap"]; p = np.array(c["pos"]); ax = R(c["quat_wxyz"])[:, 2]; t = spec["cap_tray"]; mid = p + ax * CAP_H / 2
    low = min(p[2], p[2] + CAP_H * ax[2]) - CAP_R * math.sqrt(max(0.0, 1 - ax[2] ** 2))         # its lowest point, lying any way
    inside = all(abs(mid[i] - t["center_xy"][i]) <= t["inner"][i] / 2 for i in (0, 1))
    return {"ok": bool(not row["cap_thread"] and inside and abs(low - t["floor_z"]) <= TOL["cap_floor_mm"] / 1000), "unscrewed": not row["cap_thread"],
            "offset_mm": [round(1000 * (mid[i] - t["center_xy"][i]), 1) for i in (0, 1)], "lowest_above_floor_mm": round(1000 * (low - t["floor_z"]), 2)}


def tube_seated(row, spec):
    t = row["parts"]["tube"]; v = spec["vessel"]; c = np.array(t["pos"]) + R(t["quat_wxyz"])[:, 2] * COLLAR_Z
    lat = 1000 * math.hypot(c[0] - v["center_xy"][0], c[1] - v["center_xy"][1]); dz = 1000 * (c[2] - v["ring_z"]); tl = tilt(t["quat_wxyz"])
    return {"ok": bool(not row["cap_thread"] and lat <= TOL["tube_axis_mm"] and abs(dz) <= TOL["tube_seat_mm"] and tl < TOL["tube_tilt_deg"]),
            "axis_offset_mm": round(lat, 3), "collar_above_ring_mm": round(dz, 3), "tilt_deg": round(tl, 3)}


def lid_closed(row, spec):
    cv = spec["lid"]; hx, hy = spec["vessel"]["center_xy"]; c = row["parts"]["lid"]; p = c["pos"]
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000; dz = (p[2] - LID_T / 2 - cv["seat_z"]) * 1000; tl = tilt(c["quat_wxyz"])
    dy = abs((yaw(c["quat_wxyz"]) - cv["yaw_deg"] + 180.0) % 360.0 - 180.0); dy = min(dy, 180.0 - dy)
    return {"ok": bool(lat <= TOL["lid_axis_mm"] and abs(dz) <= TOL["lid_seat_mm"] and tl < TOL["lid_tilt_deg"] and dy <= TOL["lid_yaw_deg"]),
            "axis_offset_mm": round(lat, 3), "bottom_above_seat_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dy, 2)}


def screws_tight(row, spec):
    sd = row["screw_deg"]
    return {"ok": bool(row["clamp_released_once"] and row["clamp"] and all(a <= TOL["screw_tight_deg"] for a in sd) and min(row["_tightened"]) >= TOL["screw_turn_deg"]),
            "screw_deg": sd, "screw_max_deg": row["screw_max_deg"], "tightened_with_lid_on_deg": row["_tightened"],
            "clamp_engaged": row["clamp"], "clamp_was_released": row["clamp_released_once"]}


def count_tightening(trace, spec):
    """row["_tightened"]: how far each screw has been turned the tightening way since the lid came back onto its seat."""
    top = [-1e9, -1e9]
    for r in trace:
        c = lid_closed(r, spec)
        if c["bottom_above_seat_mm"] > 3.0 or c["axis_offset_mm"] > 3.0: top = [-1e9, -1e9]      # the lid is out of its recess
        elif c["ok"]: top = [max(t, a) for t, a in zip(top, r["screw_deg"])]
        r["_tightened"] = [round(max(0.0, t - a), 1) for t, a in zip(top, r["screw_deg"])]


STATE = {"used_bar_in_wash_tray": used_bar, "clean_bar_in_vessel": clean_bar, "cap_in_green_tray": cap_in_tray, "tube_in_holder_ring": tube_seated,
         "lid_closed": lid_closed, "screws_tight": screws_tight}


def median_peak(f):
    """The largest median over any 0.1 s window (3 rows of the 30 Hz log) and its row."""
    m = [sorted(f[i:i + 3])[1] for i in range(len(f) - 2)] or [0.0]
    i = int(np.argmax(m)); return m[i], i + 1


def push(row, a, b):
    """The push (N: the vector sum, averaged over the row's 1/30 s) on body b of all bodies for which a(name) holds, added over
    the pairs. A record from before platform 0.5.0 has only F, which is never smaller."""
    return sum(v.get("N", v["F"]) for k, v in row.get("contacts", {}).items() for x, y in [k.split("|", 1)] if (a(x) and y == b) or (a(y) and x == b))


def robot(name):
    return name.startswith(("tool:", "robot:"))


def touching(row):
    """The parts that the robot or its tool touches (F, so that a squeeze between the jaws counts too)."""
    return [k for k, v in row.get("contacts", {}).items() for x, y in [k.split("|", 1)] if ((x in PARTS and robot(y)) or (y in PARTS and robot(x))) and v["F"] >= TOL["touch_N"]]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}}, "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    v = spec["vessel"]; vx, vy = v["center_xy"]; fall, fall_t, tl_max, tl_t = 0.0, None, 0.0, None
    count_tightening(trace, spec)
    inside = [r["parts"]["tube"]["pos"][2] < v["top_z"] and math.hypot(r["parts"]["tube"]["pos"][0] - vx, r["parts"]["tube"]["pos"][1] - vy) < 0.015 for r in trace]      # its foot is inside the vessel
    for i in range(3, len(trace)):                                     # its descent, averaged over 0.1 s (3 rows)
        a, b = trace[i - 3], trace[i]; down = (a["parts"]["tube"]["pos"][2] - b["parts"]["tube"]["pos"][2]) / max(b["t"] - a["t"], 1e-6)
        if all(inside[i - 3:i + 1]) and down > fall: fall, fall_t = down, b["t"]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.subtract(b["pos"], a["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
        b = r1["parts"]["tube"]
        if not r1["cap_thread"] and tilt(b["quat_wxyz"]) > tl_max: tl_max, tl_t = tilt(b["quat_wxyz"]), r1["t"]
    last = trace[-1]; final = {k: f(last, spec) for k, f in STATE.items()}
    press, i = median_peak([push(r, lambda n: n == "tube", "vessel") for r in trace])
    final["tube_handled_gently"] = {"ok": bool(tl_max <= TOL["open_tilt_deg"] and fall <= TOL["tube_fall_mps"] and press <= TOL["tube_press_N"]), "largest_tilt_once_open_deg": round(tl_max, 2), "tilt_at_t": tl_t,
                                    "fastest_descent_in_vessel_mps": round(fall, 4), "descent_at_t": fall_t, "peak_press_on_vessel_N": round(press, 2), "press_at_t": trace[i]["t"]}
    raw = [push(r, robot, "vessel") for r in trace]; fmax, i = median_peak(raw)
    final["vessel_intact"] = {"ok": bool(fmax <= TOL["vessel_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "raw_max_N": round(max(raw), 2), "at_t": trace[i]["t"]}
    tch = touching(last)
    final["released"] = {"ok": bool(not tch and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last["_lin"] < TOL["still_lin_mps"] and last["_ang"] < TOL["still_ang_rps"]), "lin_mps": round(last["_lin"], 5), "ang_rps": round(last["_ang"], 5)}
    tf = last["t"]; win = [r for r in trace[1:] if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        failed = [k for k, f in STATE.items() if not f(r, spec)["ok"]]
        if failed or touching(r) or r.get("attached") or r["_lin"] >= TOL["still_lin_mps"] or r["_ang"] >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "failed": failed, "contacts": touching(r), "lin": round(r["_lin"], 4), "ang": round(r["_ang"], 4)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, c in r.get("contacts", {}).items() if "floor" in k.split("|") and any(x in PARTS for x in k.split("|")) and c["F"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor and min(r["parts"][k]["pos"][2] for r in trace for k in PARTS) > spec["worktop_z"] - 0.02), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not p["kinematic"] and not p["gravity_disabled"] and p.get("rigid_body_enabled", True) for p in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in final.values()))
    well = spec["rack"]["tube_xy"]
    away = lambda r, k, xy, d: math.hypot(r["parts"][k]["pos"][0] - xy[0], r["parts"][k]["pos"][1] - xy[1]) > d
    conds = [lambda r: r["clamp_released_once"], lambda r: r["parts"]["old_bar"]["pos"][2] > v["top_z"] or away(r, "old_bar", v["center_xy"], v["od"] / 2),
             lambda r: used_bar(r, spec)["ok"], lambda r: clean_bar(r, spec)["ok"], lambda r: away(r, "tube", well, 0.030), lambda r: not r["cap_thread"],
             lambda r: cap_in_tray(r, spec)["ok"], lambda r: tube_seated(r, spec)["ok"], lambda r: lid_closed(r, spec)["ok"], lambda r: screws_tight(r, spec)["ok"]]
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
