#!/usr/bin/env python3
"""Verifier of mount-the-slide-for-viewing: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote; everything is computed from the parts' poses, the contacts and
the scene's spec.

Success, at the end: the marked slide lies on the stage, sample up, under both clips, at the stop; one whole coverslip
lies on it inside the printed frame, the others are still in the magazine; the vial's cap is in the tray; the lid is back
on the dish and the four other slides stand in the rack. During the episode: the slide lay in the jig, no coverslip was
loaded with more than 4 N, nothing touched the objective, no part touched the floor. For the last >= 1 s all of it holds,
the robot touches no part and every part is still. Physics integrity: the parts dynamic with gravity, every joint declared.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"stop_gap_mm": 1.0, "along_mm": 3.0, "stage_mm": 0.5, "stage_tilt_deg": 2.0, "clip_N": 0.2, "cover_rest_mm": 0.3, "cover_tilt_deg": 1.5,
       "max_force_N": 4.0, "force_window_s": 0.1, "lid_xy_mm": 3.0, "lid_z_mm": 1.0, "lid_tilt_deg": 1.5, "neighbour_mm": 3.0,
       "neighbour_deg": 8.0, "jig_mm": 0.5, "jig_tilt_deg": 1.5, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0,
       "floor_contact_N": 0.5}
STAGES = ["lid off the dish", "slide in the jig", "cap in the tray", "coverslip on the slide", "slide on the stage",
          "slide under the clips at the stop", "lid back on the dish", "done"]
COVERS = ("cover_a", "cover_b", "cover_c", "cover_d")
NEIGHBOURS = ("slide_n1", "slide_n2", "slide_n3", "slide_n4")
STOP_Y = 0.014                                    # the stop's two pins stand this far on either side of the optical axis


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pose(row, n):
    s = row["parts"][n]
    return np.array(s["pos"], float), rot(s["quat_wxyz"])


def deg(c):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


def local(R, origin_xy, yaw_deg):
    """The point R (world) in a fixture's frame (x, y)."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg)); d = np.asarray(R[:2], float) - np.asarray(origin_xy, float)
    return float(c * d[0] + s * d[1]), float(-s * d[0] + c * d[1])


def force(row, a, b=None, robot=None):
    """The summed contact force on part a: from body b, or from (robot=True) / not from (False) the robot and its tool."""
    f = 0.0
    for k, v in row.get("contacts", {}).items():
        n = k.split("|")
        if a not in n:
            continue
        o = n[1] if n[0] == a else n[0]; is_robot = o.startswith("tool:") or o.startswith("robot:")
        if (b is not None and o == b) or (robot is not None and is_robot == robot):
            f += float(v["F"])
    return f


# ------------------------------------------------------------------------------------------ states of the world, per row
def lid_on(row, sp):
    p, R = pose(row, "dish_lid"); d = sp["dish"]
    xy = 1000 * math.hypot(p[0] - d["center_xy"][0], p[1] - d["center_xy"][1]); dz = 1000 * (p[2] - sp["lid"]["seat_z"]); t = deg(R[2, 2])
    return {"ok": bool(xy <= TOL["lid_xy_mm"] and abs(dz) <= TOL["lid_z_mm"] and t < TOL["lid_tilt_deg"]), "off_centre_mm": round(xy, 2),
            "above_seat_mm": round(dz, 2), "tilt_deg": round(t, 2)}


def lid_off(row, sp):
    p, _ = pose(row, "dish_lid"); d = sp["dish"]["center_xy"]
    return p[2] > sp["lid"]["seat_z"] + 0.015 or math.hypot(p[0] - d[0], p[1] - d[1]) > 0.05


def in_jig(row, sp):
    p, R = pose(row, "marked_slide"); g = sp["jig"]; x, y = local(p, g["center_xy"], g["yaw_deg"])
    return bool(abs(x) <= g["recess"][0] / 2 and abs(y) <= g["recess"][1] / 2 and abs(p[2] - g["floor_z"]) * 1000 <= TOL["jig_mm"]
                and deg(R[2, 2]) < TOL["jig_tilt_deg"])


def cap_in_tray(row, sp):
    p, R = pose(row, "oil_cap"); t = sp["tray"]; r, h = sp["cap"]["r"], sp["cap"]["height"]; c = p + R @ np.array([0, 0, h / 2])
    low = min(float((p + R @ np.array([r * math.cos(a), r * math.sin(a), z]))[2]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False) for z in (0.0, h))
    inside = abs(c[0] - t["center_xy"][0]) <= t["size"][0] / 2 and abs(c[1] - t["center_xy"][1]) <= t["size"][1] / 2
    return {"ok": bool(inside and low < t["rim_z"]), "inside": bool(inside), "lowest_above_floor_mm": round(1000 * (low - t["floor_z"]), 2)}


def cover_on(row, sp):
    """The coverslips that lie on the marked slide's sample face with all four corners inside the printed frame."""
    ps, Rs = pose(row, "marked_slide"); half = sp["slide"]["frame"] / 2; w = sp["coverslip"]["size"][0] / 2; good, info = [], {}
    for n in COVERS:
        p, R = pose(row, n); d = Rs.T @ (p - ps)
        if np.linalg.norm(d) > 0.05:
            continue
        M = Rs.T @ R; far = max(abs(float((d + M @ np.array([sx * w, sy * w, 0.0]))[i])) for sx in (-1, 1) for sy in (-1, 1) for i in (0, 1))
        dz, t = 1000 * (d[2] - sp["slide"]["size"][2]), deg(abs(M[2, 2]))
        if M[2, 2] < 0:                                     # upside down is as good: its other face is its underside
            dz -= 1000 * sp["coverslip"]["size"][2]
        info[n] = {"corner_to_frame_mm": round(1000 * (half - far), 2), "above_slide_mm": round(dz, 2), "tilt_deg": round(t, 2)}
        if far <= half and abs(dz) <= TOL["cover_rest_mm"] and t < TOL["cover_tilt_deg"]:
            good.append(n)
    return {"ok": len(good) == 1 and len(info) == 1, "coverslip": good, "on_or_near_the_slide": info}


def spare_covers(row, sp, used):
    m = sp["magazine"]; out = []
    for n in COVERS:
        if n in used:
            continue
        p, _ = pose(row, n)
        if math.hypot(p[0] - m["center_xy"][0], p[1] - m["center_xy"][1]) > 0.003 or not m["floor_z"] - 0.001 < p[2] < m["rim_z"]:
            out.append(n)
    return {"ok": not out and len(used) == 1, "out_of_the_magazine": out}


def on_stage(row, sp):
    p, R = pose(row, "marked_slide"); m = sp["microscope"]
    return bool(abs(p[2] - m["stage_top_z"]) * 1000 <= TOL["stage_mm"] and deg(R[2, 2]) < TOL["stage_tilt_deg"]
                and math.hypot(p[0] - m["axis_xy"][0], p[1] - m["axis_xy"][1]) < 0.06)


def mounted(row, sp):
    """Under both clips, its back long edge at both pins of the stop, its middle on the axis lengthwise, flat, sample up."""
    p, R = pose(row, "marked_slide"); m = sp["microscope"]; L, W = sp["slide"]["size"][:2]
    cs = [p + R @ np.array([sx * L / 2, sy * W / 2, 0.0]) for sx, sy in ((-1, 1), (1, 1), (-1, -1), (1, -1))]
    a, b = max((cs[:2], cs[2:]), key=lambda e: e[0][0] + e[1][0]); gaps = []
    for y in (m["axis_xy"][1] - STOP_Y, m["axis_xy"][1] + STOP_Y):
        u = (y - a[1]) / (b[1] - a[1]) if abs(b[1] - a[1]) > 1e-6 else 0.5
        gaps.append(1000 * (m["stop_x"] - float(a[0] + (b[0] - a[0]) * u)))
    fl, fr = force(row, "marked_slide", "clip_l"), force(row, "marked_slide", "clip_r"); along = 1000 * (p[1] - m["axis_xy"][1])
    return {"ok": bool(on_stage(row, sp) and max(abs(g) for g in gaps) <= TOL["stop_gap_mm"] and abs(along) <= TOL["along_mm"]
                       and min(fl, fr) > TOL["clip_N"]),
            "gap_to_the_stop_mm": [round(g, 2) for g in gaps], "lengthwise_mm": round(along, 2), "clips_N": [round(fl, 2), round(fr, 2)],
            "above_stage_mm": round(1000 * (p[2] - m["stage_top_z"]), 2), "tilt_deg": round(deg(R[2, 2]), 2)}


def neighbours(row, first):
    bad = {}
    for n in NEIGHBOURS:
        (p, R), (p0, R0) = pose(row, n), pose(first, n); d = 1000 * float(np.linalg.norm(p - p0)); t = deg((np.trace(R0.T @ R) - 1) / 2)
        if d > TOL["neighbour_mm"] or t > TOL["neighbour_deg"]:
            bad[n] = {"moved_mm": round(d, 1), "turned_deg": round(t, 1)}
    return {"ok": not bad, "moved": bad}


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    first, last = trace[0], trace[-1]; parts = list(last["parts"]); final = {}

    def state(row):
        c = cover_on(row, sp)
        return {"slide_at_the_stop": mounted(row, sp), "coverslip_in_the_frame": c, "spare_coverslips": spare_covers(row, sp, c["coverslip"]),
                "cap_in_the_tray": cap_in_tray(row, sp), "lid_on_the_dish": lid_on(row, sp), "neighbours_in_the_rack": neighbours(row, first)}
    final.update(state(last))
    t_jig = next((r["t"] for r in trace if in_jig(r, sp)), None)
    final["slide_was_in_the_jig"] = {"ok": t_jig is not None, "t": t_jig}
    n = max(1, int(round(TOL["force_window_s"] * 30))); peaks = {}
    for c in COVERS:                                                         # the load through the glass: from the robot, or from all else
        f = [max(force(r, c, robot=True), force(r, c, robot=False)) for r in trace]
        peaks[c] = round(max(float(np.median(f[i:i + n])) for i in range(len(f) - n + 1)), 2)
    final["coverslips_whole"] = {"ok": max(peaks.values()) <= TOL["max_force_N"], "peak_median_force_N": peaks}
    hits = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "objective" in k.split("|") and float(v["F"]) > 0.0})
    final["objective_untouched"] = {"ok": not hits, "contacts": hits}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k.split("|") and float(v["F"]) > TOL["floor_contact_N"]
                    and any(p in k.split("|") for p in parts)})
    final["nothing_dropped"] = {"ok": not floor, "contacts": floor}
    win = [r for r in trace if r["t"] >= last["t"] - TOL["hold_s"] - 1e-6]; bad = None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); touch = [p for p in parts if force(r1, p, robot=True) > 0.005]; moving = []
        for p in parts:
            a, b = r0["parts"][p], r1["parts"][p]
            w = 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt
            if np.linalg.norm(np.subtract(b["pos"], a["pos"])) / dt >= TOL["still_lin_mps"] or w >= TOL["still_ang_rps"]:
                moving.append(p)
        broken = [k for k, v in state(r1).items() if not v["ok"]]
        if touch or moving or broken or r1.get("attached") or r1.get("vacuum"):
            bad = {"t": r1["t"], "touched": touch, "moving": moving, "not_held": broken, "attached": r1.get("attached")}; break
    span = win[-1]["t"] - win[0]["t"]
    final["released_and_still_1s"] = {"ok": bool(bad is None and span >= TOL["hold_s"] - 0.04), "window_s": round(span, 3), "first_violation": bad}
    ap, joints = audit.get("parts", {}), audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(ap) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in ap.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    conds = [lambda r: lid_off(r, sp), lambda r: in_jig(r, sp), lambda r: cap_in_tray(r, sp)["ok"], lambda r: cover_on(r, sp)["ok"],
             lambda r: on_stage(r, sp), lambda r: mounted(r, sp)["ok"], lambda r: lid_on(r, sp)["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": last["t"] if success and t_prev is not None else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": last["t"]}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
