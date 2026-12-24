#!/usr/bin/env python3
"""Verifier of change-over-the-drill-jig: judges the recorded live episode from its files, with no learned judge and nothing
the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success =
  clamp_opened           the clamp bolt was loosened >= 360 deg (in its own opening direction) at some time: the declared
                         clamp let go of the slot's pad and of the bushing;
  worn_bushing_in_bin    the worn bushing lies in the scrap bin (its centre inside the walls, below the rim);
  new_bushing_seated     the new bushing's underside within 0.3 mm of the bore's shoulder, axis within 0.5 mm, tilt < 1.5 deg;
  shim_seated            the shim's lowest point at most 0.6 mm above (1.0 mm below) the slot floor, inside the slot, tilt < 3 deg;
  clamp_closed           at the end the clamp bolt is within 30 deg of its seat, and the clamp last closed while the shim
                         and the new bushing were both seated;
  pin_set                pin top 12.0 +- 0.3 mm above the counterbore floor, axis within 0.3 mm, tilt < 2 deg;
  clamp_pocket_undamaged the robot/tool never pressed on the clamp boss with > 300 N (median over any 0.1 s window);
  released, still, hold_1s_final   no robot/tool contact with a part or the clamp bolt, no vacuum; every part still
                         (|v| < 1 cm/s, |w| < 0.1 rad/s); all of the above for the last >= 1 s;
  nothing_dropped        no part touched the floor (> 0.5 N), none below the bench;
  physics_integrity      parts dynamic with gravity; every joint on a part declared.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"clamp_open_deg": 360.0, "clamp_tight_deg": 30.0, "bushing_seat_mm": 0.3, "bushing_axis_mm": 0.5, "bushing_tilt_deg": 1.5,
       "shim_floor_mm": 0.6, "shim_below_floor_mm": 1.0, "shim_tilt_deg": 3.0, "pin_height_mm": 0.3, "pin_lateral_mm": 0.3, "pin_tilt_deg": 2.0,
       "clamp_boss_force_N": 300.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["clamp bolt opened", "worn bushing in the scrap bin", "new bushing seated", "shim seated", "clamp closed", "pin set to height", "done"]
PARTS = ["worn_bushing", "new_bushing", "shim", "pin"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(Rm):
    return math.degrees(math.acos(max(-1., min(1., Rm[2, 2]))))


def pose(row, k):
    p = row["parts"][k]
    return np.array(p["pos"], float), R(p["quat_wxyz"])


def worn_in_bin(row, spec):
    b = spec["bin"]; p, Rm = pose(row, "worn_bushing"); c = p + Rm @ np.array([0, 0, spec["bushing"]["length"] / 2])
    a = math.radians(b["yaw_deg"]); dx, dy = c[0] - b["center_xy"][0], c[1] - b["center_xy"][1]
    lx, ly = math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy
    inside = abs(lx) <= b["size"][0] / 2 - b["wall"] and abs(ly) <= b["size"][1] / 2 - b["wall"]
    h = c[2] - b["floor_z"]
    return {"ok": bool(inside and -0.002 <= h <= b["size"][2] - 0.004), "from_bin_centre_mm": [round(1000 * lx, 1), round(1000 * ly, 1)], "above_bin_floor_mm": round(1000 * h, 1)}


def bushing_seated(row, spec):
    bb = spec["bushing_boss"]; p, Rm = pose(row, "new_bushing")
    dz = 1000 * (p[2] - bb["shoulder_z"]); lat = 1000 * math.hypot(p[0] - bb["center_xy"][0], p[1] - bb["center_xy"][1]); tl = tilt_deg(Rm)
    return {"ok": bool(abs(dz) <= TOL["bushing_seat_mm"] and lat <= TOL["bushing_axis_mm"] and tl < TOL["bushing_tilt_deg"]),
            "above_shoulder_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tl, 3)}


def shim_seated(row, spec):
    lc = spec["locator"]; Lx, Ty, Hz = spec["shim"]["size"]; p, Rm = pose(row, "shim"); cx, cy = lc["center_xy"]
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, -Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    dz = (min(c[2] for c in corners) - lc["slot_floor_z"]) * 1000; tl = tilt_deg(Rm)
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + 1e-4 and abs(c[1] - cy) <= lc["slot_width"] / 2 + 3e-4 for c in corners)
    return {"ok": bool(-TOL["shim_below_floor_mm"] <= dz <= TOL["shim_floor_mm"] and inside and tl < TOL["shim_tilt_deg"]),
            "bottom_above_floor_mm": round(dz, 3), "inside_slot": bool(inside), "tilt_deg": round(tl, 3)}


def clamp_closed(row, spec):
    bd = row.get("bolt_deg", 0.0)
    return {"ok": bool(row.get("clamp_opened_once") and row.get("clamp_closed") and row.get("lock_shim_seated") and row.get("lock_bushing_seated") and bd <= TOL["clamp_tight_deg"]),
            "bolt_deg": bd, "closed": row.get("clamp_closed"), "was_opened": row.get("clamp_opened_once"), "shim_seated_when_closed": row.get("lock_shim_seated"),
            "bushing_seated_when_closed": row.get("lock_bushing_seated"), "n_closed": row.get("n_lock")}


def pin_set(row, spec):
    bo = spec["boss"]; c, Rm = pose(row, "pin"); tgt = 1000 * spec["pin"]["target_protrusion"]; tl = tilt_deg(Rm)
    lat = math.hypot(c[0] - bo["center_xy"][0], c[1] - bo["center_xy"][1]) * 1000
    prot = ((c + Rm @ np.array([0, 0, spec["pin"]["length"] / 2]))[2] - bo["cb_floor_z"]) * 1000
    return {"ok": bool(abs(prot - tgt) <= TOL["pin_height_mm"] and lat < TOL["pin_lateral_mm"] and tl < TOL["pin_tilt_deg"]),
            "protrusion_mm": round(prot, 3), "target_mm": tgt, "lateral_mm": round(lat, 3), "tilt_deg": round(tl, 3)}


STATE = {"worn_bushing_in_bin": worn_in_bin, "new_bushing_seated": bushing_seated, "shim_seated": shim_seated, "clamp_closed": clamp_closed, "pin_set": pin_set}


def touching(row):
    """Contact pairs of the robot (or its tool) with a part or the clamp bolt."""
    return [k for k in row.get("contacts", {}) if set(k.split("|")) & set(PARTS + ["clamp_bolt"]) and ("tool:" in k or "robot:" in k)]


def moving(row):
    return row.get("_lin", 0.0) >= TOL["still_lin_mps"] or row.get("_ang", 0.0) >= TOL["still_ang_rps"]


def boss_force(trace):
    """Largest 0.1 s median (3 rows of the 30 Hz log) of the robot's force on the clamp boss, and where."""
    fs = [max([(v["F"], r["t"], k) for k, v in r.get("contacts", {}).items() if "clamp_boss" in k.split("|") and ("tool:" in k or "robot:" in k)] or [(0.0, r["t"], None)]) for r in trace]
    med = [sorted(fs[i:i + 3])[1] for i in range(len(fs) - 2)]
    return max(med), max(fs)[0]


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    # stillness from the recorded poses: the PhysX velocity readback of a part held by a spring shoe can report a
    # constant non-zero velocity while the pose does not change
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1) / float(np.linalg.norm(q0) * np.linalg.norm(q1))))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    last = trace[-1]; preds = {}
    bmax = max(r.get("bolt_deg", 0.0) for r in trace)
    preds["clamp_opened"] = {"ok": bool(bmax >= TOL["clamp_open_deg"] and last.get("clamp_opened_once")), "max_open_deg": round(bmax, 2), "thread_hand": spec["clamp"]["thread_hand"]}
    preds.update({k: f(last, spec) for k, f in STATE.items()})
    f, raw = boss_force(trace)
    preds["clamp_pocket_undamaged"] = {"ok": bool(f[0] <= TOL["clamp_boss_force_N"]), "peak_force_N_0p1s_median": round(f[0], 2), "at": list(f[1:]), "single_row_max_N": round(raw, 2)}
    tch = touching(last)
    preds["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    preds["still"] = {"ok": not moving(last), "lin_mps": round(last.get("_lin", 0.0), 5), "ang_rps": round(last.get("_ang", 0.0), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; bad = None
    for r in win:
        failed = [k for k, fn in STATE.items() if not fn(r, spec)["ok"]]
        if failed or touching(r) or moving(r):
            bad = {"t": r["t"], "failed": failed, "contacts": touching(r), "lin_mps": round(r.get("_lin", 0.0), 4), "ang_rps": round(r.get("_ang", 0.0), 4)}; break
    preds["hold_1s_final"] = {"ok": bool(bad is None and span >= TOL["hold_s"] - 0.04), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k.split("|") and set(k.split("|")) & set(PARTS) and v["F"] > TOL["floor_contact_N"]})
    zmin = {k: round(min(r["parts"][k]["pos"][2] for r in trace), 4) for k in PARTS}
    preds["nothing_dropped"] = {"ok": bool(not floor and min(zmin.values()) > spec["worktop_z"] - 0.05), "floor_contacts": floor, "min_z": zmin}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(v["ok"] for v in preds.values()))
    conds = [lambda r: r.get("bolt_deg", 0.0) >= TOL["clamp_open_deg"]] + [lambda r, fn=fn: fn(r, spec)["ok"] for fn in (worn_in_bin, bushing_seated, shim_seated, clamp_closed, pin_set)]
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
