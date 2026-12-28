#!/usr/bin/env python3
"""Grade the ordered mounting, battery and self-test operations from the live record."""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"floor_mm": 1.0, "tilt_deg": 5.0, "axis_mm": 1.5, "under_latch_mm": 0.5, "bay_end_mm": 0.5, "terminal_deg": 20.0,
       "latched_mm": 0.5, "cover_closed_mm": 2.0, "bin_inset_mm": 3.0, "still_lin_mps": 0.01, "hold_s": 1.0,
       "cover_open_mm": 50.0, "touch_N": 0.4,
       "loose_deg": 360.0, "home_deg": 1.2, "button_up_mm": 0.5, "test_hold_s": 3.0,
       "test_max_N": 15.0, "tight_min_Nm": 0.40, "strip_Nm": 0.80, "torque_hold_s": 0.20,
       "median_window_s": 0.10}
STAGES = ['screw loose', 'plate off', 'cover opened', 'old battery in the bin', 'new battery latched', 'cover closed', 'self-test passed', 'plate locked', 'screw tight', 'done']
DET = ("detector", "cover", "latch")


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def touching(row, part, least=TOL["touch_N"]):
    """What pushes on the part with at least `least` newtons (0: also what is only near it)."""
    out = set()
    for k, c in row.get("contacts", {}).items():
        a, _, b = k.partition("|")
        if part in (a, b) and c["N"] >= least:
            out.add(b if a == part else a)
    return out


class Frame:
    def __init__(self, spec):
        d = spec["detector"]; self.d = d
        self.o = np.array([d["xy"][0], d["xy"][1], d["z"]]); a = math.radians(d["yaw_deg"])
        self.ex = np.array([math.cos(a), math.sin(a), 0.0]); self.ey = np.array([-math.sin(a), math.cos(a), 0.0])

    def local(self, p):
        v = np.asarray(p, float) - self.o
        return float(v @ self.ex), float(v @ self.ey), float(v[2])


def travel(row, first, part, F):
    return float((np.asarray(row["parts"][part]["pos"], float) - np.asarray(first["parts"][part]["pos"], float)) @ F.ex)


def seated(row, spec, F):
    B = spec["battery"]; d = spec["detector"]; st = row["parts"]["battery_new"]
    x, y, z = F.local(st["pos"]); R = rot(st["quat_wxyz"])
    tl = math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))
    bx = R[:, 0]; ang = math.degrees(math.acos(max(-1.0, min(1.0, float(bx[:2] @ F.ex[:2]) / max(1e-9, math.hypot(bx[0], bx[1]))))))
    lo, hi = x - B["L"] / 2, x + B["L"] / 2
    lf = d["latch_face_x"] + TOL["under_latch_mm"] / 1000; e = d["bay_half_x"] + TOL["bay_end_mm"] / 1000
    under = hi >= lf if d["latch_side"] > 0 else lo <= -lf
    ok = (abs(z - d["bay_floor_z"]) <= TOL["floor_mm"] / 1000 and tl < TOL["tilt_deg"] and abs(y) <= TOL["axis_mm"] / 1000
          and under and lo >= -e and hi <= e and ang <= TOL["terminal_deg"])
    return ok, {"x_ends_mm": [round(1000 * lo, 2), round(1000 * hi, 2)], "axis_offset_mm": round(1000 * y, 2),
                "underside_above_bay_floor_mm": round(1000 * (z - d["bay_floor_z"]), 2), "tilt_deg": round(tl, 2),
                "terminal_axis_err_deg": round(ang, 1), "under_latch": bool(under)}


def in_bin(row, spec):
    G = spec["bin"]; b = row["parts"]["bin"]; o = row["parts"]["battery_old"]
    R = rot(b["quat_wxyz"]); v = np.asarray(o["pos"], float) - np.asarray(b["pos"], float)
    u, w = float(v @ R[:, 0]), float(v @ R[:, 1]); lim = G["half"] - TOL["bin_inset_mm"] / 1000
    c = touching(row, "battery_old")
    return abs(u) <= lim and abs(w) <= lim and c <= {"bin"} and "bin" in touching(row, "battery_old", 0.0), c


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    F = Frame(spec); first, last = trace[0], trace[-1]
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        for k in ("battery_new", "battery_old"):
            r1["_v_" + k] = float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt
    ok, info = seated(last, spec, F)
    preds = {"seated": dict(ok=bool(ok), latch_side=spec["detector"]["latch_side"], **info)}
    lt = travel(last, first, "latch", F)
    preds["latched"] = {"ok": abs(lt) <= TOL["latched_mm"] / 1000, "latch_travel_mm": round(1000 * lt, 2)}
    ct = travel(last, first, "cover", F)
    preds["cover_closed"] = {"ok": ct <= TOL["cover_closed_mm"] / 1000, "cover_travel_mm": round(1000 * ct, 2)}
    ok4, c4 = in_bin(last, spec)
    preds["old_in_bin"] = {"ok": bool(ok4), "touching": sorted(c4), "old_xy": np.round(last["parts"]["battery_old"]["pos"][:2], 4).tolist()}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        cn, co = touching(r, "battery_new"), touching(r, "battery_old")
        rob = sorted(n for n in cn | co if n.startswith(("robot:", "tool:")))
        if rob or not touching(r, "battery_new", 0.0) or not all(n in DET for n in cn) or r.get("_v_battery_new", 0.0) >= TOL["still_lin_mps"] or r.get("_v_battery_old", 0.0) >= TOL["still_lin_mps"]:
            hold_ok = False; bad = {"t": r["t"], "new_touching": sorted(cn), "robot_or_tool": rob,
                                    "v_new_mps": round(r.get("_v_battery_new", 0.0), 4), "v_old_mps": round(r.get("_v_battery_old", 0.0), 4)}
            break
    preds["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    fl = sorted({n for r in trace for k in ("battery_new", "battery_old") for n in touching(r, k) if n == "floor" or n.startswith("house:floor")})
    preds["never_dropped"] = {"ok": not fl, "floor_contacts": fl}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    loads = [r["test_N"] for r in trace]
    forces = [sorted(loads[i-2:i+1])[1] for i in range(2,len(loads))]
    torques = [r["seat_Nm"] for r in trace]
    seat_peaks = [sorted(torques[i-2:i+1])[1] for i in range(2,len(trace))
                  if trace[i]["screw_open_deg"] <= 1.2]
    preds["switch_intact"] = {"ok": not last["broken"] and max(forces)<=TOL["test_max_N"],
                              "max_median_N": round(max(forces),3)}
    for name,field,flag,limit,units in (
            ("retaining clip intact","clip_peel_N","clip_broken",5.,"N"),
            ("switch stem intact","stem_bend_Nm","broken",.016,"Nm")):
        values=[r[field] for r in trace]
        peak=max(sorted(values[i-2:i+1])[1] for i in range(2,len(values)))
        preds[name]={"ok":not last[flag] and peak<=limit,"max_median_"+units:round(peak,6)}
    preds["thread_intact"] = {"ok": not last["stripped"] and max(seat_peaks,default=0.)<=TOL["strip_Nm"],
                              "max_seat_median_Nm": round(max(seat_peaks,default=0.),3)}
    final_tool_contacts = sorted({name for k in ("plate","button","screw","test") for name in touching(last,k)
                                  if name.startswith(("tool:","robot:"))})
    press=[r["plate_press_N"] for r in trace]
    peak_press=max(sorted(press[i-2:i+1])[1] for i in range(2,len(press)))
    peak_tilt=max(r["plate_held_tilt_deg"] for r in trace)
    preds["plate intact"]={"ok": not last["plate_cracked"] and peak_press<=60. and peak_tilt<=3.,
                           "max_0p1s_median_N":round(peak_press,3),"peak_held_tilt_deg":round(peak_tilt,3)}
    preds["service_released"] = {"ok": not final_tool_contacts and last.get("attached") is None,
                                 "contacts": final_tool_contacts}
    preds["self_test"] = {"ok": bool(last["tested"]), "best_hold_s": round(max(r["test_hold_s"] for r in trace),3)}
    preds["plate_home"] = {"ok": bool(last["plate_mode"]=="home" and abs(last["plate_turn"])<=1.2
                                      and last["button_in_mm"]<.5 and last["parked"])}
    preds["screw_tight"] = {"ok": bool(last["tight"] and last["screw_open_deg"]<=1.2)}
    conds = [lambda r: r["screw_open_deg"]>=TOL["loose_deg"],
             lambda r: r["plate_mode"]=="off" and r["parked"],
             lambda r: travel(r,first,"cover",F)>=.050 and r["plate_mode"]=="off",
             lambda r: in_bin(r,spec)[0],
             lambda r: seated(r,spec,F)[0] and abs(travel(r,first,"latch",F))<=.0005,
             lambda r: abs(travel(r,first,"cover",F))<=.002,
             lambda r: r["tested"] and r["test_hold_s"]>=TOL["test_hold_s"],
             lambda r: r["plate_mode"]=="home" and abs(r["plate_turn"])<=1.2 and r["button_in_mm"]<.5,
             lambda r: r["tight"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    preds["service_order"] = {"ok": t_prev is not None}
    success = all(p["ok"] for p in preds.values())
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    return {"success": success, "predicates": preds, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
