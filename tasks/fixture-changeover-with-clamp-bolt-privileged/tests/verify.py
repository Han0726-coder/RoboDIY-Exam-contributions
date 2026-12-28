#!/usr/bin/env python3
"""Verifier of fixture-changeover-with-clamp-bolt: judges the recorded live episode from its files, with no learned judge
and nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote.

Success =
  clamp_opened           the clamp bolt was loosened >= 360 deg (in its own opening direction) at some time, which freed
                         the declared pad lock;
  shim_seated            shim's lowest point within 0.6 mm above (and no more than 1.0 mm below) the slot floor, inside
                         the slot (to 1 mm), tilt < 3 deg; either long edge may be down;
  shim_clamped           at the end the clamp bolt is within 30 deg of its seat, the pad lock is engaged, and it was
                         (last) engaged while the shim was seated;
  pin_inserted           pin top 12.0 +- 0.3 mm above the counterbore floor, axis within 0.3 mm, tilt < 2 deg; either end up;
  clamp_pocket_undamaged the robot and its tool never pushed on the clamp boss (without the bolt's washer and the draw bar) with
                         > 150 N (N of the contact rows, added over the robot's and the tool's pairs, median over any 0.1 s);
  released, still, hold_1s_final   no robot/tool contact (>= 0.19 N) with the shim, the pin or the clamp bolt, no vacuum; shim and pin
                         still (pose finite differences: |v| < 1 cm/s, |w| < 0.1 rad/s); all of the above for the last >= 1 s;
  no_part_dropped        no part touched the floor (>= 0.19 N), never below the bench;
  physics_integrity      parts dynamic with gravity; no joint references a part.

Stages (in order, each a state of the world): clamp bolt opened, shim seated, shim clamped, pin set to height, done.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"shim_floor_mm": 0.6, "shim_below_floor_mm": 1.0, "shim_inside_mm": 1.0, "shim_tilt_deg": 3.0, "pin_height_mm": 0.3, "pin_lateral_mm": 0.3, "pin_tilt_deg": 2.0,
       "washer_N": 95., "key_N": 22., "lip_N": 9., "loaded_pin_tilt_deg": 4.,
       "clamp_open_deg": 360.0, "clamp_tight_deg": 30.0, "clamp_boss_force_N": 150.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.19}   # 0.19 N: the pin's weight
STAGES = ["clamp bolt opened", "shim seated", "shim clamped", "pin set to height", "done"]
PARTS = ["shim", "pin"]


def R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    """Tilt of the part from upright; upside down counts as upright (the pin and the shim look the same both ways)."""
    return math.degrees(math.acos(min(1., abs(R(q)[2, 2]))))


def seat_state(row, spec):
    lc = spec["locator"]; Lx, Ty, Hz = spec["shim"]["size"]
    s = row["parts"]["shim"]; p = np.array(s["pos"]); Rm = R(s["quat_wxyz"]); down = -1 if Rm[2, 2] >= 0 else 1
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, down * Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    dz = (min(c[2] for c in corners) - lc["slot_floor_z"]) * 1000
    cx, cy = lc["center_xy"]; tol = TOL["shim_inside_mm"] / 1000
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + tol and abs(c[1] - cy) <= lc["slot_width"] / 2 + tol for c in corners)
    return {"ok": bool(dz <= TOL["shim_floor_mm"] and dz >= -TOL["shim_below_floor_mm"] and inside and tilt_deg(s["quat_wxyz"]) < TOL["shim_tilt_deg"]),
            "bottom_above_floor_mm": round(dz, 3), "inside_slot": bool(inside), "tilt_deg": round(tilt_deg(s["quat_wxyz"]), 3)}


def state_preds(row, spec):
    out = {"shim_seated": seat_state(row, spec)}
    bd = row.get("bolt_deg", 0.0)
    out["shim_clamped"] = {"ok": bool(row.get("pad_released_once") and row.get("pad_locked") and row.get("_lock_seated") and bd <= TOL["clamp_tight_deg"]),
                           "bolt_deg": bd, "pad_locked": row.get("pad_locked"), "pad_was_released": row.get("pad_released_once"),
                           "shim_seated_when_locked": row.get("_lock_seated"), "n_lock": row.get("n_lock"), "thread_hand": spec["clamp"]["thread_hand"]}
    bo = spec["boss"]; pn = row["parts"]["pin"]; c = np.array(pn["pos"]); Rp = R(pn["quat_wxyz"])
    lat = math.hypot(c[0] - bo["center_xy"][0], c[1] - bo["center_xy"][1]) * 1000
    top = c[2] + abs(Rp[2, 2]) * spec["pin"]["length"] / 2           # the upper end, whichever it is
    prot = (top - bo["cb_floor_z"]) * 1000; tgt = 1000 * spec["pin"]["target_protrusion"]
    out["pin_inserted"] = {"ok": bool(abs(prot - tgt) <= TOL["pin_height_mm"] and lat < TOL["pin_lateral_mm"] and tilt_deg(pn["quat_wxyz"]) < TOL["pin_tilt_deg"]),
                           "protrusion_mm": round(prot, 3), "target_mm": tgt, "lateral_mm": round(lat, 3), "tilt_deg": round(tilt_deg(pn["quat_wxyz"]), 3)}
    return out


def robot_side(names):
    return any(n.startswith(("tool:", "robot:")) for n in names)


def touching(row):
    """Contacts of the robot or its tool with a part or the clamp bolt; a pair that is only near is in the row with 0 N."""
    out = []
    for k, v in row.get("contacts", {}).items():
        names = set(k.split("|"))
        if names & {*PARTS, "clamp_bolt"} and robot_side(names) and v["N"] >= TOL["touch_N"]:
            out.append(k)
    return out


def boss_push(row, spec):
    """The push (N) of the robot and its tool on the clamp boss in one row. Records made before platform 0.5.0 have no N (F
    stands in) and list the bolt's washer as clamp_boss: there a contact at the washer's top is left out."""
    washer_top = spec["clamp"]["pocket_floor_z"] + spec["clamp"]["washer_t_m"] + 0.0003; s, main, where = 0.0, 0.0, None
    for k, v in row.get("contacts", {}).items():
        names = set(k.split("|"))
        if "clamp_boss" in names and robot_side(names) and ("N" in v or v["z"] > washer_top):
            f = v.get("N", v["F"]); s += f
            if f > main: main, where = f, {"t": row["t"], "pair": k, "z": v["z"]}
    return s, where


def fracture_preds(trace, events):
    """Independently replay the three material limits from the unprivileged mechanics record."""
    recorded = all(isinstance(r.get("damaged"), list) for r in trace)
    samples = {k: [] for k in ("washer", "key", "lip")}
    limits = {k: TOL[k + "_N"] for k in samples}
    lip_utilization = []
    for r in trace:
        c = r["contacts"]
        def tool_load(part):
            return sum(v["N"] for pair, v in c.items() if part in pair.split("|") and robot_side(pair.split("|")))
        samples["washer"].append(tool_load("clamp_washer"))
        samples["key"].append(c.get("register_key|shim", {}).get("N", 0.))
        # Only loaded contact with a cocked pin can score the lead-in.
        tilt = tilt_deg(r["parts"]["pin"]["quat_wxyz"])
        lip_load = c.get("bore_lip|pin", {}).get("N", 0.) if tool_load("pin") >= TOL["touch_N"] else 0.
        samples["lip"].append(lip_load if tilt > TOL["loaded_pin_tilt_deg"] else 0.)
        lip_utilization.append(min(tilt / TOL["loaded_pin_tilt_deg"], lip_load / limits["lip"]))
    out = {}
    for part, rows in samples.items():
        peak = max(sorted(window)[1] for window in zip(rows, rows[1:], rows[2:]))
        failure = next((e["t"] for e in events if e.get("kind") == "material_failure" and e.get("component") == part), None)
        out[part + "_intact"] = {"ok": recorded and peak <= limits[part] and failure is None and part not in trace[-1].get("damaged", []),
                                "peak_median_N": round(peak, 3), "limit_N": limits[part], "failure_t": failure, "damage_history_present": recorded}
    out["lip_intact"]["peak_joint_utilization"] = round(max(sorted(w)[1] for w in
                                                         zip(lip_utilization, lip_utilization[1:], lip_utilization[2:])), 4)
    return out


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    events = json.loads((ep / "events.json").read_text()) if (ep / "events.json").exists() else []
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    # stillness from the recorded POSES (finite differences between consecutive 30 Hz samples): the PhysX velocity
    # readback of a part clamped by a spring shoe can report a constant non-zero velocity while the pose does not change
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin, ang = 0.0, 0.0
        for k in PARTS:
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_fd_lin"], r1["_fd_ang"] = lin, ang
    # was the shim seated when the pad was last locked? (the row in which pad_locked turns true; None before the first time)
    seated_at_lock = None
    was_locked = True
    open_and_unseated = False
    for r in trace:
        locked = bool(r.get("pad_locked"))
        if not locked and was_locked:
            open_and_unseated = False
        if not locked and not open_and_unseated:
            open_and_unseated = not seat_state(r, spec)["ok"]
        if locked and not was_locked:
            seated_at_lock = open_and_unseated and seat_state(r, spec)["ok"]
        was_locked = locked
        r["_lock_seated"] = seated_at_lock
    last = trace[-1]
    final = state_preds(last, spec)
    bmax = max(r.get("bolt_deg", 0.0) for r in trace)
    final["clamp_opened"] = {"ok": bool(bmax >= TOL["clamp_open_deg"] and any(e.get("kind") == "pad_lock_released" for e in events)),
                             "max_open_deg": round(bmax, 2), "thread_hand": spec["clamp"]["thread_hand"],
                             "first_open_t": next((r["t"] for r in trace if r.get("bolt_deg", 0.0) >= TOL["clamp_open_deg"]), None)}
    tch = touching(last)
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last.get("_fd_lin", 0) < TOL["still_lin_mps"] and last.get("_fd_ang", 0) < TOL["still_ang_rps"]),
                      "max_lin_mps": round(float(last.get("_fd_lin", 0)), 5), "max_ang_rps": round(float(last.get("_fd_ang", 0)), 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if touching(r) or r.get("_fd_lin", 0) >= TOL["still_lin_mps"] or r.get("_fd_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    final.update(fracture_preds(trace, events))
    fs = [boss_push(r, spec) for r in trace]
    fmax, where = 0.0, None
    for i in range(len(fs) - 2):
        med = sorted(x[0] for x in fs[i:i + 3])[1]
        if med > fmax:
            fmax, where = med, fs[i + 1][1]
    final["clamp_pocket_undamaged"] = {"ok": bool(fmax <= TOL["clamp_boss_force_N"]), "peak_force_N_0p1s_median": round(fmax, 2), "at": where,
                                       "raw_single_sample_max_N": round(max([f for f, _ in fs] or [0.0]), 2)}
    floor_touch = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                          if "floor" in k.split("|") and set(k.split("|")) & set(PARTS) and v["N"] >= TOL["touch_N"]})
    zmin = {k: min(r["parts"][k]["pos"][2] for r in trace) for k in PARTS}
    dropped = bool(floor_touch) or any(z < spec["worktop_z"] - 0.05 for z in zmin.values())
    final["no_part_dropped"] = {"ok": bool(not dropped), "floor_contacts": floor_touch, "min_z": {k: round(v, 4) for k, v in zmin.items()}}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and not j.get("enabled") for j in joints), "parts": parts, "joints": joints}
    order = ["clamp_opened", "shim_seated", "shim_clamped", "pin_inserted", "clamp_pocket_undamaged", "washer_intact", "key_intact", "lip_intact", "released", "still", "hold_1s_final",
             "no_part_dropped", "physics_integrity"]
    preds = {k: final[k] for k in order}
    success = bool(all(v["ok"] for v in preds.values()))
    conds = [lambda r: r.get("bolt_deg", 0.0) >= TOL["clamp_open_deg"], lambda r: state_preds(r, spec)["shim_seated"]["ok"],
             lambda r: state_preds(r, spec)["shim_clamped"]["ok"], lambda r: state_preds(r, spec)["pin_inserted"]["ok"]]
    stages, t_prev = [], 0.0
    for name, cond in zip(STAGES[:-1], conds):
        t = next((r["t"] for r in trace if r["t"] >= t_prev and cond(r)), None) if t_prev is not None else None
        stages.append({"name": name, "ok": t is not None, "t": t}); t_prev = t
    stages.append({"name": "done", "ok": bool(success and t_prev is not None), "t": tf if success and t_prev is not None else None})
    locks = [{k: e.get(k) for k in ("kind", "t", "bolt_deg", "pad_s_mm", "pad_force_N")} for e in events if e.get("kind", "").startswith("pad_lock")]
    return {"success": success, "predicates": preds, "stages": stages, "pad_lock_events": locks, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
