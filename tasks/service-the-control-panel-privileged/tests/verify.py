#!/usr/bin/env python3
"""Verifier of service-the-control-panel: judges the recorded live episode from its files, with no learned judge and
nothing the agent wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls
verify(record_dir) on the record the robot service wrote. Besides poses and contacts it reads the scene's extra state in
every trace row: screw_deg (0 at the seat, loosening positive), clamp (the screws hold the lid), lid_opened (latched: both
screws were backed out), switches and knob_mm, new_cell (mm from the holder's axis, tilt, mm above the board),
pad_lift_mm (the cell clip's pad), plug (mm deep, mm off the axis, tilt), started (latched: the controller has started).

Success = at the end the blown fuse is in the scrap bin, the spare of its rating is seated in its socket, the old cell is
in the red tray, the new cell is seated under the clip, the four switches are at the label's setting, the connector is in
its socket, the lid is on its seat and both screws are tight again AND the controller was started (the reset button held in
for 3 s while fuse, new cell, address and connector were right) AND neither a cell (squeezed or pressed), a switch knob nor
the button was ever pressed too hard AND, for the last >= 1 s, all of this holds, nothing of the robot or its tool touches a part, a screw, a
switch or the button, no vacuum hold, and every part is still AND no part ever touched the floor AND physics integrity.

usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"bin_floor_mm": 6.0, "fuse_axis_mm": 1.0, "fuse_height_mm": 0.8, "fuse_tilt_deg": 3.0, "fuse_yaw_deg": 5.0,
       "cell_axis_mm": 1.0, "cell_tilt_deg": 5.0, "cell_height_mm": 0.5, "pad_mm": 0.1, "knob_end_mm": 0.8, "travel_mm": 4.0,
       "plug_depth_mm": 8.0, "plug_axis_mm": 1.0, "plug_tilt_deg": 3.0, "lid_height_mm": 0.5, "lid_axis_mm": 2.5, "lid_tilt_deg": 1.0,
       "lid_yaw_deg": 2.0, "lid_off_mm": 100.0, "screw_tight_deg": 30.0, "cell_force_N": 30.0, "switch_force_N": 20.0, "button_force_N": 5.0, "test_leaf_N": 2.0, "insert_torque_Nm": 1.2,
       "pin_force_N": 12., "old_fuse_tilt_deg": 5., "spare_head_N": 45., "seat_force_N": [15., 25.],
       "force_window_s": 0.1, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.08}   # a cell weighs 0.1 N
STAGES = ["screws loosened", "lid off", "blown fuse in the bin", "new fuse seated", "old cell in the tray", "new cell seated", "address set",
          "connector in", "controller started", "lid closed", "screws tight", "done"]
HEAD, BLADE = (0.0051, 0.0191, 0.0120), (0.0040, 0.0150, 0.0065)
CELL_T = 0.0032
SWITCHES = tuple(f"switch{k}" for k in range(1, 5))


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(rot(q)[2, 2])))))


def yaw_off(q, yaw):
    """The yaw's distance from `yaw` (deg), the part being the same after a half turn."""
    R = rot(q)
    return abs((math.degrees(math.atan2(R[1, 0], R[0, 0])) - yaw + 90.0) % 180.0 - 90.0)


def right_spare(spec):
    return next(s["part"] for s in spec["card"]["slots"] if s["rating_A"] == spec["blown"]["rating_A"])


def fuse_low(c):
    """The lowest point of a fuse (the head box over the blade block), any orientation."""
    R, p = rot(c["quat_wxyz"]), np.array(c["pos"], float)
    pts = [(sx * HEAD[0] / 2, sy * HEAD[1] / 2, z) for sx in (-1, 1) for sy in (-1, 1) for z in (0.0, HEAD[2])]
    pts += [(sx * BLADE[0] / 2, sy * BLADE[1] / 2, -BLADE[2]) for sx in (-1, 1) for sy in (-1, 1)]
    return float(min((p + R @ np.array(v))[2] for v in pts))


def state_preds(r, spec):
    """The conditions on the state of the world in one row."""
    P = r["parts"]; out = {}
    c, b = P["blown_fuse"], spec["bin"]; p = c["pos"]; dx, dy = p[0] - b["center_xy"][0], p[1] - b["center_xy"][1]; low = 1000 * (fuse_low(c) - b["floor_z"])
    out["blown_fuse_in_bin"] = {"ok": bool(abs(dx) <= b["inner"][0] / 2 and abs(dy) <= b["inner"][1] / 2 and p[2] < b["rim_z"] and low <= TOL["bin_floor_mm"]),
                                "offset_mm": [round(1000 * dx, 1), round(1000 * dy, 1)], "lowest_point_above_floor_mm": round(low, 2)}
    k, fb = right_spare(spec), spec["fusebox"]; c = P[k]; p = c["pos"]; t = fb["target"]["xy"]
    lat, dz, tl, dw = 1000 * math.hypot(p[0] - t[0], p[1] - t[1]), 1000 * (p[2] - fb["deck_z"]), tilt_deg(c["quat_wxyz"]), yaw_off(c["quat_wxyz"], fb["yaw_deg"])
    out["new_fuse_seated"] = {"ok": bool(lat <= TOL["fuse_axis_mm"] and abs(dz) <= TOL["fuse_height_mm"] and tl < TOL["fuse_tilt_deg"] and dw < TOL["fuse_yaw_deg"]),
                              "spare": k, "axis_offset_mm": round(lat, 3), "height_above_deck_mm": round(dz, 3), "tilt_deg": round(tl, 2), "yaw_off_deg": round(dw, 2)}
    c, tr = P["old_cell"], spec["cell"]["tray"]; m = np.array(c["pos"]) + rot(c["quat_wxyz"])[:, 2] * CELL_T / 2
    out["old_cell_in_tray"] = {"ok": bool(tr["x"][0] <= m[0] <= tr["x"][1] and tr["y"][0] <= m[1] <= tr["y"][1] and m[2] < spec["cell"]["floor_z"]),
                               "centre": [round(float(v), 4) for v in m]}
    rr, tl, up = r["new_cell"]
    out["new_cell_seated"] = {"ok": bool(rr <= TOL["cell_axis_mm"] and tl <= TOL["cell_tilt_deg"] and abs(up) <= TOL["cell_height_mm"] and r["pad_lift_mm"] >= TOL["pad_mm"]),
                              "axis_offset_mm": rr, "tilt_deg": tl, "height_mm": up, "pad_lift_mm": r["pad_lift_mm"]}
    code = spec["dip"]["code"]
    out["address_set"] = {"ok": bool(all(s == c and abs(m - TOL["travel_mm"] * c) <= TOL["knob_end_mm"] for s, c, m in zip(r["switches"], code, r["knob_mm"]))),
                          "switches": r["switches"], "label": code, "knob_mm": r["knob_mm"]}
    d, lat, tl = r["plug"]
    out["connector_in"] = {"ok": bool(r["mated"] and d >= TOL["plug_depth_mm"] and lat <= TOL["plug_axis_mm"] and tl < TOL["plug_tilt_deg"]), "depth_mm": d, "axis_offset_mm": lat, "tilt_deg": tl}
    c = P["lid"]; p = c["pos"]; e = spec["enclosure"]["center_xy"]
    lat, dz, tl, dw = 1000 * math.hypot(p[0] - e[0], p[1] - e[1]), 1000 * (p[2] - spec["lid"]["seat_z"]), tilt_deg(c["quat_wxyz"]), yaw_off(c["quat_wxyz"], 0.0)
    out["lid_closed"] = {"ok": bool(lat <= TOL["lid_axis_mm"] and abs(dz) <= TOL["lid_height_mm"] and tl < TOL["lid_tilt_deg"] and dw <= TOL["lid_yaw_deg"]),
                         "centre_offset_mm": round(lat, 2), "height_mm": round(dz, 3), "tilt_deg": round(tl, 3), "yaw_off_deg": round(dw, 2)}
    out["screws_tight"] = {"ok": bool(r["lid_opened"] and r["clamp"] and all(a <= TOL["screw_tight_deg"] for a in r["screw_deg"])),
                           "screw_deg": r["screw_deg"], "were_loosened": r["lid_opened"], "hold_the_lid": r["clamp"]}
    return out


def robot_on(row, names):
    """The robot's (or its tool's) contact pairs with any of `names`."""
    return {k: v for k, v in row.get("contacts", {}).items() if ("tool:" in k or "robot:" in k) and any(n in names for n in k.split("|"))}


def touches(row, names):
    return [k for k, v in robot_on(row, names).items() if v["F"] > TOL["touch_N"]]


def load(row, name):
    return sum(pair["N"] for pair in robot_on(row, (name,)).values())


def lid_away_mm(row, spec):
    p, e = row["parts"]["lid"]["pos"], spec["enclosure"]["center_xy"]
    return 1000 * math.dist(p, [e[0], e[1], spec["lid"]["seat_z"]])


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    required = {"seat_torque_Nm", "test_leaf_N", "reset_cap_N"}
    missing = sorted(required.difference(trace[-1])) if trace else sorted(required)
    if len(trace) < 40 or missing:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace), "missing_service_fields": missing}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    parts = [k for k in trace[-1]["parts"] if k != "clip"]
    hands_off = set(parts) | {"clip", "screw0", "screw1", "service_plunger0", "service_plunger1", "service_plunger2"} | set(SWITCHES)
    states = [state_preds(r, spec) for r in trace]
    last, final = trace[-1], dict(states[-1])
    final["controller_started"] = {"ok": bool(last["started"]), "t": next((r["t"] for r in trace if r["started"]), None)}
    final["lid_was_off"] = {"ok": bool(any(lid_away_mm(r, spec) >= TOL["lid_off_mm"] for r in trace))}
    # Three consecutive 30 Hz samples, including windows straddling two actions.
    def peak_median(values):
        return max(sorted(triple)[1] for triple in zip(values, values[1:], values[2:]))

    damage = last["damage"]
    for name, key, lim, flag in (("connector_pins_intact", "unsafe_pin_N", "pin_force_N", "pins"),
                                 ("new_fuse_intact", "spare_head_N", "spare_head_N", "new_fuse")):
        peak = peak_median([r[key] for r in trace])
        final[name] = {"ok": peak <= TOL[lim] and flag not in damage, "peak_median_force_N": round(peak, 3)}
    for name, field, limit, count, flag in (
            ("thread_inserts_intact", "seat_torque_Nm", "insert_torque_Nm", 2, "insert"),
            ("test_contacts_intact", "test_leaf_N", "test_leaf_N", 3, "leaf")):
        peaks = [peak_median([r[field][i] for r in trace]) for i in range(count)]
        final[name] = {"ok": max(peaks) <= TOL[limit] and all(flag+str(i) not in damage for i in range(count)),
                       "peak_medians": [round(v, 4) for v in peaks]}
    tilt = max(r["old_fuse_clip_tilt_deg"] for r in trace)
    final["old_fuse_intact"] = {"ok": tilt <= TOL["old_fuse_tilt_deg"] and "old_fuse" not in damage,
                                "max_tilt_in_clips_deg": round(tilt, 3)}
    peak = max(peak_median([r["cell_load_N"][i] for r in trace]) for i in (0, 1))
    final["cells_not_crushed"] = {"ok": peak <= TOL["cell_force_N"], "peak_median_force_N": round(peak, 2)}
    peak = max(peak_median([load(r, one) for r in trace]) for one in SWITCHES)
    final["switches_not_broken"] = {"ok": peak <= TOL["switch_force_N"], "peak_median_force_N": round(peak, 2)}
    peak = peak_median([r["reset_cap_N"] for r in trace])
    final["button_not_broken"] = {"ok": peak <= TOL["button_force_N"] and "button" not in damage,
                                  "peak_median_force_N": round(peak, 3)}
    # released, still, and all of it held for the last second
    tf = last["t"]; i0 = next(i for i, r in enumerate(trace) if r["t"] >= tf - TOL["hold_s"] - 1e-6); bad = None; vmax = wmax = 0.0
    for i in range(max(i0, 1), len(trace)):
        a, r = trace[i - 1], trace[i]; dt = max(r["t"] - a["t"], 1e-6)
        lin = max(math.dist(r["parts"][k]["pos"], a["parts"][k]["pos"]) for k in parts) / dt
        ang = max(2 * math.acos(min(1.0, abs(float(np.dot(r["parts"][k]["quat_wxyz"], a["parts"][k]["quat_wxyz"]))))) for k in parts) / dt
        vmax, wmax = max(vmax, lin), max(wmax, ang)
        failed = [k for k, v in states[i].items() if not v["ok"]]; tch = touches(r, hands_off)
        if bad is None and (failed or tch or r.get("vacuum") or r.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]):
            bad = {"t": r["t"], "failed": failed, "contacts": tch, "lin_mps": round(lin, 4), "ang_rps": round(ang, 3)}
    tch = touches(last, hands_off)
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(vmax < TOL["still_lin_mps"] and wmax < TOL["still_ang_rps"]), "max_lin_mps": round(vmax, 5), "max_ang_rps": round(wmax, 5)}
    final["hold_1s_final"] = {"ok": bool(bad is None and tf - trace[i0]["t"] >= TOL["hold_s"] - 0.04), "window_s": round(tf - trace[i0]["t"], 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k.split("|") and any(p in k.split("|") for p in parts) and v["F"] > TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa, joints = audit.get("parts", {}), audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    holds = lambda name: (lambda i: states[i][name]["ok"])   # noqa: E731
    conds = [lambda i: trace[i]["lid_opened"], lambda i: lid_away_mm(trace[i], spec) >= TOL["lid_off_mm"], holds("blown_fuse_in_bin"), holds("new_fuse_seated"),
             holds("old_cell_in_tray"), holds("new_cell_seated"), holds("address_set"), holds("connector_in"), lambda i: trace[i]["started"], holds("lid_closed"), holds("screws_tight")]
    stages, i = [], 0                                    # a stage: its condition holds at or after the time of the stage before it
    for name, cond in zip(STAGES[:-1], conds):
        i = next((k for k in range(i, len(trace)) if cond(k)), None) if i is not None else None
        stages.append({"name": name, "ok": i is not None, "t": trace[i]["t"] if i is not None else None})
    done = bool(success and i is not None)
    stages.append({"name": "done", "ok": done, "t": tf if done else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    res = verify(sys.argv[1])
    print(json.dumps(res, indent=1, default=str))
    sys.exit(0 if res["success"] else 1)
