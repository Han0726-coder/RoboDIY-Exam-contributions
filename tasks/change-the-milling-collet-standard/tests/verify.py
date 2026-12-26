#!/usr/bin/env python3
"""Verifier of change-the-milling-collet: judges the recorded live episode from its files, with no learned judge and nothing the agent
wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir).

Success = the stub, the old collet and the chip lie in the scrap bin; the new collet is seated (lower end within 0.3 mm of the ledge, tilt
< 1 deg, its slit over the spindle's key within 10 deg); the new cutter's top stands 25 +- 0.5 mm above the collet's face, within 1.5 mm of the
spindle's axis, tilt < 1.5 deg; the nut was off its thread and is back at its seat (within 20 deg); the spindle was locked and is free again;
the limits were kept (every force averaged over 1/30 s, the median of any 3 rows = 0.1 s): push on the lock button <= 60 N, axial load of the
robot on the new collet <= 120 N, contact forces on the new cutter's flutes <= 5 N; the other cutters were never touched AND, for the last >= 1 s, all of the above holds, nothing of the robot touches a
part, no vacuum hold and the installed parts are still AND no part ever touched the floor AND physics integrity.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"collet_seat_mm": 0.3, "collet_tilt_deg": 1.0, "key_deg": 10.0, "cutter_out_mm": 25.0, "cutter_out_tol_mm": 0.5, "cutter_axis_mm": 1.5, "cutter_tilt_deg": 1.5,
       "nut_tight_deg": 20.0, "nut_seat_mm": 0.5, "button_N": 60.0, "collet_press_N": 120.0, "flutes_N": 5.0, "window_s": 0.1, "other_cutter_N": 0.5,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["spindle locked", "nut off", "stub in the bin", "old collet in the bin", "chip in the bin", "new collet seated", "cutter at its height", "nut tight",
          "spindle released", "done"]
PARTS = ("nut", "stub", "old_collet", "chip", "new_collet", "new_cutter")
INSTALLED = ("nut", "new_collet", "new_cutter")          # must be still at the end


def axis_of(q):
    w, x, y, z = q
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def yaw_deg(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_deg(q):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(axis_of(q)[2])))))


def state_preds(row, spec):
    s = spec["spindle"]; C = np.array(s["axis_xy"]); P = row["parts"]; b = spec["bin"]; B = b["center_xy"]; out = {}
    half = {"stub": spec["stub"]["length"] / 2, "old_collet": spec["old_collet"]["length"] / 2, "chip": 0.0}
    for k, h in half.items():
        p = np.array(P[k]["pos"]) + h * axis_of(P[k]["quat_wxyz"])                      # the part's centre
        ok = abs(p[0] - B[0]) <= b["inner"][0] / 2 and abs(p[1] - B[1]) <= b["inner"][1] / 2 and b["floor_z"] - 0.003 < p[2] < b["floor_z"] + b["wall_h"]
        out[k + "_in_bin"] = {"ok": bool(ok), "offset_from_bin_centre_mm": [round((p[i] - B[i]) * 1000, 1) for i in (0, 1)], "height_above_bin_floor_mm": round((p[2] - b["floor_z"]) * 1000, 1)}
    c = P["new_collet"]; p = np.array(c["pos"]); a = axis_of(c["quat_wxyz"]); face = p + spec["new_collet"]["length"] * a
    dz = (p[2] - s["ledge_z"]) * 1000; lat = float(np.linalg.norm(p[:2] - C)) * 1000; tl = tilt_deg(c["quat_wxyz"])
    dk = (yaw_deg(c["quat_wxyz"]) - s["key_yaw_deg"] - row.get("spindle_deg", 0.0) + 180.0) % 360.0 - 180.0
    out["new_collet_seated"] = {"ok": bool(abs(dz) <= TOL["collet_seat_mm"] and lat < 1.0 and tl < TOL["collet_tilt_deg"] and abs(dk) <= TOL["key_deg"]),
                                "above_ledge_mm": round(dz, 3), "axis_offset_mm": round(lat, 3), "tilt_deg": round(tl, 3), "slit_off_key_deg": round(dk, 2)}
    t = P["new_cutter"]; top = np.array(t["pos"]) + spec["new_cutter"]["length"] * axis_of(t["quat_wxyz"])
    h = (top[2] - face[2]) * 1000; lat = float(np.linalg.norm(top[:2] - C)) * 1000; tl = tilt_deg(t["quat_wxyz"])
    out["cutter_at_height"] = {"ok": bool(abs(h - TOL["cutter_out_mm"]) <= TOL["cutter_out_tol_mm"] and lat <= TOL["cutter_axis_mm"] and tl < TOL["cutter_tilt_deg"]),
                               "stands_out_mm": round(h, 3), "top_off_axis_mm": round(lat, 3), "tilt_deg": round(tl, 3)}
    n = P["nut"]; p = np.array(n["pos"]); dz = (p[2] - s["face_z"]) * 1000
    out["nut_tight"] = {"ok": bool(row.get("nut_released_once") and row.get("nut_engaged") and row["nut_deg"] <= TOL["nut_tight_deg"] and abs(dz) <= TOL["nut_seat_mm"]),
                        "nut_deg": row.get("nut_deg"), "on_thread": row.get("nut_engaged"), "was_off": row.get("nut_released_once"), "above_face_mm": round(dz, 3)}
    out["spindle_released"] = {"ok": bool(row.get("locks", 0) >= 1 and not row.get("spindle_locked")), "times_locked": row.get("locks"), "locked": row.get("spindle_locked")}
    return out


def windows(vals):
    """The largest median over any 3 consecutive rows (0.1 s) and its row."""
    m = [np.median(vals[i:i + 3]) for i in range(len(vals) - 2)]; i = int(np.argmax(m))
    return float(m[i]), i + 1


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in INSTALLED:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    rob = lambda k: "tool:" in k or "robot:" in k   # noqa: E731
    # a pair that is only near each other is listed with 0
    touching = lambda r: [k for k, v in r.get("contacts", {}).items() if v["F"] > 0.0 and rob(k) and any(p in k.split("|") for p in PARTS)]   # noqa: E731
    last = trace[-1]; final = state_preds(last, spec)
    tch = touching(last)
    final["released"] = {"ok": bool(not tch and not last.get("vacuum") and not last.get("attached")), "tool_contacts": tch}
    final["still"] = {"ok": bool(last["_lin"] < TOL["still_lin_mps"] and last["_ang"] < TOL["still_ang_rps"]), "lin_mps": round(last["_lin"], 5), "ang_rps": round(last["_ang"], 5)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-4]; span = win[-1]["t"] - win[0]["t"]; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if touching(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": touching(r)}; break
    final["hold_1s_final"] = {"ok": bool(span >= TOL["hold_s"] - 0.04 and bad is None), "window_s": round(span, 3), "first_violation": bad}
    # limits over the whole episode, 0.1 s windows. N = the push of one body on the other, averaged over the row; F adds up the sizes of all contact forces
    push = lambda name, f: [sum(v[f] for k, v in r.get("contacts", {}).items() if name in k.split("|") and rob(k)) for r in trace]   # noqa: E731
    for name, vals, lim in (("button_not_overloaded", push("button", "N"), TOL["button_N"]),
                            ("collet_not_overloaded", [r.get("collet_axial_N", 1e9) for r in trace], TOL["collet_press_N"]),
                            ("flutes_not_touched_hard", [r.get("flutes_N", 1e9) for r in trace], TOL["flutes_N"])):
        m, i = windows(vals)
        final[name] = {"ok": bool(m <= lim), "peak_N_0p1s": round(m, 2), "at_t": trace[i]["t"], "tool": trace[i]["tool"], "single_row_max_N": round(float(max(vals)), 2)}
    final["button_not_overloaded"]["peak_F_0p1s"] = round(windows(push("button", "F"))[0], 2); final["collet_not_overloaded"]["peak_pair_N_0p1s"] = round(windows(push("new_collet", "N"))[0], 2)
    oc = {}
    for r in trace:
        for k, v in r.get("contacts", {}).items():
            if "other_cutter" in k.split("|") and v["N"] > max(TOL["other_cutter_N"], oc.get(k, 0.0)): oc[k] = v["N"]
    final["other_cutters_untouched"] = {"ok": not oc, "contacts": oc}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items() if "floor" in k.split("|") and any(p in k.split("|") for p in PARTS) and v["F"] > TOL["floor_contact_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    pa = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(pa) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in pa.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": pa, "joints": joints}
    success = bool(all(v["ok"] for v in final.values()))
    sp = lambda r, k: state_preds(r, spec)[k]["ok"]   # noqa: E731
    conds = [lambda r: bool(r.get("spindle_locked")), lambda r: bool(r.get("nut_released_once")) and
             math.dist(r["parts"]["nut"]["pos"][:2], spec["spindle"]["axis_xy"]) > 0.05,
             lambda r: sp(r, "stub_in_bin"), lambda r: sp(r, "old_collet_in_bin"), lambda r: sp(r, "chip_in_bin"), lambda r: sp(r, "new_collet_seated"),
             lambda r: sp(r, "cutter_at_height") and not touching(r), lambda r: sp(r, "nut_tight"), lambda r: sp(r, "spindle_released")]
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
