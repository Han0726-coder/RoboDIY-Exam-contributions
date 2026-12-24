#!/usr/bin/env python3
"""Verifier of change-the-gc-liner: judges the recorded live episode from its files, with no learned judge and nothing the agent
wrote except through the simulator. The platform's verifier (platform/runtime/grade_live.py) calls verify(record_dir) on the
record the robot service wrote. The scene's extra state in every trace row: ring_nut_deg / septum_nut_deg (from the seat, + =
open), _max_deg, _on (its thread holds it); old_liner_load / new_liner_load ([squeeze, x, y, z] N: the robot's load on the glass,
mean since the last row).

Success = at the end the new liner stands on its seal, the ring nut and the septum nut are back and tight, the new septum lies
flat in its seat between them, the old septum is in the bin, the old liner whole in the beaker AND the glass was never overloaded,
the new liner never fell, the old one was set down in the beaker, the other two liners were never touched, no part touched the
floor AND, for the last >= 1 s, all of this holds, nothing of the robot touches a part and the installed parts are still AND
physics integrity.

Stages (in order, each a state of the world): see STAGES.
usage: python3 verify.py <episode_dir>   (prints the result; exit code 0 = success)
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"liner_seal_mm": 0.5, "liner_axis_mm": 0.6, "liner_tilt_deg": 1.0, "squeeze_N": 25.0, "side_N": 15.0, "push_N": 80.0, "load_window_s": 0.1,
       "fall_mps": 0.4, "set_down_mm": 15.0, "neighbour_mm": 2.0, "neighbour_N": 0.5, "nut_open_deg": 540.0, "nut_tight_deg": 20.0, "nut_seat_mm": 0.5,
       "septum_seat_mm": 0.4, "septum_tilt_deg": 3.0, "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "floor_contact_N": 0.5}
STAGES = ["septum nut off", "old septum in the bin", "ring nut off", "old liner in the beaker", "new liner in the bore", "new liner home", "ring nut tight",
          "new septum in its seat", "septum nut tight", "done"]
PARTS = ("septum_nut", "ring_nut", "old_septum", "new_septum", "old_liner", "new_liner", "red_liner", "yellow_liner")
INSTALLED = ("septum_nut", "ring_nut", "new_septum", "new_liner")          # these must be still; the scrap may settle


def rot(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def pose(row, name):
    p = row["parts"][name]; R = rot(p["quat_wxyz"])
    return np.array(p["pos"], float), R[:, 2], math.degrees(math.acos(max(-1.0, min(1.0, R[2, 2]))))


def off_axis(p, c):
    return 1000 * math.hypot(p[0] - c[0], p[1] - c[1])


def septum_in_bin(row, sp):
    p, _, _ = pose(row, "old_septum"); b = sp["bin"]; d = p[:2] - np.array(b["center_xy"])
    return {"ok": bool(abs(d[0]) <= b["inner"][0] / 2 and abs(d[1]) <= b["inner"][1] / 2 and b["floor_z"] - 0.002 <= p[2] <= b["rim_z"]), "off_mm": np.round(1000 * d, 1).tolist()}


def ends(row, name, sp):
    p, ax, _ = pose(row, name)
    return p, p + ax * sp["liner"]["length"]


def liner_in_beaker(row, sp):
    a, b = ends(row, "old_liner", sp); k = sp["beaker"]; m = (a + b) / 2; low = a if a[2] < b[2] else b
    return {"ok": bool(off_axis(m, k["center_xy"]) <= 1000 * k["r"] and m[2] <= k["rim_z"] and off_axis(low, k["center_xy"]) <= 1000 * k["r"] and low[2] >= k["floor_z"] - 0.002),
            "middle_off_mm": round(off_axis(m, k["center_xy"]), 1), "low_end_above_floor_mm": round(1000 * (low[2] - k["floor_z"]), 1)}


def liner_home(row, sp):
    p, _, tl = pose(row, "new_liner"); i = sp["inlet"]; up = 1000 * (p[2] - i["seal_z"]); off = off_axis(p, i["center_xy"])
    return {"ok": bool(abs(up) <= TOL["liner_seal_mm"] and off <= TOL["liner_axis_mm"] and tl <= TOL["liner_tilt_deg"]), "above_seal_mm": round(up, 3), "axis_mm": round(off, 3),
            "tilt_deg": round(tl, 3)}


def nut_tight(row, sp, name):
    p, _, _ = pose(row, name); up = 1000 * (p[2] - sp[name]["seat_z"]); deg, mx, on = row.get(name + "_deg", 1e3), row.get(name + "_max_deg", 0.0), row.get(name + "_on", False)
    return {"ok": bool(on and mx >= TOL["nut_open_deg"] and deg <= TOL["nut_tight_deg"] and abs(up) <= TOL["nut_seat_mm"]), "open_deg": deg, "was_open_deg": mx, "on_thread": on,
            "above_seat_mm": round(up, 3)}


def septum_seated(row, sp):
    p, _, tl = pose(row, "new_septum"); s = sp["septum"]; up = 1000 * (p[2] - s["seat_z"]); off = off_axis(p, sp["inlet"]["center_xy"]); tl = min(tl, 180.0 - tl)
    if up > 2.0:                                                          # lying the other way up: its frame's origin is at the top
        up -= 1000 * s["t"]
    return {"ok": bool(abs(up) <= TOL["septum_seat_mm"] and off <= 1000 * (s["seat_r"] - s["r"]) + 0.3 and tl <= TOL["septum_tilt_deg"]), "above_seat_mm": round(up, 3),
            "axis_mm": round(off, 3), "tilt_deg": round(tl, 3)}


def out_of_well(row, sp, name):
    p, _, _ = pose(row, name); i = sp["inlet"]
    return bool(p[2] > i["deck_z"] or off_axis(p, i["center_xy"]) > 40.0)


def final_state(row, sp):
    return {"new_liner_home": liner_home(row, sp), "ring_nut_tight": nut_tight(row, sp, "ring_nut"), "new_septum_seated": septum_seated(row, sp),
            "septum_nut_tight": nut_tight(row, sp, "septum_nut"), "old_septum_in_bin": septum_in_bin(row, sp), "old_liner_in_beaker": liner_in_beaker(row, sp)}


def robot_on(row, names, f_min=0.005):
    """Contact pairs of the robot (or its tool) with one of the parts `names` that carry more than f_min."""
    return [k for k, v in row.get("contacts", {}).items()
            if any(n in names for n in k.split("|")) and ("tool:" in k or "robot:" in k) and float(v.get("F", 1.0)) > f_min]


def glass_load(trace, name):
    """The largest squeeze, sideways load and push down on a liner, each a mean over any 0.1 s (3 rows)."""
    L = np.array([r.get(name + "_load", [0.0] * 4) for r in trace], float); n = 3
    m = np.array([L[max(0, i - n + 1):i + 1].sum(0) / n for i in range(len(L))])
    v = {"squeeze_N": m[:, 0], "side_N": np.hypot(m[:, 1], m[:, 2]), "push_N": -m[:, 3]}
    return {k: {"max": round(float(a.max()), 2), "at_t": trace[int(np.argmax(a))]["t"]} for k, a in v.items()}


def verify(ep_dir):
    ep = Path(ep_dir)
    sp = json.loads((ep / "scene_spec.json").read_text())
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}}, "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    tf = trace[-1]["t"]; preds = final_state(trace[-1], sp)
    # ---- the glass
    load = {n: glass_load(trace, n) for n in ("old_liner", "new_liner")}
    preds["glass_whole"] = {"ok": bool(all(load[n][k]["max"] <= TOL[k] for n in load for k in TOL if k in load[n])), "load": load}
    v = [(np.linalg.norm(np.array(b["parts"]["new_liner"]["pos"]) - np.array(a["parts"]["new_liner"]["pos"])) / max(b["t"] - a["t"], 1e-6), b["t"]) for a, b in zip(trace[:-1], trace[1:])]
    preds["new_liner_never_fell"] = {"ok": bool(max(v)[0] <= TOL["fall_mps"]), "max_speed_mps": round(float(max(v)[0]), 3), "at_t": max(v)[1]}
    held = [r for r in trace if robot_on(r, ("old_liner",), 0.05)]
    h = 1000 * (min(e[2] for e in ends(held[-1], "old_liner", sp)) - sp["beaker"]["floor_z"]) if held else None
    preds["old_liner_set_down"] = {"ok": bool(held and h <= TOL["set_down_mm"] and preds["old_liner_in_beaker"]["ok"]), "let_go_above_beaker_floor_mm": None if h is None else round(h, 1)}
    others = ("red_liner", "yellow_liner")
    moved = max(float(np.linalg.norm(np.array(trace[-1]["parts"][n]["pos"]) - np.array(trace[0]["parts"][n]["pos"]))) for n in others) * 1000
    touched = sorted({(k, r["t"]) for r in trace for k in robot_on(r, others, TOL["neighbour_N"])}, key=lambda x: x[1])
    preds["other_liners_untouched"] = {"ok": bool(moved <= TOL["neighbour_mm"] and not touched), "moved_mm": round(moved, 2), "first_touch": touched[:1]}
    # ---- the last second
    win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]; span = win[-1]["t"] - win[0]["t"]
    hold, bad = span >= TOL["hold_s"] - 0.04, None
    for r0, r1 in zip(win[:-1], win[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6); lin = ang = 0.0
        for k in INSTALLED:                                               # speeds by finite differences of the logged poses
            a, b = r0["parts"][k], r1["parts"][k]
            lin = max(lin, float(np.linalg.norm(np.array(b["pos"]) - np.array(a["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(np.dot(a["quat_wxyz"], b["quat_wxyz"]))))) / dt)
        tch = robot_on(r1, PARTS); fs = [k for k, x in final_state(r1, sp).items() if not x["ok"]]
        if tch or fs or r1.get("attached") or lin >= TOL["still_lin_mps"] or ang >= TOL["still_ang_rps"]:
            hold = False; bad = {"t": r1["t"], "contacts": tch, "not_met": fs, "lin_mps": round(lin, 4), "ang_rps": round(ang, 4)}; break
    preds["released_and_still_1s"] = {"ok": bool(hold), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, x in r.get("contacts", {}).items()
                    if "floor" in k.split("|") and any(q in PARTS for q in k.split("|")) and float(x.get("F", 0.0)) > TOL["floor_contact_N"]})
    preds["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    preds["physics_integrity"] = {"ok": bool(parts) and all(not x["kinematic"] and not x["gravity_disabled"] and x.get("rigid_body_enabled", True) for x in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints), "parts": parts, "joints": joints}
    success = bool(all(p["ok"] for p in preds.values()))
    i = sp["inlet"]
    in_bore = lambda r: pose(r, "new_liner")[0][2] < i["shoulder_z"] - 0.055 and off_axis(pose(r, "new_liner")[0], i["center_xy"]) < 1.0   # noqa: E731
    conds = [lambda r: out_of_well(r, sp, "septum_nut"), lambda r: septum_in_bin(r, sp)["ok"], lambda r: out_of_well(r, sp, "ring_nut"), lambda r: liner_in_beaker(r, sp)["ok"],
             in_bore, lambda r: liner_home(r, sp)["ok"], lambda r: nut_tight(r, sp, "ring_nut")["ok"], lambda r: septum_seated(r, sp)["ok"], lambda r: nut_tight(r, sp, "septum_nut")["ok"]]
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
