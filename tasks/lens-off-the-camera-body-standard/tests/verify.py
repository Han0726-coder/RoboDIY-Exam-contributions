#!/usr/bin/env python3
"""Grade the recorded camera service, including physical stages completed after damage."""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"pad_r_mm": 8.0, "pad_up_mm": 3.0, "tilt_deg": 10.0, "button_max_N": 25.0, "force_window_s": 0.1,
       "pressed_mm": 2.0, "turned_deg": 58.0, "off_mm": 20.0,
       "still_lin_mps": 0.01, "still_ang_rps": 0.10, "hold_s": 1.0, "touch_N": 0.5, "floor_contact_N": 0.5}
STAGES = ["old lens on the pad", "old screen in its case", "new screen flat", "bail closed", "new lens locked", "test passed", "done"]


TOL.update(face_N=.5, mirror_N=.5, shear_Nm=3., case_r_mm=6., case_z_mm=2.,
           seat_r_mm=2.5, seat_z_mm=1., seat_angle_deg=4., lock_deg=59.)


def robot_on(row, name):
    """Reported contacts of this part with either robot or tool."""
    return [(k, float(v["F"]), float(v.get("N", v["F"]))) for k, v in row.get("contacts", {}).items()
            if name in k.split("|") and any(b.startswith(("tool:", "robot:")) for b in k.split("|"))]


def on_pad(row):
    return bool(float(row.get("pad_r_mm", 1e3)) <= TOL["pad_r_mm"] and abs(float(row.get("pad_up_mm", 1e3))) <= TOL["pad_up_mm"]
                and float(row.get("lens_tilt_deg", 90.0)) < TOL["tilt_deg"])


def peak_median(values):
    """The greatest rolling median over three consecutive 30 Hz rows."""
    if len(values) < 3:
        return float("inf")
    windows = np.lib.stride_tricks.sliding_window_view(values, 3)
    return float(np.median(windows, axis=1).max())


def verify(ep_dir):
    ep = Path(ep_dir)
    trace = [json.loads(l) for l in (ep / "trace.jsonl").read_text().splitlines() if l.strip()]
    audit = json.loads((ep / "audit.json").read_text()) if (ep / "audit.json").exists() else {}
    if len(trace) < 40:
        return {"success": False, "predicates": {"trace": {"ok": False, "rows": len(trace)}},
                "stages": [{"name": n, "ok": False, "t": None} for n in STAGES], "tolerances": TOL}
    for r0, r1 in zip(trace[:-1], trace[1:]):
        dt = max(r1["t"] - r0["t"], 1e-6)
        q0, q1 = np.array(r0["parts"]["lens"]["quat_wxyz"]), np.array(r1["parts"]["lens"]["quat_wxyz"])
        r1["_lin"] = float(np.linalg.norm(np.array(r1["parts"]["lens"]["pos"]) - np.array(r0["parts"]["lens"]["pos"]))) / dt
        r1["_ang"] = 2 * math.acos(min(1.0, abs(float(q0 @ q1)))) / dt
    last = trace[-1]; final = {}
    final["lens_on_pad"] = {"ok": on_pad(last), "pad_r_mm": last.get("pad_r_mm"), "pad_up_mm": last.get("pad_up_mm"),
                            "tilt_deg": last.get("lens_tilt_deg")}
    fs = [r.get("protected_N", {}).get("button", sum(n for _, _, n in robot_on(r, "button"))) for r in trace]
    peak = peak_median(fs)
    final["button_not_forced"] = {"ok": bool(peak <= TOL["button_max_N"]), "peak_median_push_N": round(peak, 2)}
    tf = last["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    still_touch = peak_median([sum(n for _, _, n in robot_on(r, "lens")) for r in win])
    hold_ok = hold_ok and still_touch < TOL["touch_N"]
    for r in win:
        if not on_pad(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"]:
            hold_ok = False; bad = {"t": r["t"], "pad_r_mm": r.get("pad_r_mm")}; break
    final["released_and_still_1s"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = peak_median([sum(v["N"] for k, v in r["contacts"].items()
                             if "lens" in k.split("|") and {"floor", "bench"}.intersection(k.split("|")))
                         for r in trace])
    final["nothing_dropped"] = {"ok": floor < TOL["floor_contact_N"], "peak_median_N": round(floor, 4)}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": bool(parts) and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints}
    for name in ("old_screen","new_screen","mirror"):
        peak = peak_median([r.get("protected_N",{}).get(name,float("inf")) for r in trace])
        final[name+"_intact"] = {"ok": peak<=.5, "peak_median_N": round(peak,4)}
    torque = peak_median([r.get("twist_Nm",float("inf")) for r in trace])
    final["bayonet_intact"] = {"ok": torque<=3., "peak_median_Nm":round(torque,4)}
    final["shutter_intact"] = {"ok": not any(r.get("full_press",True) for r in trace),
                               "peak_median_N":round(peak_median([r.get("shutter_N",0.) for r in trace]),3)}
    stages = []
    cursor = 0
    def seek(condition):
        nonlocal cursor
        while cursor < len(trace):
            if condition(trace[cursor]):
                return trace[cursor]["t"]
            cursor += 1
        return None
    def stage(name, condition):
        stamp=seek(condition)
        stages.append({"name":name,"ok":stamp is not None,"t":stamp})

    stage(STAGES[0],on_pad)
    seek(lambda r:r.get("old_exit",False))
    stage(STAGES[1],lambda r:r.get("old_cased",False))
    seek(lambda r:r.get("new_entry",False))
    stage(STAGES[2],lambda r:r.get("new_flat",False) and r.get("bail_open",False))
    stage(STAGES[3],lambda r:r.get("new_flat",False) and r.get("bail_closed",False))
    stage(STAGES[4],lambda r:r.get("locked",False) and r.get("button_mm",3.)<.5)
    stage(STAGES[5],lambda r:r.get("test_lamp",False))
    final["ordered_service"]={"ok":all(s["ok"] for s in stages)}
    final["service_at_finish"]={"ok":all(last.get(k,False) for k in
                                         ("old_cased","new_flat","bail_closed","locked","test_lamp"))
                                    and last.get("button_mm",3.)<.5}
    success=all(p["ok"] for p in final.values())
    stages.append({"name":"done","ok":success,"t":tf if success else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
