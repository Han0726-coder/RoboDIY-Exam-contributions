"""Grade the physical assembly, its handling history and its final rest."""
import json
import math
import sys
from pathlib import Path

import numpy as np

# every threshold, the same numbers as instruction.md
TOL = {"cap_floor_mm":4, "still_lin_mps":.01, "still_ang_rps":.10, "hold_s":1., "touch_N":.4,
       "squeeze_N":45, "foil_lift_N":9, "insert_N":40, "key_deg":6, "thread_tilt_deg":3,
       "torque_Nm":[.4,.7], "dwell_s":.2, "spin_deg":5, "rotor_mm":2.5, "rotor_deg":3, "index_deg":10}
STAGES = ["cap in the tray","foil in the bin","insert home","new cap tight","tube in the rack","done"]
CAP_R, CAP_H = .0155, .016
PARTS = ("tube","cap","foil","insert","newcap")


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def cap_centre_low(q, p):
    """Centre and lowest height of the cap (a Ø31 x 16 mm cylinder, frame origin at its bottom centre) in any orientation."""
    w, x, y, z = q
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    ax = R[:, 2]; rad = CAP_R * math.sqrt(max(0.0, 1 - ax[2] ** 2))
    return p + ax * CAP_H / 2, min(p[2], p[2] + CAP_H * ax[2]) - rad


def cap_in_tray(row, spec):
    c = row["parts"]["cap"]; b = spec["tray"]; B = np.array(b["center_xy"])
    p, low = cap_centre_low(c["quat_wxyz"], np.array(c["pos"]))
    inside = abs(p[0] - B[0]) <= b["inner"][0] / 2 and abs(p[1] - B[1]) <= b["inner"][1] / 2 and p[2] < b["floor_z"] + b["wall_h"]
    return {"ok": bool(inside and low - b["floor_z"] <= TOL["cap_floor_mm"] / 1000),
            "offset_from_tray_centre_mm": [round((p[0] - B[0]) * 1000, 1), round((p[1] - B[1]) * 1000, 1)],
            "lowest_point_above_tray_floor_mm": round((low - b["floor_z"]) * 1000, 2), "cap_tilt_deg": round(tilt_deg(c["quat_wxyz"]), 1)}


def state_preds(row, spec):
    out = {}
    out["cap_unscrewed"] = {"ok": not row.get("thread_engaged",True), "turned_deg":row.get("cap_turned_deg")}
    out["cap_in_tray"] = cap_in_tray(row,spec)
    foil = np.asarray(row["parts"]["foil"]["pos"])
    center = np.asarray(spec["prep"]["bin_xy"])
    out["foil_in_bin"] = {"ok": bool(row.get("peeled") and np.max(np.abs(foil[:2]-center))<=.0305 and .803<=foil[2]<=.834)}
    tube = row["parts"]["tube"]
    w,x,y,z = tube["quat_wxyz"]
    axis = np.array([2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)])
    mark = -np.array([1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)])
    rotor = np.array([.5,0,math.sqrt(.75)])
    uphill = np.array([-rotor[2],0,rotor[0]])
    bottom = np.asarray(tube["pos"])
    off = 1000*np.linalg.norm(bottom-spec["prep"]["rotor_xyz"])
    angle = lambda v: math.degrees(math.acos(float(np.clip(v,-1,1))))
    tilt, index = angle(axis @ rotor), angle(mark @ uphill)
    out["rotor_clip"] = {"ok":bool(row.get("racked") and off<=2.5 and tilt<=3 and index<=10),
                         "bottom_offset_mm":round(off,3),"tilt_deg":round(tilt,2),"index_deg":round(index,2)}
    for part,flag,height,predicate in (("insert","home",.08615,"insert_home"),("newcap","tight",.10955,"cap_tight")):
        delta=np.asarray(row["parts"][part]["pos"])-bottom
        axial=float(delta @ axis)
        lateral=1000*np.linalg.norm(delta-axial*axis)
        depth_error=1000*abs(axial-height)
        out[predicate]={"ok":bool(row.get(flag) and lateral<=2 and depth_error<=(1.5 if part=="insert" else 1.8)),
                        "axis_offset_mm":round(lateral,3),"depth_error_mm":round(depth_error,3)}
    return out


def robot_contacts(row):
    if row.get("max_hand_contact_N",0)>=TOL["touch_N"]:
        return ["hand or tool on workpiece"]
    return [k for k, v in row.get("contacts", {}).items()
            if set(k.split("|")) & set(PARTS) and any(n.startswith(("tool:", "robot:")) for n in k.split("|")) and v["N"] >= TOL["touch_N"]]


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
        for k in PARTS:
            q0, q1 = np.array(r0["parts"][k]["quat_wxyz"]), np.array(r1["parts"][k]["quat_wxyz"])
            lin = max(lin, float(np.linalg.norm(np.array(r1["parts"][k]["pos"]) - np.array(r0["parts"][k]["pos"]))) / dt)
            ang = max(ang, 2 * math.acos(min(1.0, abs(float(q0 @ q1)) / max(float(np.linalg.norm(q0)*np.linalg.norm(q1)),1e-12))) / dt)
        r1["_lin"], r1["_ang"] = lin, ang
    final = state_preds(trace[-1], spec)
    tch = robot_contacts(trace[-1])
    def vacuum(row):
        return any(a.get("vacuum") or a.get("attached") for a in (row,row.get("other_arm",{})))
    final["released"] = {"ok": bool(not tch and not vacuum(trace[-1])), "tool_contacts": tch}
    final["still"] = {"ok": bool(trace[-1].get("_lin", 0) < TOL["still_lin_mps"] and trace[-1].get("_ang", 0) < TOL["still_ang_rps"]),
                      "lin_mps": round(trace[-1].get("_lin", 0), 5), "ang_rps": round(trace[-1].get("_ang", 0), 5)}
    tf = trace[-1]["t"]; win = [r for r in trace if r["t"] >= tf - TOL["hold_s"] - 1e-6]
    span = win[-1]["t"] - win[0]["t"]; hold_ok = span >= TOL["hold_s"] - 0.04; bad = None
    for r in win:
        sp_ = state_preds(r, spec)
        if vacuum(r) or robot_contacts(r) or r.get("_lin", 0) >= TOL["still_lin_mps"] or r.get("_ang", 0) >= TOL["still_ang_rps"] or not all(v["ok"] for v in sp_.values()):
            hold_ok = False; bad = {"t": r["t"], "failed": [k for k, v in sp_.items() if not v["ok"]], "contacts": robot_contacts(r)}; break
    final["hold_1s_final"] = {"ok": bool(hold_ok), "window_s": round(span, 3), "first_violation": bad}
    floor = sorted({k for r in trace for k, v in r.get("contacts", {}).items()
                    if set(k.split("|")) & set(PARTS) and "floor" in k.split("|") and v["N"] >= TOL["touch_N"]})
    final["nothing_dropped"] = {"ok": bool(not floor), "floor_contacts": floor}
    parts = audit.get("parts", {}); joints = audit.get("joints_referencing_parts", [])
    final["physics_integrity"] = {"ok": set(parts)==set(PARTS) and not audit.get("pose_writes_to_parts_after_reset") and all(not v["kinematic"] and not v["gravity_disabled"] and v.get("rigid_body_enabled", True) for v in parts.values())
                                  and all(j.get("declared") and (j.get("kind") != "suction" or not j.get("enabled")) for j in joints),
                                  "parts": parts, "joints": joints, "declared_joint_changes": audit.get("declared_joint_changes")}
    for part, flag, load, limit in (("tube","tube_cracked","squeeze_N",45),("foil","foil_torn","foil_lift_N",9),("filter","filter_cracked","filter_load_N",40)):
        samples = [r.get(load,0.) for r in trace]
        peak = float(np.max(np.median(np.lib.stride_tricks.sliding_window_view(samples,3),axis=1)))
        final[part+"_intact"] = {"ok": not any(r.get(flag,False) for r in trace) and peak<=limit,
                                 "peak_median_N":round(peak,3),"limit_N":limit}
    cap_time=next((r["t"] for r in trace if not r.get("thread_engaged",True) and cap_in_tray(r,spec)["ok"]),None)
    bin_time=next((r["t"] for r in trace if cap_time is not None and r["t"]>=cap_time and r.get("peeled")
                   and state_preds(r,spec)["foil_in_bin"]["ok"]),None)
    stages = [{"name":name,"ok":t is not None,"t":t} for name,t in zip(STAGES[:2],(cap_time,bin_time))]
    previous=bin_time
    for name,flag in zip(STAGES[2:5],("home","tight","racked")):
        first=next((r["t"] for r in trace if r.get(flag)),None)
        ok=previous is not None and first is not None and first>=previous
        stages.append({"name":name,"ok":ok,"t":first if ok else None})
        previous=first if ok else None
    final["stage_order"]={"ok":all(s["ok"] for s in stages)}
    success=all(v["ok"] for v in final.values())
    stages.append({"name":"done","ok":success,"t":tf if success else None})
    return {"success": success, "predicates": final, "stages": stages, "tolerances": TOL, "final_time_s": tf}


if __name__ == "__main__":
    r = verify(sys.argv[1])
    print(json.dumps(r, indent=1, default=str))
    sys.exit(0 if r["success"] else 1)
