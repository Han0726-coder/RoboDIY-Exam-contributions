"""Grade the recorded cash-box inspection, including the loaded reverse stroke."""
import json
import math
import sys
from collections import deque
from pathlib import Path
from statistics import median

import numpy as np

STAGES = ["key in", "lid open", "coin tray parked", "document filed", "coin tray back",
          "lid locked", "key in the dish", "done"]
LID_PARTS = {"lid", "strip", "button"}
PARTS = {"box", *LID_PARTS, "key", "tray", "sleeve", "coin0", "coin1"}
TOL = {"turn_deg":85., "open_deg":95., "closed_deg":1.5, "tilt_limit_deg":8.,
       "lid_limit_N":70., "key_side_N":6., "key_turn_Nm":.8, "strike_m":.012, "held_lid_min_N":1., "hold_s":1., "touch_N":.5,
       "tray_level_deg":3., "tray_xy_m":.010, "tray_z_m":.003,
       "box_move_m":.025, "box_tilt_deg":5., "lin_mps":.01, "ang_rps":.1}


def rotation(part):
    w,x,y,z = part["quat_wxyz"]
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def tilt(part):
    _,x,y,_ = part["quat_wxyz"]
    return math.degrees(math.acos(np.clip(1-2*(x*x+y*y),-1.,1.)))


def inside(part, half_size, center, half_bounds):
    # Project the complete bottom footprint, including yaw, onto the support.
    extent = np.abs(rotation(part)[:2,:2]) @ half_size
    return bool(np.all(np.abs(np.array(part["pos"][:2])-center)+extent <= half_bounds))


def pair(row, first, second):
    return row["contacts"].get("|".join(sorted((first,second))),{}).get("N",0.)


def coins_in_tray(row):
    tray = row["parts"]["tray"]
    frame = rotation(tray).T
    for name in ("coin0", "coin1"):
        coin = row["parts"][name]
        relative = frame @ (np.array(coin["pos"])-tray["pos"])
        extent = np.abs((frame @ rotation(coin))[:2,:2]) @ [.0205,.0205]
        if (pair(row,"tray",name) <= .05 or not 0. <= relative[2] <= .018
                or np.any(np.abs(relative[:2])+extent > [.0945,.124])):
            return False
    return True


def on_robot(pair_name):
    return any(s.startswith(("robot:", "tool:")) for s in pair_name.split("|"))


def free_of_hand(row, name):
    return (row.get("attached") != name and all(v["N"] < .5 for k,v in row["contacts"].items()
            if on_robot(k) and name in k.split("|")))


def verify(ep_dir):
    ep = Path(ep_dir)
    spec = json.loads((ep/"scene_spec.json").read_text())
    audit = json.loads((ep/"audit.json").read_text())
    stages = []
    final = {}
    recent = deque(maxlen=3)
    side_history = deque(maxlen=3)
    peak_side = peak_torque = peak_load = peak_tilt = 0.
    key_snapped = hinge_bent = False
    floor = False
    floor_history = {name:deque(maxlen=3) for name in PARTS}
    start_turn = None
    max_sweep = stroke_error = 0.
    lock_error = None
    began_hold = None
    prev_t = None
    t = 0.
    sign = spec["lock"]["unlock_sign"]
    last = {}
    for line in (ep/"trace.jsonl").open():
        if not line.strip():
            continue
        row = json.loads(line)
        t = row["t"]
        p = row["parts"]
        tray, doc, box = p["tray"],p["sleeve"],p["box"]
        contacts = row["contacts"]
        load = sum(v["N"] for k,v in contacts.items() if on_robot(k) and LID_PARTS.intersection(k.split("|")))
        load += row.get("jaw_extra_N",0.)
        recent.append(load)
        side_history.append(row["key_side_N"])
        peak_torque = max(peak_torque,row["key_moment_Nm"])
        key_snapped |= row["key_snapped"]
        hinge_bent |= row["hinge_bent"]
        if len(recent)==3:
            peak_side = max(peak_side,median(side_history))
            peak_load = max(peak_load,median(recent))
        peak_tilt = max(peak_tilt,tilt(tray))
        for name in PARTS:
            samples = floor_history[name]
            samples.append(pair(row,"floor",name))
            floor |= len(samples)==3 and median(samples)>.5
        # Ledges support the insert, the insert supports both stacks, and the folder supports the paper.
        coins = coins_in_tray(row)
        flat = tilt(tray)<=3.
        parked = (coins and flat and free_of_hand(row,"tray") and pair(row,"tray","mat")>.5
                  and inside(tray,[.0965,.126],spec["mat_xy"],[.129,.149]))
        filed = (free_of_hand(row,"sleeve") and pair(row,"sleeve","folder")>.05 and tilt(doc)<=3.
                 and inside(doc,[.067,.047],spec["folder_xy"],[.085,.068]))
        local = rotation(box).T @ (np.array(tray["pos"])-box["pos"])
        seated = (flat and coins and free_of_hand(row,"tray") and pair(row,"box","tray")>.5
                  and math.hypot(local[0]-.018,local[1])<=.010 and abs(local[2]-.026)<=.003)
        closed = abs(row["lid_deg"])<=1.5
        key_in = row["key_seated"]
        pressure_y = row["pressure_y_m"]
        aligned = (row["edge_N"] >= 1. and pressure_y is not None and
                   abs(pressure_y-spec["strike_offset_m"]) <= .012)
        if len(stages)==5 and key_in and closed and aligned and filed and seated:
            a = sign*row["key_deg"]
            if start_turn is None or a > start_turn:
                start_turn = a
                stroke_error = 0.
            stroke_error = max(stroke_error,abs(pressure_y-spec["strike_offset_m"]))
            max_sweep = max(max_sweep,start_turn-a)
        else:
            start_turn = None
        locked = row["relocked"] and closed
        key = p["key"]["pos"]
        dx,dy = np.array(key[:2])-spec["dish"]["center_xy"]
        ang = math.radians(spec["dish"]["yaw_deg"])
        dish = (abs(dx*math.cos(ang)+dy*math.sin(ang))<=.0345 and
                abs(-dx*math.sin(ang)+dy*math.cos(ang))<=.0295 and
                pair(row,"key","dish")>.05 and free_of_hand(row,"key"))
        conditions = (key_in, row["unlocked"] and row["lid_deg"]>=95., parked,
                      parked and filed, filed and seated, locked and start_turn is not None and start_turn-sign*row["key_deg"]>=84.99, locked and dish)
        idx = len(stages)
        if idx < len(conditions) and conditions[idx]:
            if idx == 5:
                lock_error = round(stroke_error*1000.,2)
            stages.append({"name":STAGES[idx],"ok":True,"t":t})
        box_ok = math.dist(box["pos"][:2],spec["box"]["center_xy"])<=.025 and tilt(box)<5.
        still = all(np.linalg.norm(part["linvel"])<.01 and np.linalg.norm(part["angvel"])<.1 for part in p.values())
        released = not row["vacuum"] and not row.get("attached") and all(free_of_hand(row,n) for n in PARTS|{"plug"})
        last = {"tray_seated_with_coins":seated,"sleeve_filed":filed,"lid_locked":locked,"key_in_dish":dish,
                "box_in_place":box_ok,"released":released,"still":still}
        if len(stages)==7 and all(last.values()):
            if began_hold is None or prev_t is None or t-prev_t>.04:
                began_hold=t
        else:
            began_hold=None
        prev_t=t
    final.update({n:{"ok":bool(v)} for n,v in last.items()})
    final["ordered_inspection"]={"ok":len(stages)==7,"sweep_deg":round(max_sweep,2),
                                 "max_locked_stroke_error_mm":lock_error}
    final["hinge_intact"]={"ok":not hinge_bent and peak_load<=70.,"max_median_N":round(peak_load,3)}
    final["key_intact"] = {"ok":not key_snapped and peak_side<=6. and peak_torque<=.8,
                           "max_median_side_N":round(peak_side,3),"max_torque_Nm":round(peak_torque,4)}
    final["coins_preserved"]={"ok":peak_tilt<=8.,"max_tilt_deg":round(peak_tilt,3)}
    final["nothing_dropped"]={"ok":not floor}
    span=t-began_hold if began_hold is not None else 0.
    final["hold_1s_final"]={"ok":span>=1.-1e-5,"span_s":round(span,3)}
    bodies=audit.get("parts",{})
    joints=audit.get("joints_referencing_parts",[])
    final["physics_integrity"]={"ok":PARTS<=set(bodies) and all(not b["kinematic"] and not b["gravity_disabled"]
            and b.get("rigid_body_enabled",True) for b in bodies.values())
            and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)
            and audit.get("pose_writes_to_parts_after_reset",0)==0}
    final["latch_engaged"]={"ok":any(j["path"].endswith("/LidLatch") and j.get("enabled") for j in joints)}
    success=all(bool(v["ok"]) for v in final.values())
    stages += [{"name":n,"ok":False,"t":None} for n in STAGES[len(stages):-1]]
    stages.append({"name":"done","ok":success,"t":t if success else None})
    return {"success":success,"predicates":final,"stages":stages,"tolerances":TOL,"final_time_s":t}


if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
