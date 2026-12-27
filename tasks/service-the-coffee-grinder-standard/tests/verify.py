"""Grade ordered service operations and final mechanical fit from the recorded episode."""
from collections import deque
from pathlib import Path
import json
import math
import statistics
import sys

STAGES=["lid on mat","hopper on mat","ring in tray","pebble in bin","worn burr in scrap",
        "new burr on pin","burrs touched","ring set","hopper locked","lid on","done"]
PARTS=("lid","hopper","ring","pebble","worn","new","lock_pin")
TOL={"mat_offset_mm":12,"park_height_mm":3,"park_tilt_deg":5,"bin_offset_mm":23,
     "scrap_offset_mm":19,"bin_height_mm":[-1,17],"burr_offset_mm":1.5,"burr_z_mm":.8,
     "burr_tilt_deg":2,"notch_angle_deg":6,"touch_deg":5,"backoff_deg":90,"setting_tolerance_deg":12,"bayonet_seat_deg":5,
     "joint_offset_mm":1.5,"joint_z_mm":1,"joint_tilt_deg":2,"lid_offset_mm":3,
     "lid_z_mm":1.5,"lid_tilt_deg":2,"grinder_force_N":100,"lid_force_N":50,
     "ceramic_force_N":25,"closing_torque_Nm":1.0,"at_stop_deg":1,"torque_duration_s":.1,
     "pin_travel_mm":7,"release_depth_mm":2.5,"pin_up_mm":.5,
     "pin_force_N":40,"locked_torque_Nm":6.0,"force_window_s":.1,"hold_s":1,"motion_mm":2,"rotation_deg":2}

def tilt(q):
    return math.degrees(math.acos(max(-1.,min(1.,1.-2.*(q[1]**2+q[2]**2)))))

def yaw(q):
    w,x,y,z=q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def turn_error(a,b):
    return abs((a-b+180)%360-180)

def tool_pair(k):
    return any(v.startswith(("tool:","robot:")) for v in k.split("|"))

def drives_ring(row):
    # Opposed contacts can exert a pure couple with zero net pair force.
    return any("ring" in pair.split("|") and tool_pair(pair) for pair in row["contacts"])

def operating_release(row):
    mounted="tool:"+row["tool"]
    on_ring=on_pin=False
    for pair,data in row["contacts"].items():
        names=pair.split("|")
        if any(name==mounted or name.startswith(mounted+":") for name in names):
            on_ring=on_ring or "ring" in names
            on_pin=on_pin or ("lock_pin" in names and data["N"]>.005)
    return on_ring and on_pin

def touches(row,key):
    return row.get("attached")==key or any(key in pair.split("|") and tool_pair(pair) and data["N"]>.005
                  for pair,data in row["contacts"].items())

def pose(row,key,xy,z):
    o=row["parts"][key]
    p=o["pos"]
    return {"offset_mm":round(1000*math.dist(p[:2],xy),4),"z_mm":round(1000*(p[2]-z),4),
            "tilt_deg":round(tilt(o["quat_wxyz"]),4)}

def fitted(g,offset,z,angle):
    return g["offset_mm"]<=offset and abs(g["z_mm"])<=z and g["tilt_deg"]<=angle

def check_stage(row,sp,i):
    bt=sp["worktop_z"]; places=sp["places"]
    if i<3:
        key=("lid","hopper","ring")[i]
        g=pose(row,key,places[("lid_mat","hopper_mat","tray")[i]],bt+(.010 if i==2 else .004))
        free=(i==0 or not row[key+"_engaged"]) and not touches(row,key)
        return {"ok":free and fitted(g,12,3,5),**g}
    if i<5:
        key,bin_name,off=("pebble","bin",23) if i==3 else ("worn","scrap",19)
        g=pose(row,key,places[bin_name],bt+.004)
        return {"ok":g["offset_mm"]<=off and -1<=g["z_mm"]<=17 and not touches(row,key),**g}
    if i==5:
        g=pose(row,"new",sp["axis"],bt+.096)
        angle=turn_error(yaw(row["parts"]["new"]["quat_wxyz"]),sp["home_yaw"]["worn"])
        return {"ok":fitted(g,1.5,.8,2) and angle<=6 and not touches(row,"new"),**g,"notch_error_deg":round(angle,3)}
    if i in (6,7):
        backoff=row["ring_turn"]-sp["touch_deg"]
        if i==6:
            return {"ok":not row["ring_locked"] and row["pin_depth_mm"]>=TOL["release_depth_mm"]
                    and operating_release(row) and row["ring_engaged"]
                    and row["ceramic_stop"] and abs(backoff)<=5
                    and check_stage(row,sp,5)["ok"],
                    "from_touch_deg":round(backoff,3)}
        height=bt+.110+.003*(sp["touch_deg"]+90.)/540.
        g=pose(row,"ring",sp["axis"],height)
        return {"ok":row["ring_locked"] and abs(row["pin_depth_mm"])<=TOL["pin_up_mm"] and row["ring_engaged"] and row["ceramic_stop"] and abs(backoff-90.)<=12 and fitted(g,1.5,1,2),
                **g,"opened_deg":round(backoff,3),"engaged":row["ring_engaged"],
                "pin_depth_mm":row["pin_depth_mm"],"locked":row["ring_locked"]}
    if i==8:
        g=pose(row,"hopper",sp["axis"],bt+.145)
        return {"ok":row["hopper_engaged"] and abs(row["hopper_turn"])<=5 and fitted(g,1.5,1,2),
                **g,"from_seat_deg":row["hopper_turn"],"engaged":row["hopper_engaged"]}
    g=pose(row,"lid",row["parts"]["hopper"]["pos"][:2],row["parts"]["hopper"]["pos"][2]+.070)
    return {"ok":fitted(g,3,1.5,2),**g}

def verify(ep_dir):
    ep=Path(ep_dir)
    sp=json.loads((ep/"scene_spec.json").read_text())
    audit=json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").is_file() else {}
    stages=[{"name":s,"ok":False,"t":None} for s in STAGES]
    stage_index=0
    hold=deque(); forces=deque(maxlen=3); peak=[0.]*7; floor=None; last=None
    released_under_load=False; pin_bent=None
    overtorque=None; chip_force=None
    stop_peak=0.; lasting_torque=0.
    torques=deque(maxlen=4)  # four 30 Hz load intervals exceed 0.1 s
    with (ep/"trace.jsonl").open() as stream:
        for line in stream:
            if not line.strip(): continue
            row=json.loads(line)
            if last and last["ring_engaged"] and not row["ring_engaged"]:
                released_under_load=(not last["ring_locked"] and last["pin_depth_mm"]>=TOL["release_depth_mm"]
                                     and operating_release(last))
            last=row
            hold.append(row)
            while hold and hold[0]["t"]<row["t"]-1.0-1e-4: hold.popleft()
            if (stage_index<len(STAGES)-1 and (stage_index!=2 or released_under_load)
                    and check_stage(row,sp,stage_index)["ok"]):
                stages[stage_index].update(ok=True,t=row["t"])
                stage_index+=1
            f=[0.,0.,0.]
            pin_load=0.
            driving=drives_ring(row)
            for pair,data in row["contacts"].items():
                names=pair.split("|")
                if "lock_pin" in names: pin_load+=data["N"]
                if tool_pair(pair):
                    for j,key in enumerate(("grinder","lid","new")):
                        if key in names: f[j]+=data["N"]
                if "floor" in names and any(k in PARTS for k in names) and floor is None:
                    floor={"pair":pair,"t":row["t"]}
            if floor is None:
                for k in PARTS:
                    if row["parts"][k]["pos"][2]<.05:
                        floor={"part":k,"t":row["t"]}; break
            # Counted on the grinder: the smaller of the contact force on it and the net force at the wrist.
            wrist=row["wrist_N"] if f[0]>0. else 0.
            lock_torque=abs(row["closing_Nm"]) if row["ring_locked"] and driving else 0.
            forces.append([min(f[0],wrist),f[1],f[0],wrist,f[2],pin_load,lock_torque])
            at_stop=(row["ceramic_stop"] and row["ring_engaged"] and driving and
                     row["ring_turn"]<=sp["touch_deg"]+1.)
            torque=max(0.,row["closing_Nm"]) if at_stop else 0.
            stop_peak=max(stop_peak,torque)
            torques.append(torque)
            if len(torques)==4:
                sustained=min(torques)
                lasting_torque=max(lasting_torque,sustained)
                if sustained>TOL["closing_torque_Nm"] and overtorque is None:
                    overtorque=row["t"]
            if len(forces)==3:
                for j in range(len(peak)): peak[j]=max(peak[j],statistics.median(v[j] for v in forces))
                if (peak[5]>TOL["pin_force_N"] or peak[6]>TOL["locked_torque_Nm"]) and pin_bent is None:
                    pin_bent=row["t"]
                if peak[4]>TOL["ceramic_force_N"] and chip_force is None: chip_force=row["t"]
    if last is None:
        return {"success":False,"predicates":{"record":{"ok":False}},"stages":stages,"tolerances":TOL}
    predicates={}
    for i in range(3):
        predicates[f"{i+1:02d}_"+STAGES[i].replace(" ","_")]=dict(stages[i])
    for i in range(3,10):
        g=dict(stages[i]) if i==6 else check_stage(last,sp,i)
        g["ok"]=bool(g["ok"] and stages[i]["ok"])
        predicates[f"{i+1:02d}_"+STAGES[i].replace(" ","_")]=g
    predicates["11_contact_limits"]={"ok":peak[0]<=100 and peak[1]<=50 and chip_force is None and overtorque is None and pin_bent is None,
                                     "pin_peak_median_N":peak[5],"locked_peak_median_Nm":peak[6],
                                     "pin_bent_s":pin_bent,
                                     "new_peak_median_N":peak[4],"ceramic_force_violation_s":chip_force,
                                     "stop_peak_Nm":stop_peak,"stop_sustained_Nm":lasting_torque,"over_torque_s":overtorque,
                                     "grinder_peak_median_N":peak[0],"lid_peak_median_N":peak[1],
                                     "grinder_contact_only_N":peak[2],"wrist_while_on_grinder_N":peak[3]}
    predicates["12_off_floor"]={"ok":floor is None,"first_violation":floor}
    p0=hold[0]["parts"]; largest_shift=largest_angle=0.; released=True
    for row in hold:
        released=released and not row["vacuum"] and not row["attached"] and all(not touches(row,k) for k in PARTS)
        for k in PARTS:
            part=row["parts"][k]
            largest_shift=max(largest_shift,1000*math.dist(part["pos"],p0[k]["pos"]))
            a,b=part["quat_wxyz"],p0[k]["quat_wxyz"]
            dot=abs(sum(x*y for x,y in zip(a,b)))/math.sqrt(sum(x*x for x in a)*sum(y*y for y in b))
            largest_angle=max(largest_angle,2*math.degrees(math.acos(min(1.,dot))))
    span=last["t"]-hold[0]["t"]
    predicates["13_released_and_still"]={"ok":released and span>=.9999 and largest_shift<=2 and largest_angle<=2
        and all(check_stage(row,sp,i)["ok"] for row in hold for i in (3,4,5,7,8,9)),
        "released":released,"span_s":round(span,5),"max_shift_mm":round(largest_shift,4),"max_angle_deg":round(largest_angle,4)}
    parts=audit.get("parts",{}); joints=audit.get("joints_referencing_parts",[])
    predicates["14_physics_integrity"]={"ok":set(parts)==set(PARTS) and all(not v["kinematic"] and
        not v["gravity_disabled"] and v.get("rigid_body_enabled",True) for v in parts.values())
        and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success=all(v["ok"] for v in predicates.values())
    stages[-1].update(ok=success,t=last["t"] if success else None)
    return {"success":success,"predicates":predicates,"stages":stages,"tolerances":TOL,"final_time_s":last["t"]}

if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
