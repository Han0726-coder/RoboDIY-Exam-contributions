"""Grade ordered service operations and final mechanical fit from the recorded episode."""
from collections import deque
from pathlib import Path
import json
import math
import statistics
import sys

STAGES=["lid on mat","hopper on mat","ring in tray","pebble in bin","worn burr in scrap",
        "new burr on pin","ring seated","hopper locked","lid on","done"]
PARTS=("lid","hopper","ring","pebble","worn","new")
TOL={"mat_offset_mm":12,"park_height_mm":3,"park_tilt_deg":5,"bin_offset_mm":23,
     "scrap_offset_mm":19,"bin_height_mm":[-1,17],"burr_offset_mm":1.5,"burr_z_mm":.8,
     "burr_tilt_deg":2,"notch_angle_deg":6,"adjuster_seat_deg":6,"bayonet_seat_deg":5,
     "joint_offset_mm":1.5,"joint_z_mm":1,"joint_tilt_deg":2,"lid_offset_mm":3,
     "lid_z_mm":1.5,"lid_tilt_deg":2,"grinder_force_N":100,"lid_force_N":50,
     "force_window_s":.1,"hold_s":1,"motion_mm":2,"rotation_deg":2}

def tilt(q):
    return math.degrees(math.acos(max(-1.,min(1.,1.-2.*(q[1]**2+q[2]**2)))))

def yaw(q):
    w,x,y,z=q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def turn_error(a,b):
    return abs((a-b+180)%360-180)

def tool_pair(k):
    return any(v.startswith(("tool:","robot:")) for v in k.split("|"))

def touches(row,key):
    return row.get("attached")==key or any(key in pair.split("|") and tool_pair(pair) and data["F"]>.005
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
        key=("ring","hopper")[i-6]
        g=pose(row,key,sp["axis"],bt+(.110 if i==6 else .145))
        angle=row[key+"_turn"]
        return {"ok":row[key+"_engaged"] and abs(angle)<=(6 if i==6 else 5) and fitted(g,1.5,1,2),
                **g,"from_seat_deg":angle,"engaged":row[key+"_engaged"]}
    g=pose(row,"lid",row["parts"]["hopper"]["pos"][:2],row["parts"]["hopper"]["pos"][2]+.070)
    return {"ok":fitted(g,3,1.5,2),**g}

def verify(ep_dir):
    ep=Path(ep_dir)
    sp=json.loads((ep/"scene_spec.json").read_text())
    audit=json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").is_file() else {}
    stages=[{"name":s,"ok":False,"t":None} for s in STAGES]
    stage_index=0
    hold=deque(); forces=deque(maxlen=3); peak=[0.]*4; floor=None; last=None
    with (ep/"trace.jsonl").open() as stream:
        for line in stream:
            if not line.strip(): continue
            row=json.loads(line); last=row
            hold.append(row)
            while hold and hold[0]["t"]<row["t"]-1.0-1e-4: hold.popleft()
            if stage_index<9 and check_stage(row,sp,stage_index)["ok"]:
                stages[stage_index].update(ok=True,t=row["t"])
                stage_index+=1
            f=[0.,0.]
            for pair,data in row["contacts"].items():
                names=pair.split("|")
                if tool_pair(pair):
                    for j,key in enumerate(("grinder","lid")):
                        if key in names: f[j]=max(f[j],data["F"])
                if "floor" in names and any(k in PARTS for k in names) and floor is None:
                    floor={"pair":pair,"t":row["t"]}
            if floor is None:
                for k in PARTS:
                    if row["parts"][k]["pos"][2]<.05:
                        floor={"part":k,"t":row["t"]}; break
            # Counted on the grinder: the smaller of the contact force on it and the net force at the wrist.
            wrist=row["wrist_N"] if f[0]>0. else 0.
            forces.append([min(f[0],wrist),f[1],f[0],wrist])
            if len(forces)==3:
                for j in range(4): peak[j]=max(peak[j],statistics.median(v[j] for v in forces))
    if last is None:
        return {"success":False,"predicates":{"record":{"ok":False}},"stages":stages,"tolerances":TOL}
    predicates={}
    for i in range(3):
        predicates[f"{i+1:02d}_"+STAGES[i].replace(" ","_")]=dict(stages[i])
    for i in range(3,9):
        g=check_stage(last,sp,i)
        g["ok"]=bool(g["ok"] and stages[i]["ok"])
        predicates[f"{i+1:02d}_"+STAGES[i].replace(" ","_")]=g
    predicates["10_contact_limits"]={"ok":peak[0]<=100 and peak[1]<=50,
                                     "grinder_peak_median_N":peak[0],"lid_peak_median_N":peak[1],
                                     "grinder_contact_only_N":peak[2],"wrist_while_on_grinder_N":peak[3]}
    predicates["11_off_floor"]={"ok":floor is None,"first_violation":floor}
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
    predicates["12_released_and_still"]={"ok":released and span>=.9999 and largest_shift<=2 and largest_angle<=2
        and all(check_stage(row,sp,i)["ok"] for row in hold for i in range(3,9)),
        "released":released,"span_s":round(span,5),"max_shift_mm":round(largest_shift,4),"max_angle_deg":round(largest_angle,4)}
    parts=audit.get("parts",{}); joints=audit.get("joints_referencing_parts",[])
    predicates["13_physics_integrity"]={"ok":set(parts)==set(PARTS) and all(not v["kinematic"] and
        not v["gravity_disabled"] and v.get("rigid_body_enabled",True) for v in parts.values())
        and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success=all(v["ok"] for v in predicates.values())
    stages[-1].update(ok=success,t=last["t"] if success else None)
    return {"success":success,"predicates":predicates,"stages":stages,"tolerances":TOL,"final_time_s":last["t"]}

if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
