"""Grade the measured workpiece and fastener states in time order."""
import json
import math
import sys
from collections import deque
from pathlib import Path

STAGES=["rose released","rose removed","cam aligned","clamp backed out","old cylinder discarded",
        "replacement seated","replacement clamped","bolt extended","bolt retracted","rose refitted","screws tight","done"]
TOL={"loose_deg":720.,"seat_deg":30.,"rose_clear_mm":80.,"cam_deg":84.,"axis_mm":.75,"depth_mm":.65,
     "shell_tilt_deg":1.5,"shell_yaw_deg":3.,"bolt_out_mm":18.,"key_test_deg":76.,"bolt_in_mm":2.,
     "key_return_deg":6.,"rose_axis_mm":1.,"rose_height_mm":.4,"rose_tilt_deg":1.,"rose_yaw_deg":4.,
     "bin_mm":1.,"surface_load_N":150.,"median_window_s":.1,"floor_contact_N":.5,"still_mps":.01,"still_rad_s":.10,"hold_s":1.,"key_side_N":6.,"key_torque_Nm":.8,"cam_stop_N":25.,"keeper_spread_deg":360.,"shoe_rise_min_deg":48.,"shoe_rise_max_deg":64.,"shoe_yield_deg":100.,"leaf_proof_N":1.,"leaf_yield_N":8.,"shoe_strip_deg":36.}
# The shell's outline (m): its narrow toe and cut corners, full from 2 mm above its lower end, chamfered below.
OUTLINE=[(-.0058,-.0165),(.0058,-.0165),(.0085,-.006),(.0085,.0115),(.0055,.0165),(-.0055,.0165),(-.0085,.0115),(-.0085,-.006)]
SHELL=[(x,y,z) for x,y in OUTLINE for z in (.002,.060)]+[(.82*x,.91*y,0.) for x,y in OUTLINE]
PARTS={"old","old_key","new","new_key","bolt","cover"}

def rotation(q):
    w,x,y,z=q
    return ((1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)),
            (2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)),
            (2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)))

def errors(part,xy,z,yaw,period):
    p=part["pos"]; R=rotation(part["quat_wxyz"])
    angle=math.degrees(math.atan2(R[1][0],R[0][0]))
    tilt=math.degrees(math.acos(max(-1.,min(1.,R[2][2]))))
    return [1000*math.dist(p[:2],xy),1000*(p[2]-z),tilt,abs((angle-yaw+period/2)%period-period/2)]

def fits(e,limits):
    return all(abs(v)<=l for v,l in zip(e,limits))

def in_bin(part,b):
    # Every corner of the shell must lie between the four walls, the floor and the rim, however it stands, leans or lies.
    R=rotation(part["quat_wxyz"]); p=part["pos"]; lower=b["floor_z"]; tol=TOL["bin_mm"]/1000
    for x,y,z in SHELL:
        q=[v+x*a+y*d+z*c for v,(a,d,c) in zip(p,R)]
        if any(abs(q[i]-b["center_xy"][i])>b["inner"][i]/2+tol for i in (0,1)): return False
        if not lower-tol<=q[2]<=lower+b["wall_h"]+tol: return False
    return True

def verify(record_dir):
    ep=Path(record_dir); spec=json.loads((ep/"scene_spec.json").read_text())
    audit=json.loads((ep/"audit.json").read_text()) if (ep/"audit.json").exists() else {}
    c=spec["case"]; xy=c["center_xy"]; stamp=[]; loads=[deque(maxlen=3) for _ in range(3)]; peak=[0.,0.,0.]; hit=None
    stage_values=[]; hold_from=None; worst_speed=[0.,0.]; r={}; tf=0.; max_throw=0.
    fragile_limits={"old_key":(TOL["key_side_N"],TOL["key_torque_Nm"]),
                    "new_key":(TOL["key_side_N"],TOL["key_torque_Nm"]),"cam":(TOL["cam_stop_N"],),
                    "keeper":(TOL["keeper_spread_deg"],),"shoe":(TOL["shoe_strip_deg"],TOL["shoe_yield_deg"]),"leaf":(TOL["leaf_yield_N"],)}
    windows={n:deque(maxlen=3) for n in fragile_limits}
    peaks={n:[0.]*len(limits) for n,limits in fragile_limits.items()}
    fractured={}
    shoe_engaged=False
    for line in (ep/"trace.jsonl").open():
        r=json.loads(line); t=tf=r["t"]; p=r["parts"]; sd=r["screw_deg"]; a=r["clamp_deg"]
        e=errors(p["new"],xy,c["face_z"]-.060,c["yaw_deg"],360.)
        seated=fits(e,[TOL[k] for k in ("axis_mm","depth_mm","shell_tilt_deg","shell_yaw_deg")])
        if seated and r["old_free"] and a>=TOL["loose_deg"]:
            shoe_engaged=True
        elif e[0]>4. or e[1]>3.:
            shoe_engaged=False
        for n,limits in fragile_limits.items():
            sample=r["fragile"][n]
            values=sample["loads"]
            if n=="keeper":
                travel=[min(TOL["loose_deg"],max(0.,v)) for v in sd]
                values=[abs(travel[0]-travel[1])]
            if n=="shoe":
                compression=max(0., spec["shoe_pickup_deg"]-a) if shoe_engaged else 0.
                values=[compression,compression*spec["shoe_gain"]]
            if n=="leaf":
                values=[r["contacts"].get("bolt|strike_leaf",{}).get("N",0.)]
            windows[n].append(values)
            if len(windows[n])==3:
                for i,values in enumerate(zip(*windows[n])):
                    peaks[n][i]=max(peaks[n][i],sorted(values)[1])
            if not sample["intact"] or any(v>limit for v,limit in zip(peaks[n],limits)):
                fractured.setdefault(n,t)
        re=errors(p["cover"],xy,c["seat_z"]+.004,c["yaw_deg"],180.)
        rose=fits(re,[TOL[k] for k in ("rose_axis_mm","rose_height_mm","rose_tilt_deg","rose_yaw_deg")])
        inside=in_bin(p["old"],spec["bin"])
        held=seated and r["new_clamped"] and TOL["shoe_rise_min_deg"]<=compression*spec["shoe_gain"]<=TOL["shoe_rise_max_deg"] and not r["new_key_slipped"]
        bolt=r["bolt_mm"]; key=abs(r["new_key_deg"])
        leaf_contact=sorted(x[0] for x in windows["leaf"])[1] if len(windows["leaf"])==3 else 0.
        tested=(held and r["new_key_deg"]*spec["key_sign"]>=TOL["key_test_deg"]
                and bolt>=TOL["bolt_out_mm"] and leaf_contact>=TOL["leaf_proof_N"])
        reset=held and key<=TOL["key_return_deg"] and abs(bolt)<=TOL["bolt_in_mm"]
        tight=r["rose_clamp"] and r["rose_released"] and max(map(abs,sd))<=TOL["seat_deg"]
        if held: max_throw=max(max_throw,bolt)
        checks=[min(sd)>=TOL["loose_deg"] and not r["rose_clamp"],re[0]>=TOL["rose_clear_mm"],
                r["old_key_deg"]*spec["key_sign"]>=TOL["cam_deg"],
                a>=TOL["loose_deg"] and r["old_free"],inside,seated,held,tested,reset,rose,tight]
        values=[sd,re[0],r["old_key_deg"],a,p["old"]["pos"],e,a,bolt,bolt,re,sd]
        while len(stamp)<len(checks) and checks[len(stamp)]:
            stage_values.append(values[len(stamp)]); stamp.append(t)
        touch=False; f=0.
        for pair,contact in r["contacts"].items():
            names=pair.split("|"); robot=any(n.startswith(("tool:","robot:")) for n in names)
            if robot and any(n in PARTS|{"screw0","screw1","clamp_screw","new_cam"} for n in names): touch=True
            if robot and any(n in {"door","cam_stop","strike_leaf","new_key","old_key"} for n in names): f=max(f,contact["N"])
            if "floor" in names and any(n in PARTS|{"new_cam"} for n in names) and contact["N"]>TOL["floor_contact_N"] and not hit: hit=[t,pair]
        wrist=r["wrist_N"] if f>0. else 0.
        for i,v in enumerate((min(f,wrist),f,wrist)):
            loads[i].append(v)
            if len(loads[i])==3: peak[i]=max(peak[i],sorted(loads[i])[1])
        lin=max(math.hypot(*v["linvel"]) for v in p.values())
        ang=max(math.hypot(*v["angvel"]) for v in p.values())
        quiet=(inside and reset and rose and tight and not touch and not r["attached"] and not r["vacuum"]
               and lin<TOL["still_mps"] and ang<TOL["still_rad_s"])
        if quiet:
            if hold_from is None: hold_from=t; worst_speed=[0.,0.]
            worst_speed=[max(worst_speed[0],lin),max(worst_speed[1],ang)]
        else: hold_from=None
    pa=audit.get("parts",{})
    integrity=(set(pa)==PARTS and all(v.get("rigid_body_enabled") and not v["kinematic"] and not v["gravity_disabled"] for v in pa.values())
               and all(j.get("declared") for j in audit.get("joints_referencing_parts",[])))
    predicates={}
    for i,name in enumerate(STAGES[:-1]):
        predicates[f"{i+1:02} {name}"]={"ok":i<len(stamp),"t":stamp[i] if i<len(stamp) else None,
                                        "measured":stage_values[i] if i<len(stamp) else None}
    duration=0. if hold_from is None else tf-hold_from
    predicates.update({"12 final assembly released and still":{"ok":duration>=TOL["hold_s"]-1e-4,"duration_s":duration,
                       "max_speed_mps_rad_s":worst_speed,"final_shell_mm_deg":e if r else None,
                       "final_rose_mm_deg":re if r else None,"max_clamped_bolt_travel_mm":max_throw},
                       "13 surfaces protected":{"ok":peak[0]<=TOL["surface_load_N"],"peak_median_N":peak[0],
                                               "peak_contact_median_N":peak[1],"peak_wrist_median_N":peak[2]},
                       "14 nothing dropped":{"ok":hit is None,"first_floor_contact":hit},
                       "physics_integrity":{"ok":integrity}})
    for n,title in (("old_key","15 old key intact"),("new_key","16 new key intact"),("cam","17 replacement cam intact"),
                    ("keeper","18 rose keeper intact"),("shoe","19 replacement clamp shoe intact"),("leaf","20 strike feeler intact")):
        fields={"cam":("peak_stop_N",),"keeper":("peak_spread_deg",),"shoe":("peak_compression_deg","peak_rise_deg"),"leaf":("peak_contact_N",)}
        metrics=dict(zip(fields.get(n,("peak_side_N","peak_torque_Nm")),peaks[n]))
        predicates[title]={"ok":n not in fractured,"first_fracture_s":fractured.get(n),**metrics}
    success=all(p["ok"] for p in predicates.values())
    stages=[{"name":name,"ok":i<len(stamp),"t":stamp[i] if i<len(stamp) else None} for i,name in enumerate(STAGES[:-1])]
    stages.append({"name":"done","ok":success,"t":tf if success else None})
    return {"success":success,"predicates":predicates,"stages":stages,"tolerances":TOL,"final_time_s":tf}

if __name__=="__main__":
    r=verify(sys.argv[1]); print(json.dumps(r,indent=2)); sys.exit(0 if r["success"] else 1)
