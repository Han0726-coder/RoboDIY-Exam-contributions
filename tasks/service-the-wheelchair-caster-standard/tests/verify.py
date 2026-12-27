"""Grade the physical assembly and its removal history from the service record."""
import json
import math
from pathlib import Path
import sys

STAGES = ["dust cap off", "nut in dish", "washer out",
          "worn bearing in bin", "new bearing seated",
          "washer seated", "nut tight", "nut at its torque", "cap snapped", "done"]
PARTS = {"dust_cap","nut","collar","washer","worn_bearing","new_bearing"}
TOL = {"removed_axis_mm":35., "nut_loose_deg":720., "dish_xy_mm":[74.,28.], "dish_z_mm":1.5,
       "bearing_z_mm":.35, "bearing_xy_mm":.5, "bearing_tilt_deg":.6,
       "washer_xy_mm":1.25,"collar_xy_mm":2.2,"cap_xy_mm":3.4,"hardware_z_mm":.8,"hardware_tilt_deg":2.5,"nut_tight_deg":30.,
       "bin_xy_margin_mm":20., "bin_center_height_mm":[5.,22.],"inner_radius_mm":13.5,
       "cap_tilt_deg":4., "cap_press_N":70., "washer_N":12., "wrong_stop_Nm":2.5,
       "tightening_Nm":[1.10,2.10], "torque_hold_s":.2, "crush_s":.1, "at_stop_deg":1.,
       "inner_ring_N":40., "force_window_s":.1,"hold_s":1., "motion_mm":.5, "motion_deg":1.,
       "floor_force_N":.005, "released_force_N":.005}


def verify(ep_dir):
    ep=Path(ep_dir)
    stages=[{"name":name,"ok":False,"t":None} for name in STAGES]
    missing=[name for name in ("scene_spec.json","trace.jsonl","audit.json") if not (ep/name).is_file()]
    if missing:
        return {"success":False,"predicates":{"record":{"ok":False,"missing":missing}},
                "stages":stages,"tolerances":TOL}
    sp=json.loads((ep/"scene_spec.json").read_text())
    audit=json.loads((ep/"audit.json").read_text())
    h=sp["housing"]; xy=h["center_xy"]; dish=sp["dish"]; bin_=sp["bin"]
    stage=0; loosened=False; floor=set(); forces=[]; max_load=0.; peak_at=peak_wrist=None; tail=[]
    def dist(p,q): return math.hypot(p[0]-q[0],p[1]-q[1])
    def seated(r,k,z,axial,lateral,tilt):
        obj=r["parts"][k]; p=obj["pos"]; w,x,y,b=obj["quat_wxyz"]; up=1-2*(x*x+y*y)
        # The washer and the bearing are the same both ways up; the washer's origin is on one of its faces.
        if k=="washer" and up<0: z+=.00065
        if k in ("washer","new_bearing"): up=abs(up)
        return dist(p,xy)*1000<=lateral and abs(p[2]-z)*1000<=axial and up>=math.cos(math.radians(tilt))
    def final_conditions(r):
        p=r["parts"]["worn_bearing"]["pos"]
        in_bin=all(abs(p[i]-bin_["center_xy"][i])<=bin_["inner"][i]/2-TOL["bin_xy_margin_mm"]/1000 for i in range(2)) and TOL["bin_center_height_mm"][0]<=1000*(p[2]-bin_["floor_z"])<=TOL["bin_center_height_mm"][1]
        return [in_bin, seated(r,"new_bearing",sp["bore"]["shoulder_z"]+.006,TOL["bearing_z_mm"],TOL["bearing_xy_mm"],TOL["bearing_tilt_deg"]),
                seated(r,"washer",h["washer_z"],TOL["hardware_z_mm"],TOL["washer_xy_mm"],TOL["hardware_tilt_deg"]),
                r.get("thread")=="engaged" and abs(r.get("nut_loosened_deg",1e6))<=TOL["nut_tight_deg"] and
                seated(r,"collar",h["collar_z"],TOL["hardware_z_mm"],TOL["collar_xy_mm"],TOL["hardware_tilt_deg"]) and seated(r,"nut",h["collar_z"]+.010,TOL["hardware_z_mm"],TOL["collar_xy_mm"],TOL["hardware_tilt_deg"]),
                bool(r.get("snap")) and seated(r,"dust_cap",h["cap_z"],TOL["hardware_z_mm"],TOL["cap_xy_mm"],TOL["hardware_tilt_deg"])]
    valid_force=True
    valid_care=True
    floor_window=[]
    def sustained(window, above):
        window.append(above)
        if len(window)<3: return set()
        a,b,c=window
        window.pop(0)
        return (a & b) | (a & c) | (b & c)
    cap_peak=washer_peak=press_peak=wrong_peak=crush_time=hold_best=0.
    recent=[]
    good_ticks=over_ticks=0
    torqued=False
    best_min=best_max=0.
    held_min=held_max=0.
    with (ep/"trace.jsonl").open() as f:
        for line in f:
            if not line.strip(): continue
            r=json.loads(line); t=r["t"]
            if not PARTS.issubset(r["parts"]):
                return {"success":False,"predicates":{"parts_present":{"ok":False}},"stages":stages,"tolerances":TOL}
            final=final_conditions(r)
            loosened |= r.get("nut_loosened_deg",0)>=TOL["nut_loose_deg"]
            p=r["parts"]["collar"]["pos"]
            dish_ok=(loosened and all(abs(p[i]-dish["center_xy"][i])*1000<=TOL["dish_xy_mm"][i] for i in (0,1))
                     and abs(p[2]-dish["top_z"])<=TOL["dish_z_mm"]/1000)
            removed=[dist(r["parts"][k]["pos"],xy)>=TOL["removed_axis_mm"]/1000 for k in ("dust_cap","washer")]
            # Torque is measured on the nut about its own axis. Certification
            # is lost if the nut subsequently turns away from the stop.
            required=("nut_tightening_Nm","washer_load_N","cap_held_tilt_deg","cap_cracked","cap_press_N")
            valid_care &= all(key in r for key in required)
            cap_peak=max(cap_peak,r.get("cap_held_tilt_deg",0.))
            tau=r.get("nut_tightening_Nm",0.)
            at_stop=r.get("thread")=="engaged" and abs(r.get("nut_loosened_deg",1e6))<=TOL["at_stop_deg"]
            if not at_stop:
                torqued=False
            if at_stop and final[2] and final[3] and stage>=6 and TOL["tightening_Nm"][0]<=tau<=TOL["tightening_Nm"][1]:
                if good_ticks==0: held_min=held_max=tau
                held_min,held_max=min(tau,held_min),max(tau,held_max)
                good_ticks+=1
                if good_ticks/30 >= TOL["torque_hold_s"]:
                    torqued=True
                if good_ticks/30>hold_best:
                    hold_best=good_ticks/30
                    best_min,best_max=held_min,held_max
            else: good_ticks=0
            over_ticks = over_ticks+1 if loosened and at_stop and tau>TOL["tightening_Nm"][1] else 0
            crush_time=max(crush_time,over_ticks/30)
            recent.append((r.get("washer_load_N",0.),r.get("cap_press_N",0.),
                           max(0.,tau) if not loosened and at_stop else 0.))
            if len(recent)>3: recent.pop(0)
            if len(recent)==3:
                washer,press,wrong=[sorted(column)[1] for column in zip(*recent)]
                washer_peak=max(washer_peak,washer)
                press_peak=max(press_peak,press)
                wrong_peak=max(wrong_peak,wrong)
            final.insert(4,torqued)
            progression=[removed[0] and not r.get("snap",True),
                         dish_ok, removed[1], *final]
            if stage<len(progression) and progression[stage]:
                stages[stage].update(ok=True,t=t);stage+=1
            floor_now=set()
            for pair,v in r["contacts"].items():
                names=set(pair.split("|"))
                if "floor" in names and PARTS & names:
                    valid_force &= "N" in v
                    if v.get("N",0.)>TOL["floor_force_N"]: floor_now.add(pair)
            floor.update(sustained(floor_window,floor_now))
            valid_force &= "inner_ring_axial_impulse_Ns" in r
            # Mean force of each 1/30 s row, median of three rows: a one-step contact spike does not count.
            # The wrist reading is only reported: it does not feel friction, which loads this ring too.
            forces.append((r.get("inner_ring_axial_impulse_Ns",0.)*3/TOL["force_window_s"],r.get("wrist_N"),t))
            if len(forces)>3: forces.pop(0)
            load=sorted(forces,key=lambda f:f[0])[1] if len(forces)==3 else (0.,)
            if load[0]>max_load: max_load,peak_wrist,peak_at=load
            tail.append((r,final))
            while tail and tail[0][0]["t"]<t-TOL["hold_s"]-1e-4: tail.pop(0)
    preds={}
    for st in stages[:-1]: preds[st["name"]]={"ok":st["ok"],"first_t":st["t"]}
    if not tail: return {"success":False,"predicates":{"record":{"ok":False}},"stages":stages,"tolerances":TOL}
    start=tail[0][0]; end=tail[-1][0]; span=end["t"]-start["t"]
    for i,k in enumerate(STAGES[3:-1]):
        preds[k]["ok"] &= all(final[i] for _,final in tail)
    travel=angle=0.; touches=set(); vac=False
    contact_window=[]
    for r,_ in tail:
        contact_now=set()
        vac |= bool(r.get("vacuum") or r.get("attached"))
        for pair,c in r["contacts"].items():
            names=set(pair.split("|"))
            if names & PARTS and any(n.startswith(("tool:","robot:")) for n in names):
                valid_force &= "N" in c
                if c.get("N",0.)>TOL["released_force_N"]: contact_now.add(pair)
        if r.get("washer_load_N",0.)>TOL["released_force_N"]: contact_now.add("washer handling")
        touches.update(sustained(contact_window,contact_now))
        for k in PARTS:
            a,b=r["parts"][k],start["parts"][k]
            travel=max(travel,1000*math.dist(a["pos"],b["pos"]))
            qa,qb=a["quat_wxyz"],b["quat_wxyz"]
            dot=abs(sum(v*w for v,w in zip(qa,qb)))/(math.hypot(*qa)*math.hypot(*qb))
            angle=max(angle,2*math.degrees(math.acos(min(1.,dot))))
    preds["released and still"]={"ok":span>=TOL["hold_s"]-1e-4 and not touches and not vac and travel<=TOL["motion_mm"] and angle<=TOL["motion_deg"],
                                "seconds":round(span,4),"max_motion_mm":round(travel,4),"max_rotation_deg":round(angle,3),"contacts":sorted(touches)}
    preds["inner ring load"]={"ok":valid_force and max_load<=TOL["inner_ring_N"],"max_0p1s_median_N":round(max_load,3),"wrist_N_then":peak_wrist,"time_s":peak_at}
    preds["hardware measurements"]={"ok":bool(valid_care)}
    preds["cap intact"]={"ok":not end.get("cap_cracked", True) and cap_peak<=TOL["cap_tilt_deg"] and press_peak<=TOL["cap_press_N"],
                         "peak_held_tilt_deg":round(cap_peak,3),"max_press_N":round(press_peak,3)}
    preds["washer intact"]={"ok":washer_peak<=TOL["washer_N"],"max_0p1s_median_N":round(washer_peak,3)}
    preds["loosening stop intact"]={"ok":wrong_peak<=TOL["wrong_stop_Nm"],"max_0p1s_median_Nm":round(wrong_peak,3)}
    preds["bearing uncrushed"]={"ok":crush_time<=TOL["crush_s"],"longest_overload_s":round(crush_time,4)}
    preds["nut at its torque"].update(longest_hold_s=round(hold_best,4),range_Nm=[best_min,best_max])
    preds["nothing on floor"]={"ok":not floor,"contacts":sorted(floor)}
    bodies=audit.get("parts",{}); joints=audit.get("joints_referencing_parts",[])
    preds["physics_integrity"]={"ok":set(bodies)==PARTS and all(not a["kinematic"] and not a["gravity_disabled"] and a.get("rigid_body_enabled",True) for a in bodies.values())
                                and all(j.get("declared") and (j.get("kind")!="suction" or not j.get("enabled")) for j in joints)}
    success=all(p["ok"] for p in preds.values())
    stages[-1].update(ok=success,t=end["t"] if success else None)
    return {"success":success,"predicates":preds,"stages":stages,"tolerances":TOL,"final_time_s":end["t"]}

if __name__=="__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=1))
    sys.exit(0 if result["success"] else 1)
