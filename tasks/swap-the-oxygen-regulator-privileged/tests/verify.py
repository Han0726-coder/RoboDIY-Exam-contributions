"""Grade the recorded physical service sequence, including the settled final assembly."""
import json
import math
import sys
from pathlib import Path
from collections import deque

STAGES = ["bolt released", "yoke clear", "regulator retired", "seal discarded", "seal seated",
          "cap discarded", "regulator seated", "yoke secured", "done"]
TOL = dict(open_deg=720., clear_deg=65., pin_tilt_deg=4., seal_xy_mm=.5, seal_z_mm=.40,
           seal_tilt_deg=2., pin_error_mm=.80, foot_z_mm=.55, foot_tilt_deg=1.5,
           bar_deg=2., tight_deg=15., bar_back_deg=10., bolt_open_deg=360., face_N=24., torque_Nm=5., guard_N=150.,
           stand_displacement_mm=3., stand_tilt_deg=3., floor_N=.5,
           cross_deg=60., catch_tilt_deg=2.5, jam_damage_Nm=2., washer_low_Nm=1.9, washer_high_Nm=3.3, washer_hold_s=.3,
           hold_s=1., linear_mps=.01, angular_rps=.10)
PARTS = ("yoke","old_reg","unit_a","unit_b","cap_a","cap_b","old_seal","new_seal")

def tilt(q):
    w,x,y,z=q
    return math.degrees(math.acos(max(-1.,min(1.,1.-2.*(x*x+y*y)/sum(v*v for v in q)))))

def world_point(body, dx,dy,dz=0.):
    x,y,z=body["pos"]; w,i,j,k=body["quat_wxyz"]
    return (x+(1-2*(j*j+k*k))*dx+2*(i*j-w*k)*dy+2*(i*k+w*j)*dz,
            y+2*(i*j+w*k)*dx+(1-2*(i*i+k*k))*dy+2*(j*k-w*i)*dz,
            z+2*(i*k-w*j)*dx+2*(j*k+w*i)*dy+(1-2*(i*i+j*j))*dz)

def metrics(row, spec, chosen):
    p=row["parts"]; other="b" if chosen=="a" else "a"
    valve=spec["valve"]; cx,cy=valve["center_xy"]; z=valve["top_z"]
    def box_contains(body,dest,marks,w,d,lo,hi):
        bx,by=spec[dest]
        for dx,dy in marks:
            x,y,h=world_point(body,dx,dy)
            if not(abs(x-bx)<=w/2 and abs(y-by)<=d/2 and lo<=h<=hi): return False
        return True
    red=box_contains(p["old_reg"],"red_xy",[(0,0),(-.045,0),(.045,0),(0,-.030),(0,.030)],.133,.105,.801,.816)
    scrap=box_contains(p["old_seal"],"scrap_xy",[(0,0)],.093,.082,.801,.832)   # anywhere between the walls, leaning too
    cap=box_contains(p["cap_"+chosen],"waste_xy",[(0,-.018),(0,.108),(.025,.083),(-.025,.083)],.126,.151,.800,.838)   # inner size + 1 mm: the marks lie 0.3 mm outside the faceted rim
    r=p["new_seal"]; x,y,h=r["pos"]; lat=1000*math.hypot(x-cx,y-cy); dz=1000*(h-.0015-spec["groove_z"])
    seal_tilt=tilt(r["quat_wxyz"]); seal_tilt=min(seal_tilt,180.-seal_tilt)   # both faces of the ring are alike
    seal=lat<=TOL["seal_xy_mm"] and abs(dz)<=TOL["seal_z_mm"] and seal_tilt<TOL["seal_tilt_deg"]
    body=p["unit_"+chosen]; foot_z=1000*(body["pos"][2]-z); foot_tilt=tilt(body["quat_wxyz"])
    holes=[world_point(body,*hole) for hole in spec["holes"][chosen]]
    # Both pin patterns also take their foot half a turn round; only on the first does it then still cover the seal (1 mm off centre, not 12).
    errs=min(([1000*math.hypot(h[0]-cx-pin[0],h[1]-cy-pin[1]) for pin,h in zip(valve["pins"],hs)] for hs in (holes,holes[::-1])),key=max)
    contact_pair="|".join(sorted(("unit_"+chosen,"new_seal")))
    seal_contact=contact_pair in row["contacts"] and row["contacts"][contact_pair]["N"]>.005
    covers=math.hypot(body["pos"][0]-cx,body["pos"][1]-cy)<=.004   # half the foot is 13 mm wide, the ring's radius 9 mm
    down=max(errs)<=TOL["pin_error_mm"] and abs(foot_z)<=TOL["foot_z_mm"] and covers
    fitted=down and foot_tilt<TOL["foot_tilt_deg"] and seal_contact
    bar_back=down and abs(row["yoke_deg"])<=TOL["bar_back_deg"] and row["bolt_deg"]>=TOL["bolt_open_deg"]
    spare=p["unit_"+other]; ref=[*spec["stands"][other],spec["worktop_z"]+.047]
    stand=math.dist(spare["pos"],ref)*1000
    tight=(row["clamped"] and abs(row["yoke_deg"])<=TOL["bar_deg"] and abs(row["bolt_deg"])<=TOL["tight_deg"])
    return {"regulator_retired":{"ok":red}, "seal_discarded":{"ok":scrap},
            "seal_seated":{"ok":seal,"axis_mm":lat,"floor_error_mm":dz,"tilt_deg":seal_tilt},
            "cap_discarded":{"ok":cap and not row["snaps"][chosen]},
            "regulator_seated":{"ok":fitted,"hole_errors_mm":errs,"seal_contact":seal_contact,"height_error_mm":foot_z,"tilt_deg":foot_tilt},
            "yoke_secured":{"ok":tight,"bolt_deg":row["bolt_deg"],"bar_deg":row["yoke_deg"],"bar_back_before_tightening":bar_back},
            "spare_in_stand":{"ok":stand<=TOL["stand_displacement_mm"] and tilt(spare["quat_wxyz"])<TOL["stand_tilt_deg"] and row["snaps"][other],
                              "displacement_mm":stand}}

def verify(ep_dir):
    ep=Path(ep_dir); spec=json.loads((ep/"scene_spec.json").read_text())
    chosen=next(l for l in "ab" if spec["holes"][l]==spec["valve"]["pins"])
    audit=json.loads((ep/"audit.json").read_text())
    stages=[]; win=deque(); loads=deque(maxlen=3); peaks=[0.]*5
    limits=[TOL["face_N"],TOL["torque_Nm"],TOL["guard_N"]]
    maximum_turn=0.; floor=set(); worst_tilt=0.; spare_ok=True; spare_disp=0.
    thread_intact=washer_intact=True
    thread_started=False; washer_set=False; dwell=best_dwell=washer_peak=jam_peak=0.
    floor_history=deque(maxlen=3)
    prev=None; t=None; withdrew=False; bar_back=False; seated=False
    for line in (ep/"trace.jsonl").open():
        if not line.strip(): continue
        row=json.loads(line); t=row["t"]; parts=row["parts"]
        if prev is None:
            missing=sorted({"thread_state","thread_intact","washer_intact","washer_set",
                            "closing_median_Nm","washer_bearing","washer_median_Nm"}-row.keys())
            if missing:
                return {"success":False,"predicates":{"record":{"ok":False,"missing":missing}},
                        "stages":[],"tolerances":TOL}
        final=metrics(row,spec,chosen)
        state=row["thread_state"]; closing=row["closing_median_Nm"]
        if state=="jammed": jam_peak=max(jam_peak,closing)
        thread_intact &= row["thread_intact"]
        washer_intact &= row["washer_intact"]
        if state in ("loose","search","jammed","caught"):
            thread_started=False
        if state=="started": thread_started=True
        if state=="seated" and row["washer_bearing"]:
            washer=row["washer_median_Nm"]
            washer_peak=max(washer_peak,washer)
            washer_intact &= washer<=TOL["washer_high_Nm"]
            dt=min(1./30,max(0.,t-prev["t"])) if prev else 0.
            dwell=dwell+dt if final["regulator_seated"]["ok"] and TOL["washer_low_Nm"]<=washer<=TOL["washer_high_Nm"] else 0.
            best_dwell=max(best_dwell,dwell)
            washer_set |= dwell+1e-4>=TOL["washer_hold_s"]
        else:
            dwell=0.
            if state!="seated": washer_set=False
        maximum_turn=max(maximum_turn,row["bolt_deg"])
        # The bolt must be tightened onto the bar, not the bar pushed under a tight bolt.
        yoke=final["yoke_secured"]; bar_back|=yoke["bar_back_before_tightening"]
        yoke.update(ok=yoke["ok"] and bar_back,bar_back_before_tightening=bar_back)
        seated|=final["regulator_seated"]["ok"]   # whatever is still to be put away
        conditions=[row["bolt_deg"]>=TOL["open_deg"] and not row["clamped"],
                    abs(row["yoke_deg"])>=TOL["clear_deg"] and not row["clamped"]]
        conditions.extend(final[k]["ok"] for k in ("regulator_retired","seal_discarded","seal_seated","cap_discarded","regulator_seated","yoke_secured"))
        if len(stages)<len(conditions) and conditions[len(stages)]:
            stages.append({"name":STAGES[len(stages)],"ok":True,"t":t})
        retired=parts["old_reg"]
        if retired["pos"][2]>spec["valve"]["top_z"]+.016: withdrew=True
        if not withdrew: worst_tilt=max(worst_tilt,tilt(retired["quat_wxyz"]))
        spare_ok &= final["spare_in_stand"]["ok"]; spare_disp=max(spare_disp,final["spare_in_stand"]["displacement_mm"])
        guard=0.; floor_row=set(); release=not row["attached"] and not row["vacuum"]
        for pair,c in row["contacts"].items():
            a,b=pair.split("|"); robot=a.startswith(("robot:","tool:")) or b.startswith(("robot:","tool:"))
            if robot and c["F"]>0 and (a in PARTS or b in PARTS or "bolt" in (a,b)): release=False   # 0: near, not touching
            if robot and "guard" in (a,b): guard+=c["N"]
            if "floor" in (a,b) and (a in PARTS or b in PARTS) and c["N"]>TOL["floor_N"]: floor_row.add(pair)
        floor_history.append(floor_row)
        if len(floor_history)==3:
            a,b,c=floor_history; floor.update((a&b)|(a&c)|(b&c))
        wrist=row["wrist_N"]   # opposed contacts of a tight socket cancel at the wrist: the smaller number is the push
        loads.append((row["face_load_N"],row["bolt_torque_Nm"] if seated else 0.,min(guard,wrist),guard,wrist if guard else 0.))
        if len(loads)==3:
            for i,triplet in enumerate(zip(*loads)): peaks[i]=max(peaks[i],sorted(triplet)[1])
        linear=angular=0.
        if prev is not None:
            dt=max(t-prev["t"],1e-6)
            for k in PARTS:
                a=prev["parts"][k]; b=parts[k]; linear=max(linear,math.dist(a["pos"],b["pos"])/dt)
                q=a["quat_wxyz"]; u=b["quat_wxyz"]
                dot=abs(sum(x*y for x,y in zip(q,u)))/math.sqrt(sum(x*x for x in q)*sum(x*x for x in u))
                angular=max(angular,2*math.acos(min(1.,dot))/dt)
        still=linear<TOL["linear_mps"] and angular<TOL["angular_rps"]
        win.append((t,release,still,all(v["ok"] for v in final.values())))
        while win[0][0]<t-TOL["hold_s"]-1e-4: win.popleft()
        prev=row
    if t is None: return {"success":False,"predicates":{"record":{"ok":False}},"stages":[],"tolerances":TOL}
    final["spare_in_stand"].update(ok=spare_ok,max_displacement_mm=spare_disp)
    final["bolt_released"]={"ok":maximum_turn>=TOL["open_deg"],"maximum_deg":maximum_turn}
    final["straight_removal"]={"ok":withdrew and worst_tilt<TOL["pin_tilt_deg"],"tilt_deg":worst_tilt}
    for name,peak,limit in zip(("seal_face_protected","tightening_torque","guard_load"),peaks,limits):
        final[name]={"ok":peak<=limit,"peak_median":peak,"limit":limit}
    final["guard_load"].update(peak_median_contact_N=peaks[3],peak_median_wrist_N=peaks[4])
    final["thread_started"]={"ok":thread_started}
    final["thread_intact"]={"ok":thread_intact,"peak_jammed_tightening_Nm":jam_peak}
    final["washer_tightened"]={"ok":washer_set and row["washer_set"],"longest_hold_s":best_dwell}
    final["washer_intact"]={"ok":washer_intact,"peak_seated_tightening_Nm":washer_peak}
    final["ordered_stages"]={"ok":len(stages)==len(STAGES)-1,"completed":len(stages)}
    final["released"]={"ok":all(w[1] for w in win)}
    final["still"]={"ok":all(w[2] for w in win)}
    final["final_hold"]={"ok":t-win[0][0]>=TOL["hold_s"]-.035 and all(w[3] for w in win),"span_s":t-win[0][0]}
    final["nothing_dropped"]={"ok":not floor,"floor_contacts":sorted(floor)}
    bodies=audit.get("parts",{}); js=audit.get("joints_referencing_parts",[])
    final["physics_integrity"]={"ok":all(k in bodies and not bodies[k]["kinematic"] and not bodies[k]["gravity_disabled"] and bodies[k].get("rigid_body_enabled",True) for k in PARTS) and all(j["declared"] for j in js) and audit.get("pose_writes_to_parts_after_reset")==0}
    success=all(v["ok"] for v in final.values())
    stages.extend({"name":name,"ok":False,"t":None} for name in STAGES[len(stages):-1])
    stages.append({"name":"done","ok":success,"t":t if success else None})
    return dict(success=success,predicates=final,stages=stages,tolerances=TOL,final_time_s=t)

if __name__=="__main__":
    result=verify(sys.argv[1]); print(json.dumps(result,indent=2)); sys.exit(0 if result["success"] else 1)
