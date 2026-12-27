"""Continuous rail registration and measured load history, independent of the chosen tool."""
import math
import sys
import json
from pathlib import Path

STAGES=["on the bridge","across the gap","on green rails","done"]
TOL=dict(frame_gap_s=.040,support_break_s=.10,free_mm=16.,patch_drift_mm=8.,
         sole_surface_mm=1.5,sole_plan_mm=1.,below_mm=6.,above_mm=12.,
         parked_height_mm=3.,hold_s=1.,still_mm_s=5.,still_rad_s=.10)
EPS=1.e-9


def number(q):
    if type(q) not in (int,float) or not math.isfinite(q):
        raise ValueError("invalid measurement")
    return q


def vector(q,n=3):
    if len(q)!=n:
        raise ValueError("incomplete vector")
    return tuple(number(t) for t in q)


def rotation(q):
    w,x,y,z=vector(q,4)
    k=2./(w*w+x*x+y*y+z*z)
    return ((1-k*(y*y+z*z),k*(x*y-w*z),k*(x*z+w*y)),
            (k*(x*y+w*z),1-k*(x*x+z*z),k*(y*z-w*x)),
            (k*(x*z-w*y),k*(y*z+w*x),1-k*(x*x+y*y)))


def integrity(a):
    p=a["parts"]["cart"]
    return (p["rigid_body_enabled"] is True and p["kinematic"] is False
            and p["gravity_disabled"] is False and set(a["parts"])=={"cart"}
            and a["joints_referencing_parts"]==[] and a["pose_writes_to_parts_after_reset"]==0)


def registration(s,center,R):
    ok=R[0][0]>0 and R[2][2]>0
    parked=True
    worst_y=high=low=0.
    for rail in s["rail_pair"]:
        for sign in (-1.,1.):
            a,b,c=sign*s["half_wheelbase"],rail["y"],s["bottom"]
            x,y,z=(o+u*a+v*b+w*c for o,(u,v,w) in zip(center,R))
            dy=abs(y-rail["y"])
            f=max(0.,min(1.,(x-rail["start_end"])/(rail["finish_start"]-rail["start_end"])))
            dz=1000.*(z-rail["start_z"]-f*(rail["finish_z"]-rail["start_z"]))
            ok = ok and (abs(x)<=s["rail_end"]+EPS and dy<=rail["width"]/2+EPS
                         and -TOL["below_mm"]-EPS<=dz<=TOL["above_mm"]+EPS)
            # Entire longitudinal shoe projection, including the bevels, must clear the broken edge.
            x0=x-s["toe"]*abs(R[0][0])-s["shoe_width"]*.5*abs(R[0][1])+min(0.,R[0][2]*(-.026-c))
            parked = parked and x0>=rail["finish_start"]-EPS and abs(z-rail["finish_z"])*1000<=TOL["parked_height_mm"]+EPS
            worst_y=max(worst_y,1000.*dy)
            high=max(high,dz)
            low=min(low,dz)
    return ok,parked,worst_y,low,high


def score(s,rows,audit):
    if s["task"]!="bridge-the-instrument-cart" or not rows:
        raise ValueError("missing trial")
    times=[number(r["t"]) for r in rows]
    if not all(0<b-a<=TOL["frame_gap_s"] for a,b in zip(times,times[1:])):
        raise ValueError("trace gap")
    sides=("near","far")
    previous={};last={};loaded=set()
    entry=across=parked=off=unloaded=failed_hold=not_parked=None
    free_s=free_x=highest=lowest=side_error=drift=speed=spin=0.
    for i,(t,row) in enumerate(zip(times,rows)):
        if set(row["parts"])!={"cart"}:
            raise ValueError("wrong workpieces")
        part=row["parts"]["cart"]
        c=tuple(a-b for a,b in zip(vector(part["pos"]),s["origin"]))
        if not i:
            if c[0]+s["half_wheelbase"]+s["toe"]>=min(r["start_end"] for r in s["rail_pair"]):
                raise ValueError("cart must start on the blue rails")
            last={k:(t,c[0]) for k in sides}
        good,green,dev,lo,hi=registration(s,c,rotation(part["quat_wxyz"]))
        side_error=max(side_error,dev)
        lowest=min(lowest,lo)
        highest=max(highest,hi)
        if not good and off is None:off=t
        tail=times[-1]-t<=TOL["hold_s"]+EPS
        d=number(row["support_drift_m"])
        if d<drift:raise ValueError("carrier history reset")
        drift=d
        for side in sides:
            for field in ("loads","green","left","right"):
                k=side+"_"+field
                old=previous.get(k,0)
                now=row[k]
                mask=field in ("left","right")
                if type(now) is not int or now<old or (mask and (now>7 or (old&now)!=old)):
                    raise ValueError("invalid contact history")
                if field=="loads" and now>old:
                    last[side]=(t,c[0])
                if field=="green" and now>old and tail:
                    loaded.add(side)
                previous[k]=now
            dt=t-last[side][0];travel=1000*abs(c[0]-last[side][1])
            free_s=max(free_s,dt)
            free_x=max(free_x,travel)
            if unloaded is None and (dt>TOL["support_break_s"]+EPS or travel>TOL["free_mm"]+EPS):
                unloaded=t
        if entry is None and all((row[k+"_left"]|row[k+"_right"])&1 for k in sides):
            entry=t
        if entry is not None and across is None and all(7 in (row[k+"_left"],row[k+"_right"]) for k in sides):
            across=t
        if across is not None and parked is None and green and good:
            parked=t
        if tail:
            if not green and not_parked is None:not_parked=t
            held=bool(row["attached_count"]) or bool(row["attached"])
            for k,hit in row["contacts"].items():
                pair=k.split("|")
                if "cart" in pair and any(n.startswith(("robot:","tool:")) for n in pair) and number(hit["F"])>0:
                    held=True
            speed=max(speed,1000*math.hypot(*vector(part["linvel"])))
            spin=max(spin,math.hypot(*vector(part["angvel"])))
            if held or speed>TOL["still_mm_s"]+EPS or spin>TOL["still_rad_s"]+EPS:
                failed_hold=t
    long_enough=times[-1]-times[0]>=TOL["hold_s"]-EPS
    checks=dict(physics_integrity=dict(ok=integrity(audit)),
                on_track=dict(ok=off is None,first_off_s=off,lateral_mm=side_error,min_mm=lowest,max_mm=highest),
                supported=dict(ok=unloaded is None,first_break_s=unloaded,longest_s=free_s,longest_mm=free_x),
                stationary_bridge=dict(ok=across is not None and drift*1000<=TOL["patch_drift_mm"]+EPS,
                                       bands={k:v for k,v in previous.items() if k.endswith(("_left","_right"))},
                                       movement_mm=1000*drift),
                on_green=dict(ok=long_enough and parked is not None and loaded==set(sides) and not_parked is None,
                              contact_sides=sorted(loaded),outside_s=not_parked),
                released_and_still=dict(ok=long_enough and failed_hold is None,last_bad_s=failed_hold,
                                        peak_mm_s=speed,peak_rad_s=spin))
    success=all(c["ok"] for c in checks.values())
    stamps=[entry,across,parked,times[-1] if success else None]
    return dict(success=success,predicates=checks,tolerances=TOL,
                stages=[dict(name=k,ok=t is not None,t=t) for k,t in zip(STAGES,stamps)])


def verify(record_dir):
    d = Path(record_dir)
    try:
        return score(json.loads((d/"scene_spec.json").read_bytes()),
                     [json.loads(line) for line in (d/"trace.jsonl").read_text().splitlines() if line.strip()],
                     json.loads((d/"audit.json").read_bytes()))
    except (KeyError,ValueError,TypeError,AttributeError,IndexError,ArithmeticError,OSError) as exc:
        return dict(success=False,predicates={"record":dict(ok=False,reason=str(exc))},tolerances=TOL,
                    stages=[dict(name=k,ok=False,t=None) for k in STAGES])


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
