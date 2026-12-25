"""Batch transfer measured at 30 Hz. No solution, action, or tool identity is used."""
import json
import math
import sys
from pathlib import Path

NAMES = {f"sample_{i:02d}" for i in range(25)}
TOL = dict(red_spread_mm=5., initial_mm=2.5, blue_shift_mm=4., seat_xy_mm=7.5,
           seat_z_mm=1., upright_deg=5., release_N=.005, stable_s=1.,
           speed_mm_s=3., angular_rad_s=.05, frame_gap_s=.04)
STAGES = ("five clear together","five seated","done")


def geometry(part, half, cap):
    pos = part["pos"]
    w,x,y,z = part["quat_wxyz"]
    if len(pos)!=3 or not all(math.isfinite(v) for v in (*pos,w,x,y,z)):
        raise ValueError("nonfinite pose")
    q = w*w+x*x+y*y+z*z
    if q <= 0: raise ValueError("invalid quaternion")
    axis = (2*(x*z+w*y)/q, 2*(y*z-w*x)/q, 1-2*(x*x+y*y)/q)
    base = tuple(p-half*u for p,u in zip(pos,axis))
    top = tuple(p+(half+cap)*u for p,u in zip(pos,axis))
    return base,top,axis[2]


def at_rest(before, after, dt):
    """Compare successive recorded poses. q and -q describe the same rotation."""
    if math.dist(before["pos"],after["pos"])*1000 > TOL["speed_mm_s"]*dt:
        return False
    a,b = before["quat_wxyz"],after["quat_wxyz"]
    na,nb = math.hypot(*a),math.hypot(*b)
    a = tuple(x/na for x in a)
    b = tuple(x/nb for x in b)
    # Shortest rotation via the shorter of the two unit-quaternion chords.
    chord = min(math.dist(a,b), math.dist(a,tuple(-x for x in b)))
    turn = 4*math.asin(chord/2)
    return turn <= TOL["angular_rad_s"]*dt


def intermediate_rest(row, reds, previous, dt):
    """Rest against an external surface without any connection to the carrier."""
    linked={n:set() for n in reds}
    carried={row["attached"]} & reds
    external=set()
    for pair, contact in row["contacts"].items():
        if contact["F"]<=0: continue
        a,b=pair.split("|")
        for n,other in ((a,b),(b,a)):
            if n not in reds: continue
            if other in reds: linked[n].add(other)
            elif other.startswith(("tool:", "robot:")): carried.add(n)
            else: external.add(n)
    pending=list(carried)
    while pending:
        n=pending.pop()
        for j in linked[n]-carried:
            pending.append(j)
            carried.add(j)
    for n in sorted(external-carried):
        if previous is not None and at_rest(previous[n],row["parts"][n],dt):
            return n
    return None


def score(s, rows, audit):
    reds = set(s["targets"])
    blues = NAMES-reds
    if (len(reds)!=5 or set(s["wells"])!=NAMES or set(s["seats"])!=reds or not reds<=NAMES):
        raise ValueError("inconsistent batch")
    rigid = audit["parts"]
    physics = (set(rigid)==NAMES and all(p["rigid_body_enabled"] and not p["kinematic"] and
        not p["gravity_disabled"] for p in rigid.values()) and
        audit["pose_writes_to_parts_after_reset"]==0 and
        all(j["declared"] and j["kind"]=="suction" and not j["enabled"]
            for j in audit["joints_referencing_parts"]))
    half,cap = s["body_h"]/2,s["cap_h"]
    floor,deck = s["floor_z"],s["deck_z"]
    goals = tuple(s["seats"].values())
    home = {n:((*s["wells"][n],floor),(*s["wells"][n],floor+2*half+cap)) for n in NAMES}
    max_shift=max_spread=0.
    shift_bad=spread_bad=return_bad=None
    cleared=seated=since=prev=arrival=None
    previous=None
    transfer_peak=0.
    first_rest=resting_part=first_split=first_low=None
    hold_cos = math.cos(math.radians(TOL["upright_deg"]))
    for row in rows:
        t = row["t"]
        if not math.isfinite(t) or (prev is not None and not 0<t-prev<=TOL["frame_gap_s"]):
            raise ValueError("incomplete trace")
        parts = row["parts"]
        if set(parts)!=NAMES: raise ValueError("part set changed")
        geo = {n:geometry(parts[n],half,cap) for n in NAMES}
        if prev is None and any(math.dist(geo[n][k],home[n][k])*1000>TOL["initial_mm"]
                                for n in NAMES for k in (0,1)):
            raise ValueError("inconsistent start")
        dt = t-prev if prev is not None else None
        shift = 1000*max(math.dist(geo[n][k],home[n][k]) for n in blues for k in (0,1))
        max_shift = max(max_shift,shift)
        if shift>TOL["blue_shift_mm"]+1e-8 and shift_bad is None: shift_bad=t
        z = [geo[n][0][2] for n in reds]
        spread = (max(z)-min(z))*1000
        if cleared is None and min(z)>deck:
            cleared=t
        occupied=set()
        mouths=set()
        for n in reds:
            base,_,axis_z = geo[n]
            distance,k = min((math.dist(base[:2],xy),k) for k,xy in enumerate(goals))
            if distance<=s["receiver_width"]/2+1e-11:
                mouths.add(k)
            if (distance*1000<=TOL["seat_xy_mm"]+1e-8 and
                    abs(base[2]-floor)*1000<=TOL["seat_z_mm"]+1e-8 and axis_z>=hold_cos):
                occupied.add(k)
        # A brief flyover cannot close the check early. Commit the accumulated
        # history up to the start of the final continuous alignment interval.
        transfer_peak=max(transfer_peak,spread)
        if first_split is None and spread>TOL["red_spread_mm"]+1e-8:
            first_split=t
        if cleared is not None:
            if min(z)<=deck and first_low is None:
                first_low=t
            if first_rest is None:
                part=intermediate_rest(row,reds,previous,dt)
                if part is not None:
                    first_rest,resting_part=t,part
        if len(mouths)<5 or cleared is None:
            arrival=None
        if arrival is None:
            max_spread=transfer_peak
            spread_bad=first_split
            return_bad=first_low
            rest_bad,rest_name=first_rest,resting_part
            if len(mouths)==5 and cleared is not None and min(z)>deck:
                arrival=t
        placed = arrival is not None and len(occupied)==5
        if placed and seated is None: seated=t
        free = row["attached"] is None
        for pair,contact in row["contacts"].items():
            a,b=pair.split("|")
            if not math.isfinite(contact["F"]):raise ValueError("invalid contact")
            if (a in NAMES and b.startswith(("tool:","robot:")) or
                b in NAMES and a.startswith(("tool:","robot:"))) and contact["F"]>TOL["release_N"]:
                free=False
        still = (placed and free and previous is not None and
                 all(at_rest(previous[n],parts[n],dt) for n in NAMES))
        prev,previous = t,parts
        if not (placed and free and still):
            since=None
        elif since is None:
            since=t
    if prev is None: raise ValueError("empty trace")
    predicates = dict(physics_integrity=dict(ok=physics),
        blue_undisturbed=dict(ok=shift_bad is None,max_mm=max_shift,first_violation_s=shift_bad),
        simultaneous=dict(ok=cleared is not None and spread_bad is None,max_spread_mm=max_spread,first_violation_s=spread_bad),
        direct_transfer=dict(ok=arrival is not None and return_bad is None,first_violation_s=return_bad,arrival_s=arrival),
        no_intermediate_rest=dict(ok=rest_bad is None,first_violation_s=rest_bad,part=rest_name),
        five_seated=dict(ok=placed,occupied=len(occupied)),
        released_and_still=dict(ok=since is not None and prev-since+1e-5>=TOL["stable_s"],since_s=since))
    success=all(v["ok"] for v in predicates.values())
    return dict(success=success,predicates=predicates,tolerances=TOL,
                stages=[dict(name=name,ok=t is not None,t=t)
                        for name,t in zip(STAGES,(cleared if first_split is None or cleared is not None and first_split>cleared else None,seated if spread_bad is None and return_bad is None and rest_bad is None else None,prev if success else None))])


def verify(record_dir):
    p=Path(record_dir)
    try:
        with (p/"trace.jsonl").open() as trace:
            return score(json.loads((p/"scene_spec.json").read_bytes()),
                         (json.loads(line) for line in trace if line.strip()),
                         json.loads((p/"audit.json").read_bytes()))
    except (OSError, KeyError, IndexError, ValueError, TypeError, OverflowError) as exc:
        return dict(success=False,predicates={"record":dict(ok=False,reason=str(exc))},
                    tolerances=TOL,stages=[dict(name=n,ok=False,t=None) for n in STAGES])


if __name__ == "__main__":
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
