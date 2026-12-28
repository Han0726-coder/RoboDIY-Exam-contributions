"""Check a synchronized rail changeover and a supported guard from the recorded physics."""
import json
import math
import sys
from statistics import median
from pathlib import Path

TOL = dict(mark_mm=2.5, sync_mm=2.5, line_mm=3., reverse_mm=2., turn_deg=3., hold_s=1.,
           still_mm_s=3., still_rad_s=.05, released_N=.5, frame_gap_s=.04,
           seat_xy_mm=3., seat_z_mm=1.5, seat_deg=2., support_N=.1,
           guard_push_N=.5, push_window_frames=5)
STAGES = ['stops moving', 'inspection pattern', 'marks reached', 'guard seated', 'done']
NAMES = ['amber','blue','green','magenta','white']


ALL_PARTS = NAMES + ["guard"]


def released(row):
    for pair, report in row['contacts'].items():
        if set(pair.split('|')).intersection(ALL_PARTS) and ('tool:' in pair or 'robot:' in pair):
            if report['F'] > TOL['released_N']:
                return False
    return not row['attached']


def still(row):
    return all(math.hypot(*p['linvel'])*1000 <= TOL['still_mm_s'] and
               math.hypot(*p['angvel']) <= TOL['still_rad_s'] for p in
               (row['parts'][n] for n in ALL_PARTS))


def turned(a, b):
    """Angle in degrees between two orientations (unit quaternions)."""
    chord = min(math.dist(a, b), math.dist(a, [-v for v in b]))
    return math.degrees(4*math.asin(min(1., chord/2)))


def guard_pose(guard, seat):
    xyz = guard["pos"]
    q = guard["quat_wxyz"]
    if len(xyz) != 3 or len(q) != 4 or not all(map(math.isfinite, (*xyz, *q))):
        raise ValueError("invalid guard pose")
    norm = math.hypot(*q)
    if abs(norm-1) > .001:
        raise ValueError("invalid guard orientation")
    err = [1000*abs(x-t) for x,t in zip(xyz, seat)]
    angle = turned([v/norm for v in q], [1., 0., 0., 0.])
    return (max(err[:2]) <= TOL["seat_xy_mm"] + 1e-9 and err[2] <= TOL["seat_z_mm"] + 1e-9
            and angle <= TOL["seat_deg"] + 1e-9)


def push(row, other):
    key = "|".join(sorted(["guard", other]))
    if key not in row["contacts"]:
        return 0.
    force = row["contacts"][key]["N"]
    if not math.isfinite(force) or force < 0:
        raise ValueError("invalid contact force")
    return force


def advance(previous, origin, destination, measured):
    """Least reachable shared fraction on a leg. None denotes no feasible history."""
    if previous is None:
        return None
    lo, hi = previous, 1.
    for a, b, x in zip(origin, destination, measured):
        u = (x-a)/(b-a)
        width = TOL['sync_mm']*.001/abs(b-a)
        lo, hi = max(lo, u-width), min(hi, u+width)
    return min(lo, 1.) if lo <= hi + 1e-9 else None


def score(spec, rows, audit):
    start, target = spec['starts'], spec['targets']
    travel = [b-a for a,b in zip(start,target)]
    parts = audit['parts']
    joints = audit['joints_referencing_parts']
    expected = {'/World/Cell/Guides/'+name for name in NAMES}
    integrity = (set(parts)==set(ALL_PARTS) and audit['pose_writes_to_parts_after_reset']==0 and all(not p['kinematic'] and not p['gravity_disabled']
                 and p['rigid_body_enabled'] for p in parts.values()) and
                 all(j['declared'] and (j['kind']!='suction' or not j['enabled']) for j in joints) and
                 {j['path'] for j in joints if j['enabled']}==expected)
    times = [r['t'] for r in rows]
    seat = spec["guard_seat"]
    if len(seat) != 3 or not all(map(math.isfinite, seat)):
        raise ValueError("invalid guard seat")
    if not rows or math.dist(rows[0]["parts"]["guard"]["pos"], spec["guard_start"]) > .002:
        raise ValueError("guard did not start in the tray")
    seat_stage = seat_bad = load_bad = None
    support = {"SeatLeft": [], "SeatRight": []}
    loads = []
    peak_push = 0.
    if len(start)!=5 or len(target)!=5 or spec['names']!=NAMES or any(abs(d)<1e-6 for d in travel):
        raise ValueError('invalid rail geometry')
    if not rows or not all(0 < b-a <= TOL['frame_gap_s'] for a,b in zip(times,times[1:])):
        raise ValueError('empty or discontinuous trace')
    mid = spec['checkpoints']
    # The turning posts have an inspection tick strictly outside their endpoint interval.
    if len(mid) != 5 or not all(math.isfinite(c) for c in mid):
        raise ValueError('invalid inspection pattern')
    if not (mid[0] < target[0] < start[0] and target[1] > start[1]
            and (mid[1] > target[1] or mid[1] < start[1])
            and start[2] < target[2] < mid[2]
            and all(start[i] < mid[i] < target[i] for i in (3, 4))):
        raise ValueError('invalid inspection geometry')
    # Both histories may be possible near the short ticks. Keep the least
    # feasible fraction for each leg until a later sample resolves the ambiguity.
    first, second = 0., None
    sync_failure = None
    begin = inspection = end = None
    last_bad = None
    max_error = 0.
    for k,r in enumerate(rows):
        on_frame = guard_pose(r["parts"]["guard"], seat)
        loads.append(max(push(r, n) for n in NAMES))
        if len(loads) >= TOL["push_window_frames"]:
            force = median(loads[-TOL["push_window_frames"]:])
            peak_push = max(peak_push, force)
            if force > TOL["guard_push_N"] and load_bad is None:
                load_bad = r["t"]
        x = [r['parts'][n]['pos'][1 if n=='blue' else 0] for n in NAMES]
        if not all(math.isfinite(v) for v in x+list(r['hand_pos'])):
            raise ValueError('nonfinite pose')
        diff = [v-a for v,a in zip(x,start)]
        error = max(abs(v-b) for v,b in zip(x,target))*1000
        if k==0 and max(map(abs,diff))*1000 > TOL['mark_mm']:
            raise ValueError('initial positions disagree')
        if begin is None and max(map(abs,diff))*1000 > TOL['mark_mm']:
            begin = k
        first = advance(first, start, mid, x)
        second = advance(second, mid, target, x)
        if first is not None and max(abs(v-c) for v,c in zip(x,mid))*1000 <= TOL['sync_mm']+1e-9:
            second = 0.
            if inspection is None:
                inspection = k
        if first is None and second is None and sync_failure is None:
            sync_failure = r['t']
        if end is None and error<=TOL['mark_mm']+1e-9:
            end=k
        if end is not None and seat_stage is None and on_frame and error <= TOL["mark_mm"]+1e-9:
            seat_stage = k
        if times[-1]-r['t'] <= TOL['hold_s']+1e-5:
            for side in support:
                support[side].append(push(r, side))
            if not on_frame:
                seat_bad = r["t"]
            max_error=max(max_error,error)
            if error>TOL['mark_mm']+1e-9 or not released(r) or not still(r):
                last_bad=r['t']
    stroke = begin is not None and end is not None and end>begin
    lateral = retreat = turn = 0.
    if stroke:
        a=rows[begin]['hand_pos']
        vec=[v-w for v,w in zip(rows[end]['hand_pos'],a)]
        length=math.hypot(*vec)
        if length<=1e-8:
            stroke=False
        else:
            forward=0.
            for row in rows[begin:end+1]:
                delta=[v-w for v,w in zip(row['hand_pos'],a)]
                along=sum(x*y for x,y in zip(delta,vec))/length
                lateral=max(lateral,1000*math.sqrt(max(0.,sum(x*x for x in delta)-along*along)))
                retreat=max(retreat,1000*(forward-along))
                forward=max(forward,along)
                turn=max(turn,turned(rows[begin]['hand_quat'],row['hand_quat']))
            stroke=lateral<=TOL['line_mm'] and retreat<=TOL['reverse_mm'] and turn<=TOL['turn_deg']
    medians = {name: median(values) for name, values in support.items()}
    preds={
        "guard_unloaded_posts":{"ok":load_bad is None, "first_violation_s":load_bad, "peak_median_N":peak_push},
        "guard_seated":{"ok":seat_stage is not None and seat_bad is None and
                        min(medians.values()) >= TOL["support_N"],
                        "support_median_N":medians, "last_pose_violation_s":seat_bad},
        "physics_integrity":{"ok":integrity},
        "coordinated":{"ok":second is not None,"first_violation_s":sync_failure},
        "one_stroke":{"ok":stroke,"lateral_mm":lateral,"reverse_mm":retreat,"turn_deg":turn},
        "released_on_marks":{"ok":times[-1]-times[0]>=TOL['hold_s'] and last_bad is None,
                             "max_error_mm":max_error,"last_violation_s":last_bad}}
    success=all(p['ok'] for p in preds.values())
    stages=[]
    prev=0
    for name,i in zip(STAGES,(begin,inspection,end,seat_stage,len(rows)-1 if success else None)):
        valid=i is not None and prev is not None and i>=prev
        stages.append(dict(name=name,ok=valid,t=times[i] if valid else None))
        prev=i if valid else None
    return dict(success=success,predicates=preds,stages=stages,tolerances=TOL)


def verify(ep_dir):
    ep=Path(ep_dir)
    try:
        return score(json.loads((ep/'scene_spec.json').read_bytes()),
                     [json.loads(s) for s in (ep/'trace.jsonl').read_text().splitlines() if s.strip()],
                     json.loads((ep/'audit.json').read_bytes()))
    except (OSError,KeyError,ValueError,TypeError,IndexError) as exc:
        return dict(success=False,predicates={"record":{"ok":False,"reason":str(exc)}},
                    stages=[dict(name=n,ok=False,t=None) for n in STAGES],tolerances=TOL)


if __name__=='__main__':
    result=verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result['success'] else 1)
