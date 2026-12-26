"""Score only the measured positions, movement, contacts and joint audit of the five slides."""
import json
import math
import sys
from pathlib import Path

TOL = dict(mark_mm=2.5, sync_mm=2.5, line_mm=3., reverse_mm=2., turn_deg=3., hold_s=1.,
           still_mm_s=3., still_rad_s=.05, released_N=.5, frame_gap_s=.04)
STAGES = ['stops moving', 'group halfway', 'marks reached', 'done']
NAMES = ['amber','blue','green','magenta','white']


def released(row):
    for pair, report in row['contacts'].items():
        if set(pair.split('|')).intersection(NAMES) and ('tool:' in pair or 'robot:' in pair):
            if report['F'] > TOL['released_N']:
                return False
    return not row['attached']


def still(row):
    return all(math.hypot(*p['linvel'])*1000 <= TOL['still_mm_s'] and
               math.hypot(*p['angvel']) <= TOL['still_rad_s'] for p in
               (row['parts'][n] for n in NAMES))


def turned(a, b):
    """Angle in degrees between two orientations (unit quaternions)."""
    chord = min(math.dist(a, b), math.dist(a, [-v for v in b]))
    return math.degrees(4*math.asin(min(1., chord/2)))


def score(spec, rows, audit):
    start, target = spec['starts'], spec['targets']
    travel = [b-a for a,b in zip(start,target)]
    parts = audit['parts']
    joints = audit['joints_referencing_parts']
    expected = {'/World/Cell/Guides/'+name for name in NAMES}
    integrity = (set(parts)==set(NAMES) and all(not p['kinematic'] and not p['gravity_disabled']
                 and p['rigid_body_enabled'] for p in parts.values()) and
                 all(j['declared'] and (j['kind']!='suction' or not j['enabled']) for j in joints) and
                 {j['path'] for j in joints if j['enabled']}==expected)
    times = [r['t'] for r in rows]
    if len(start)!=5 or len(target)!=5 or spec['names']!=NAMES or any(abs(d)<1e-6 for d in travel):
        raise ValueError('invalid rail geometry')
    if not rows or not all(0 < b-a <= TOL['frame_gap_s'] for a,b in zip(times,times[1:])):
        raise ValueError('empty or discontinuous trace')
    # At each sample every stop admits an interval of common progress fractions.
    # Greedily choose the least fraction that never goes backwards.
    u = 0.
    sync_failure = None
    begin = half = end = None
    last_bad = None
    max_error = 0.
    for k,r in enumerate(rows):
        x = [r['parts'][n]['pos'][0] for n in NAMES]
        if not all(math.isfinite(v) for v in x+list(r['hand_pos'])):
            raise ValueError('nonfinite pose')
        diff = [v-a for v,a in zip(x,start)]
        error = max(abs(v-b) for v,b in zip(x,target))*1000
        if k==0 and max(map(abs,diff))*1000 > TOL['mark_mm']:
            raise ValueError('initial positions disagree')
        if begin is None and max(map(abs,diff))*1000 > TOL['mark_mm']:
            begin = k
        progress = [v/d for v,d in zip(diff,travel)]
        width = [TOL['sync_mm']*.001/abs(d) for d in travel]
        u = max([u]+[f-w for f,w in zip(progress,width)])
        hi = min([1.]+[f+w for f,w in zip(progress,width)])
        if u>hi+1e-9 and sync_failure is None:
            sync_failure = r['t']
        if half is None and sync_failure is None and min(progress)>=.5:
            half=k
        if end is None and error<=TOL['mark_mm']+1e-9:
            end=k
        if times[-1]-r['t'] <= TOL['hold_s']+1e-5:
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
    preds={
        "physics_integrity":{"ok":integrity},
        "coordinated":{"ok":sync_failure is None and half is not None,"first_violation_s":sync_failure},
        "one_stroke":{"ok":stroke,"lateral_mm":lateral,"reverse_mm":retreat,"turn_deg":turn},
        "released_on_marks":{"ok":times[-1]-times[0]>=TOL['hold_s'] and last_bad is None,
                             "max_error_mm":max_error,"last_violation_s":last_bad}}
    success=all(p['ok'] for p in preds.values())
    stages=[]
    prev=0
    for name,i in zip(STAGES,(begin,half,end,len(rows)-1 if success else None)):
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
