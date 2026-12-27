"""Judge the physical record; no action, tool name or arm assignment is prescribed."""
import math,json,sys
from pathlib import Path

STAGES=['all unlocked','shoulders at release height','pipes clear','done']
TOL=dict(cross_mm=10.,hold_s=1.,contact_N=.005,settled_mm_s=5.,settled_rad_s=.08)
NAMES=('blue','orange','lime','violet','cyan')
def heights(b,s):
    w,x,y,z=b['quat_wxyz']
    scale=math.sqrt(w*w+x*x+y*y+z*z)
    if not math.isfinite(scale) or scale==0:raise ValueError('invalid orientation')
    zx=2*(x*z-w*y)/scale**2
    zy=2*(y*z+w*x)/scale**2
    zz=1-2*(x*x+y*y)/scale**2
    # Row Z of the carrier rotation maps both offsets into world height.
    # Each shoulder center is at local Z -94 mm, seated 18 mm below deck.
    # Bottom centers are at -118 mm, with the disc rim extending below them under tilt.
    shoulder=[];lowest=[]
    for p in s['ports']:
        ref=b['pos'][2]+zx*p['offset_x']+zy*p['offset_y']-s['deck']
        shoulder.append((ref-zz*.094+.018)*1000)
        lowest.append(ref-zz*.118-p['radius']*math.sqrt(max(0,1-zz*zz)))
    return shoulder,lowest

# The four lower socket walls extend 22.8 mm up from 42 mm below the deck.
SOCKET_TOP = -.0192
# Avoid classifying roundoff in pose differences as motion across a boundary.
ROUND_MM = 1e-9
ROUND_M = ROUND_MM / 1000

def speed(a, b, dt):
    """Difference consecutive poses, using the shorter quaternion arc."""
    def rotation(body):
        q = body['quat_wxyz']
        norm = math.hypot(*q)
        if not math.isfinite(norm) or not norm:
            raise ValueError('invalid orientation')
        return [x / norm for x in q]

    prev, curr = rotation(a), rotation(b)
    chord = min(math.dist(prev, curr), math.dist(prev, [-x for x in curr]))
    return math.dist(a['pos'], b['pos']) * 1000 / dt, 4 * math.asin(chord / 2) / dt

def score(s,rows,audit):
    joints=audit['joints_referencing_parts']
    exp={'/World/Cell/Slides/'+n for n in NAMES}
    ok=(set(audit['parts'])==set(NAMES)|{'carrier'} and
        all(p['rigid_body_enabled'] and not p['kinematic'] and not p['gravity_disabled']
            for p in audit['parts'].values()) and not audit.get('pose_writes_to_parts_after_reset',0)
        and all(j['declared'] for j in joints) and {j['path'] for j in joints if j['enabled']}==exp)
    if not rows or [p['name'] for p in s['ports']]!=list(NAMES):raise ValueError('record missing')
    times=[r['t'] for r in rows]
    if not all(math.isfinite(t) for t in times) or any(not 0<b-a<.04 for a,b in zip(times,times[1:])):
        raise ValueError('discontinuous trace')
    start=cross=clear=bad=entered=None
    left_socket=False
    last_bad=None; pads=set(); together=False
    for i,r in enumerate(rows):
        b=r['parts']['carrier']
        lifts,edges=heights(b,s)
        down=[s['deck']+p['height']-r['parts'][p['name']]['pos'][2] for p in s['ports']]
        if not all(math.isfinite(v) for v in lifts+edges+down):raise ValueError('bad pose')
        if i==0 and (max(map(abs,lifts))>.8 or max(map(abs,down))>.0008):raise ValueError('wrong start')
        unlocked=all(d+1e-9>=p['stroke'] for d,p in zip(down,s['ports']))
        # A probe can be undone only before any tip has cleared its own socket.
        left_socket |= max(edges)>SOCKET_TOP + ROUND_M
        if not left_socket and max(lifts)<TOL['cross_mm'] - ROUND_MM:
            entered=bad=cross=None
        if cross is None:
            if unlocked and start is None:start=r['t']
            if max(lifts)>=TOL['cross_mm'] - ROUND_MM and entered is None:entered=r['t']
            if entered is not None:
                if not unlocked and bad is None:bad=r['t']
                if min(lifts)>=TOL['cross_mm'] - ROUND_MM and bad is None:cross=r['t']
        if cross is not None and clear is None and min(edges)>max(p['height'] for p in s['ports']):
            clear=r['t']
        if times[-1]-r['t']<=TOL['hold_s']+1e-5:
            touch=set()
            free=not r['attached']
            for key,val in r['contacts'].items():
                pair=key.split('|')
                if 'carrier' not in pair or val['F']<=TOL['contact_N']:continue
                if any(n.startswith(('robot:','tool:')) for n in pair):free=False
                touch.update(set(pair)&{'west_pad','east_pad'})
            pads.update(touch)
            together |= len(touch)==2
            v,w = speed(rows[i-1]['parts']['carrier'],b,times[i]-times[i-1]) if i else (0.,0.)
            if not (free and v<=TOL['settled_mm_s'] + 1e-9 and
                    w<=TOL['settled_rad_s'] + 1e-11 and min(edges)>s['worktop_z']-s['deck']):
                last_bad=r['t']
    parked=(clear is not None and times[-1]-clear>=TOL['hold_s'] and last_bad is None and together)
    preds={'physics_integrity':dict(ok=ok),'simultaneous':dict(ok=cross is not None,first_violation_s=bad),
        'extracted':dict(ok=clear is not None),'parked':dict(ok=parked,pads=sorted(pads),together=together,last_bad_s=last_bad)}
    success=all(p['ok'] for p in preds.values())
    return dict(success=success,predicates=preds,tolerances=TOL,
      stages=[dict(name=n,t=t,ok=t is not None) for n,t in zip(STAGES,(start,cross,clear,times[-1] if success else None))])

def verify(ep_dir):
    p=Path(ep_dir)
    try:
        return score(json.loads((p/'scene_spec.json').read_bytes()),
          [json.loads(x) for x in (p/'trace.jsonl').read_text().splitlines() if x.strip()],
          json.loads((p/'audit.json').read_bytes()))
    except (KeyError,TypeError,IndexError,OSError,ValueError) as e:
        return dict(success=False,predicates={'record':dict(ok=False,reason=str(e))},tolerances=TOL,
                    stages=[dict(name=n,t=None,ok=False) for n in STAGES])
if __name__=='__main__':
    result=verify(sys.argv[1]);print(json.dumps(result,indent=2))
    sys.exit(0 if result['success'] else 1)
