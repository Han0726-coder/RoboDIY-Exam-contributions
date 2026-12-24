"""Independent verifier release v1. Final physical state and trusted evidence checks.
Checks physical final state; no required tool, switch count, or action order.
RoboDIY uses its trusted live record. Full run isolation and media are checked separately.
"""
import json, math

def finite_tree(v):
    if isinstance(v,float) and not math.isfinite(v): raise ValueError("nonfinite evidence")
    if isinstance(v,dict):
        for x in v.values(): finite_tree(x)
    elif isinstance(v,list):
        for x in v: finite_tree(x)
from pathlib import Path

def matrix(q):
    w,x,y,z=q
    n=sum(v*v for v in q)
    if not .99<n<1.01: raise ValueError('invalid quaternion')
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]

def local(part,base):
    R=matrix(base['quat_wxyz']);v=[a-b for a,b in zip(part['pos'],base['pos'])]
    return [sum(R[j][i]*v[j] for j in range(3)) for i in range(3)]

def dist(a,b): return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))
def angle(a,b):
    dot=abs(sum(x*y for x,y in zip(a,b)))/(math.hypot(*a)*math.hypot(*b))
    return math.degrees(2*math.acos(min(1,dot)))

def state_checks(r,s):
    p=r['parts'];contacts=r['contacts'];plate=p['plate'];carton=p['carton']
    def support(a,b):
        return max(contacts.get(a+'|'+b,{}).get('F',0),contacts.get(b+'|'+a,{}).get('F',0))>.05
    checks={}
    # Full outer tray footprint, not just its centre, must fit below shelf.
    R=matrix(plate['quat_wxyz']);cx,cy=s['delivery_shelf']['center_xy'];ix,iy=s['delivery_shelf']['inside_xy']
    corners=[[plate['pos'][i]+R[i][0]*x+R[i][1]*y+R[i][2]*z for i in range(3)] for x in [-.118,.118] for y in [-.093,.093] for z in [-.022,.040]]
    checks['tray_inside_shelf']=all(cx-ix/2<=v[0]<=cx+ix/2 and cy-iy/2<=v[1]<=cy+iy/2 and v[2]<=s['delivery_shelf']['roof_underside_z']+.001 for v in corners)
    checks['tray_supported']=support('bench','plate')
    checks['carton_stored']=dist(carton['pos'][:2],s['carton_storage_xy'])<=.015 and support('bench','carton')
    checks['containers_upright']=matrix(plate['quat_wxyz'])[2][2]>=math.cos(math.radians(5)) and matrix(carton['quat_wxyz'])[2][2]>=math.cos(math.radians(5))
    checks['lid_closed']=angle(p['lid']['quat_wxyz'],carton['quat_wxyz'])<=5 and dist(local(p['lid'],carton),s['lid_hinge_local'])<=.003
    for name,index in s['requested'].items():
        v=local(p[name],plate);goal=s['plate_slots'][index]
        checks[name+'_in_slot']=dist(v[:2],goal[:2])<=.018 and .015<=v[2]<=.042 and support(name,'plate')
    for name,index in s['retained'].items():
        v=local(p[name],carton);goal=s['carton_slots'][index]
        checks[name+'_retained']=dist(v[:2],goal[:2])<=.018 and .015<=v[2]<=.042 and support(name,'carton')
    checks['released']=r['attached'] is None and not any(('tool:' in k or 'robot:' in k) and v.get('F',0)>.05 for k,v in contacts.items())
    checks['withdrawn']=all(dist(r[key],v['pos'])>=.20 for key in ['tcp','hand_pos'] for v in p.values())
    return checks

def verify(record_dir):
    root=Path(record_dir)
    def load(name):
        return json.loads((root/name).read_text())
    s=load('scene_spec.json')
    audit=load('audit.json')
    final=load('final.json')
    status=load('run_status.json')
    finite_tree([s,final,status,audit])
    if (s['task']!='dock-the-egg-tray' or s['seed']!=final['seed']
        or s['requested']!={'egg_orange':0}
        or s['retained']!={'egg_white':1,'egg_blue':2,'egg_green':3}):
        raise ValueError('wrong task, episode or slot assignment')
    parts={'carton','lid','plate','egg_orange','egg_white','egg_blue','egg_green'}
    integrity=(set(audit['parts'])==parts and audit['pose_writes_to_parts_after_reset']==0
        and all(p['rigid_body_enabled'] and not p['kinematic'] and not p['gravity_disabled']
                for p in audit['parts'].values()))
    joints=all(not j['enabled'] or j['declared'] for j in audit['joints_referencing_parts'])
    with (root/'api_calls.jsonl').open() as f:
        finish=any(c['call']=='finish' and c['result'].get('ok') for c in map(json.loads,f))
    checks=dict(program_no_error=status['error'] is None and not final.get('infra_error'),
                explicit_finish=finish and final['ended_by']=='agent',
                budget=0<=final['clock_s']<=900,print_limit=0<=final['prints']<=3,
                physics_integrity=integrity and joints,declared_joints_only=joints)
    tail=[]
    last=None
    times={}
    with (root/'trace.jsonl').open() as f:
        for row in map(json.loads,f):
            finite_tree(row)
            t=row['t']
            if last is not None and not 0<t-last<=.045:raise ValueError('non-continuous trace')
            last=t
            if set(row['parts'])!=parts:raise ValueError('missing workpiece')
            if row['phase']=='post_finish_hold':
                tail.append(row)
            elif tail:
                raise ValueError('nonterminal hold')
            if len(times)<4:
                q=state_checks(row,s)
                for name,ok in [('carton stored',q['carton_stored']),
                                ('orange supported',q['egg_orange_in_slot']),
                                ('carton closed',q['lid_closed']),
                                ('tray docked',q['tray_inside_shelf'] and q['tray_supported'])]:
                    if name in times:continue
                    if not ok:break
                    times[name]=t
    if not tail:raise ValueError('no terminal hold')
    checks['trace_monotonic']=True
    checks['measurement_complete']=tail[-1]['t']-tail[0]['t']>=1.9
    states=[state_checks(r,s) for r in tail]
    checks.update({k:all(v[k] for v in states) for k in states[0]})
    checks['position_stable']=all(max(r['parts'][n]['pos'][i] for r in tail)-min(r['parts'][n]['pos'][i] for r in tail)<=.002+1e-12 for n in parts for i in range(3))
    checks['orientation_stable']=all(angle(r['parts'][n]['quat_wxyz'],tail[0]['parts'][n]['quat_wxyz'])<=2.+1e-10 for n in parts for r in tail)
    done=all(checks.values())
    if done:times['done']=last
    return dict(success=done, predicates={k:{'ok':v} for k,v in checks.items()},
        stages=[dict(name=k,ok=k in times,t=times.get(k)) for k in ('carton stored','orange supported','carton closed','tray docked','done')],
        tolerances=dict(support_N=.05,release_N=.05,slot_xy_m=.018,slot_z_m=[.015,.042],roof_m=.001,storage_m=.015,hinge_m=.003,tilt_deg=5.,withdrawal_m=.20,span_m=.002,orientation_deg=2.,hold_s=1.9,max_prints=3,clock_s=900))
