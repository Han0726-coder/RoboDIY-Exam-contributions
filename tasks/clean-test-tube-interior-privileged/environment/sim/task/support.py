import math
import numpy as np

PARTS = {"rack", "tube"}

def rotation(q):
    q=np.asarray(q,float)
    if q.shape!=(4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>.001:raise ValueError('Invalid orientation')
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])

def position(p):
    a=np.asarray(p['pos'],float)
    if a.shape!=(3,) or not np.isfinite(a).all():raise ValueError('Invalid position')
    return a

def force(row,a,b):
    f=float(row.get('contacts',{}).get('|'.join(sorted((a,b))),{}).get('F',0.))
    if not math.isfinite(f) or f<0:raise ValueError('Invalid force')
    return f

def state_predicates(row):
    if set(row['parts'])!=PARTS:raise ValueError('Unexpected workpieces')
    rack,tube=row['parts']['rack'],row['parts']['tube'];origin=position(rack);rr=rotation(rack['quat_wxyz'])
    p=(position(tube)-origin)@rr;a=rotation(tube['quat_wxyz'])[:,2]@rr;bottom=p-.095*a
    out={'rack_on_bench':abs(origin[2]-.9)<.002 and force(row,'bench','rack')>1,
         'rack_upright':rr[2,2]>math.cos(math.radians(5)), 'tube_upright':a[2]>math.cos(math.radians(5)),
         'measured_tube_support':force(row,'rack','tube')>.2}
    for z in (.014,.023):out['tube_in_cup_at_'+str(z)]=bool(a[2]>.1 and np.linalg.norm((p+(z-p[2])/a[2]*a)[:2])+.017/a[2]<=.0202)
    out['tube_in_upper_guide']=bool(a[2]>.1 and np.linalg.norm((p+(.144-p[2])/a[2]*a)[:2])+.017/a[2]<=.0222)
    lowest=bottom[2]-.017*math.sqrt(max(0.,1-a[2]**2));out['tube_bottom_on_cup_floor']=abs(lowest-.014)<.001
    touching=False
    for pair,v in row.get('contacts',{}).items():
        tokens=pair.split('|');f=float(v['F'])
        if not math.isfinite(f) or f<0:raise ValueError('Nonfinite force history')
        if PARTS.intersection(tokens) and any(t.startswith(('tool:','robot:')) for t in tokens) and f>.03:touching=True
    out['all_workpieces_released']=row.get('attached') is None and not touching
    return {k:bool(v) for k,v in out.items()}

