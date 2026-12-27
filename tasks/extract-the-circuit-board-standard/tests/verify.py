"""Score observed board motion and contact loads. No tool or action sequence is assumed."""
import json
import math
import sys
from pathlib import Path

TASK = "extract-the-circuit-board"
STAGES = ["distributed lift", "plugs clear", "edge transfer", "done"]
SHOES = tuple("shoe%d" % i for i in range(8))
PARTS = {"board", *SHOES}
TOL = dict(tilt_deg=3., min_supported=.70, zone_share=.10,
           minimum_load_fraction=.65, normal_limit_N=.6, carry_fraction=.70,
           reset_mm=1.,registration_mm=2.5,normal_window_s=.1,edge_span=[.20,.80],
           load_bands_mm=[2.,7.,13.,20.,26.],max_carry_support=.35,wall_allowance_mm=.3,
           seat_mm=1.5, hold_s=1., speed_mm_s=5., spin_rad_s=.08, frame_gap_s=.04)
BANDS = ((2.,7.),(7.,13.),(13.,20.),(20.,26.))
PLUGS = tuple((x,y) for x in (-24,24) for y in (13,-7))
SEATS = tuple((x,y) for x in (-78,78) for y in (-22,22))


def number(v):
    if type(v) not in (float,int) or not math.isfinite(v):
        raise ValueError("bad measurement")
    return v


def vec(v, n=3):
    if len(v)!=n:
        raise ValueError("wrong vector length")
    return tuple(map(number,v))


def turn(q, r):
    """Shortest physical turn from q to r, including across sign flips."""
    w, x, y, z = (v/math.hypot(*q) for v in q)
    a, b, c, d = (v/math.hypot(*r) for v in r)
    real = w*a+x*b+y*c+z*d
    imag = (w*b-x*a-y*d+z*c, w*c-y*a-z*b+x*d, w*d-z*a-x*c+y*b)
    return 2*math.atan2(math.hypot(*imag), abs(real))


def axes(body):
    q = vec(body["quat_wxyz"],4)
    norm = math.hypot(*q)
    if not .99 <= norm <= 1.01:
        raise ValueError("invalid pose")
    w,x,y,z = (t/norm for t in q)
    return ((1-2*(y*y+z*z),2*(x*y+w*z),2*(x*z-w*y)),
            (2*(x*y-w*z),1-2*(x*x+z*z),2*(y*z+w*x)),
            (2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)))


def delta(pos,origin):
    return tuple(1000.*(u-v) for u,v in zip(pos,origin))


def dot(a,b):
    return sum(x*y for x,y in zip(a,b))


def above_socket(d, frame):
    # Rise of the lowest of the sixteen plug tip corners, relative to the seated position.
    u,v,w = frame
    return d[2]+26*(1.-w[2])+min(x*u[2]+y*v[2] for x,y in PLUGS)-4*abs(u[2])-1.35*abs(v[2])


def seated(d, frame):
    u,v,w = frame
    if w[2]<=0:
        return False
    # The pocket is rectangular, so either end may lead. Test footprint and the actual
    # bottom plane at the four fixed receiver centres, rather than just the root height.
    for k,half in ((0,95.),(1,42.)):
        if abs(d[k])+88.*abs(u[k])+35.*abs(v[k])>half+.3:
            return False
    for x,y in SEATS:
        contact = (x-d[0],y-d[1],-d[2])
        if abs(dot(w,contact))>TOL["seat_mm"]:
            return False
        if abs(dot(u,contact))>88 or abs(dot(v,contact))>35:
            return False
    return True


def integrity(audit):
    parts = audit["parts"]
    joints = audit["joints_referencing_parts"]
    return (set(parts)==PARTS and all(b["rigid_body_enabled"] is True and b["kinematic"] is False
            and b["gravity_disabled"] is False for b in parts.values())
            and audit["pose_writes_to_parts_after_reset"]==0 and len(joints)==8
            and {j["path"] for j in joints}=={"/World/Cell/Springs/"+k for k in SHOES}
            and all(j["declared"] is True and j["enabled"] is True and j["kind"]=="task_mechanism" for j in joints))


def contacts(r):
    free = not r["attached"] and r["either_attached"]==0
    seat = tool = shoe = False
    for text,entry in r["contacts"].items():
        pair = set(text.split("|"))
        if number(entry["F"])<=0:
            continue
        if pair=={"board","seat"}:
            seat = True
        if "board" in pair and pair.intersection(SHOES):
            shoe = True
        if pair.intersection(PARTS) and any(p.startswith(("tool:","robot:")) for p in pair):
            free = False
            tool |= "board" in pair
    return free,seat,tool,shoe


def lift_state():
    return dict(high=2.,limit=0.,distance=[0.]*4,zone=[[0.]*3 for _ in BANDS],entered=False,
                first=None,clear=None,transferred=None,carried=0.,reach=.20)


def shares(a):
    return [min(v)/sum(v) if sum(v) else 0. for v in a["zone"]]


def score(s, rows, audit):
    if (s["task"]!=TASK or not rows or type(s["seed"]) is not int or sorted(s["depths_mm"])!=[3,7,12]
        or [q["name"] for q in s["shoes"]]!=list(SHOES)
        or tuple(map(tuple,s["plugs_xy_mm"]))!=PLUGS or tuple(map(tuple,s["seats_xy_mm"]))!=SEATS):
        raise ValueError("wrong fixture")
    origin = vec(s["origin"])
    receiver = vec(s["receiver"])
    span = origin[1]-receiver[1]
    if span<=0:
        raise ValueError("missing receiver")
    times = [number(r["t"]) for r in rows]
    if any(not 0.<b-a<=TOL["frame_gap_s"] for a,b in zip(times,times[1:])):
        raise ValueError("incomplete trace")
    boundary = times[-1]-TOL["hold_s"]
    first = max((i for i,t in enumerate(times) if t<=boundary+1e-6),default=0)
    full = times[first]<=boundary+1e-6
    hazard = pressure = peak_speed = peak_spin = 0.
    recent = [0.,0.]
    a = None
    stamps = [None]*3
    bad_pose = bad_free = None
    bearing = False
    for i,r in enumerate(rows):
        t = times[i]
        if set(r["parts"])!=PARTS:
            raise ValueError("wrong parts")
        board = r["parts"]["board"]
        pos = vec(board["pos"])
        frame = axes(board)
        d = delta(pos,origin)
        h = above_socket(d,frame)
        tilt = math.degrees(math.acos(max(-1.,min(1.,frame[2][2]))))
        free,seat,tool,shoe = contacts(r)
        f = [number(r["load%d_N"%j]) for j in range(3)]
        ordinary,harm,edge = [number(r[key]) for key in ("ordinary_N","hazard_N","edge_N")]
        count = r["shared_steps"]
        if (min(*f,ordinary,harm,edge)<0 or type(count) is not int or not 0<=count<=8
            or r["either_attached"] not in (0,1) or r["bay_clear"] not in (-1,0,1)):
            raise ValueError("invalid load sample")
        hazard = max(hazard,harm)
        recent.append(ordinary)
        pressure = max(pressure,sum(recent)/3)
        recent.pop(0)
        # A retry requires a real return to the sockets. Scrapes and overloads persist.
        if (h<=1 and abs(d[0])<=2.5 and abs(d[1])<=2.5 and tilt<=3 and shoe
            and all(abs(x*frame[0][1]+y*frame[1][1]+d[1]-y)<2.5 and
                    abs(x*frame[0][0]+y*frame[1][0]+d[0]-x)<2.5 for x,y in PLUGS)):
            a = lift_state()
        if a is not None and a["clear"] is None and h>2:
            a["limit"] = max(a["limit"],tilt)
            prev = a["high"]
            for j,(lo,hi) in enumerate(BANDS):
                advance = max(0.,min(h,hi)-max(prev,lo))
                if advance and tool:
                    a["distance"][j] += advance*count/8.
                    for n in range(3):
                        a["zone"][j][n] += f[n]*advance
            a["high"] = max(prev,h)
            fractions = [a["distance"][j]/(hi-lo) for j,(lo,hi) in enumerate(BANDS)]
            portions = shares(a)
            if h>=7 and fractions[0]>=TOL["min_supported"] and portions[0]>=TOL["zone_share"] and a["first"] is None:
                a["first"] = t
            if (h>=26 and a["first"] is not None and a["limit"]<=TOL["tilt_deg"] and
                min(fractions)>=TOL["min_supported"] and min(portions)>=TOL["zone_share"]):
                a["clear"] = t
        if a is not None and a["clear"] is not None:
            progress = (origin[1]-pos[1])/span
            if progress<=.20:
                a["reach"],a["carried"],a["transferred"] = .20,0.,None
            end = min(.80,max(a["reach"],progress))
            if edge>0 and tool and sum(f)<.35*9.81*s["mass_kg"]:
                a["carried"] += end-a["reach"]
            a["reach"] = end
            if end>=.8 and a["carried"]>=.6*TOL["carry_fraction"] and a["transferred"] is None:
                a["transferred"] = t
        if a is not None:
            for j,k in enumerate(("first","clear","transferred")):
                if stamps[j] is None and a[k] is not None:
                    stamps[j] = t
        if i<first:
            continue
        if not seated(delta(pos,receiver),frame):
            bad_pose = t
        bearing |= seat
        speed = spin = 0.
        for name,body in r["parts"].items():
            vec(body["linvel"])
            vec(body["angvel"])
            axes(body)
            if i and t > boundary+1.e-6:
                other = rows[i-1]["parts"][name]
                dt = t-times[i-1]
                speed = max(speed,1000.*math.dist(vec(other["pos"]),vec(body["pos"]))/dt)
                spin = max(spin,turn(other["quat_wxyz"], body["quat_wxyz"])/dt)
        peak_speed,peak_spin = max(peak_speed,speed),max(peak_spin,spin)
        if not free or r["bay_clear"]!=1 or speed>TOL["speed_mm_s"]+1.e-10 or spin>TOL["spin_rad_s"]+1.e-10:
            bad_free = t
    a = a or lift_state()
    preds = dict(physics_integrity=dict(ok=integrity(audit)),
                 load_limits=dict(ok=hazard==0 and pressure<=TOL["normal_limit_N"],
                                  sensitive_peak_N=hazard,ordinary_mean_peak_N=pressure),
                 supported_extraction=dict(ok=a["clear"] is not None,peak_tilt_deg=a["limit"],
                       simultaneous_mm=a["distance"],min_load_shares=shares(a)),
                 edge_transfer=dict(ok=a["transferred"] is not None,coverage=a["carried"]/.6),
                 stored=dict(ok=full and bearing and bad_pose is None,bearing=bearing,last_bad_s=bad_pose),
                 still_released=dict(ok=full and bad_free is None,last_bad_s=bad_free,
                                     peak_speed_mm_s=peak_speed,peak_spin_rad_s=peak_spin))
    ok = all(v["ok"] for v in preds.values())
    stamps.append(times[-1] if ok else None)
    return dict(success=ok,predicates=preds,tolerances=TOL,
                stages=[dict(name=k,ok=t is not None,t=t) for k,t in zip(STAGES,stamps)])


def verify(ep_dir):
    p = Path(ep_dir)
    try:
        spec = json.loads((p/"scene_spec.json").read_bytes())
        if (p/"final.json").exists() and str(spec["seed"])!=str(json.loads((p/"final.json").read_bytes())["seed"]):
            raise ValueError("different seed")
        return score(spec,[json.loads(line) for line in (p/"trace.jsonl").read_text().splitlines() if line.strip()],
                     json.loads((p/"audit.json").read_bytes()))
    except (ValueError,KeyError,TypeError,OSError,ArithmeticError,IndexError,AttributeError) as e:
        return dict(success=False,predicates={"record":dict(ok=False,reason=str(e))},tolerances=TOL,
                    stages=[dict(name=k,ok=False,t=None) for k in STAGES])


if __name__=="__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result,indent=2))
    sys.exit(0 if result["success"] else 1)
