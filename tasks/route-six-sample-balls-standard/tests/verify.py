"""Judge the three feeds, uninterrupted descent and color match from the 30 Hz record."""
from pathlib import Path
import math
import json
import sys

STAGES = ["three gates drawn", "six released", "six matched", "done"]
COLORS = ("red", "blue", "amber", "green", "violet", "white")
GATES = ("gate0", "gate1", "gate2")
TOL = dict(release_span_s=.20, batch_s=1., rise_radii=1., floor_mm=1.5,
           hold_s=1., still_mm_s=5., still_rad_s=.10, frame_gap_s=.040)
EPS = 1e-9


def number(x):
    if type(x) not in (float,int) or not math.isfinite(x):
        raise ValueError("invalid measurement")
    return x


def xyz(v):
    if len(v)!=3:
        raise ValueError("missing vector component")
    return tuple(number(a) for a in v)


def integrity(audit):
    parts = audit["parts"]
    joints = audit["joints_referencing_parts"]
    return (set(parts)==set(COLORS)|set(GATES)
            and all(p["rigid_body_enabled"] is True and p["kinematic"] is False
                    and p["gravity_disabled"] is False for p in parts.values())
            and len(joints)==3
            and {j["path"] for j in joints}=={f"/World/Cell/Carriage/Draw{i}" for i in range(3)}
            and all(j["declared"] is True and j["enabled"] is True
                    and j["kind"]=="task_mechanism" for j in joints)
            and audit["pose_writes_to_parts_after_reset"]==0)


def hands_off(row):
    if row["attached_count"] or row["attached"]:
        return False
    for pair, hit in row["contacts"].items():
        keys = pair.split("|")
        if (any(k in row["parts"] for k in keys) and any(k.startswith(("robot:","tool:")) for k in keys)
                and number(hit["F"])>0):
            return False
    return True


def score(s, rows, audit):
    wells = {q["color"]:q["center_xy"] for q in s["wells"]}
    starts = {q["name"]:q["xyz"] for q in s["balls"]}
    if (s["task"]!="route-six-sample-balls" or set(wells)!=set(COLORS) or set(starts)!=set(COLORS)
            or len(s["balls"])!=6 or len(s["wells"])!=6 or not rows):
        raise ValueError("missing samples")
    times = [number(row["t"]) for row in rows]
    if not all(0 < b-a <= TOL["frame_gap_s"] for a,b in zip(times,times[1:])):
        raise ValueError("trace gap")
    gates = {q["name"]:xyz(q["start"]) for q in s["gates"]}
    source = {n:q["name"] for q in s["gates"] for n in q["samples"]}
    if (s["config"]!="gravity-six-r04" or set(gates)!=set(GATES) or len(s["gates"])!=3
            or any(len(q["samples"])!=2 for q in s["gates"]) or set(source)!=set(COLORS)):
        raise ValueError("invalid gate assignment")
    gz = gates["gate0"][2]
    _,width,thickness = xyz(s["gate_size"])
    bottom = gz-thickness/2
    rim = number(s["rim_z"])
    r = number(s["radius"])
    ux,uy = (number(x)/2 for x in s["well_opening"])
    draw = {}
    drop, exit_t, arrive, low, rise = {}, {}, {}, {}, {}
    wrong = {}
    last_bad = None
    max_speed = max_spin = max_level_error = 0.
    for i,(t,row) in enumerate(zip(times,rows)):
        parts = row["parts"]
        if set(parts)!=set(COLORS)|set(GATES):
            raise ValueError("wrong part set")
        for name,(_,gy,_) in gates.items():
            if xyz(parts[name]["pos"])[1]+width/2<=gy+EPS:
                draw.setdefault(name,t)
        tail = times[-1]-t<=TOL["hold_s"]+EPS
        if tail:
            if not hands_off(row):
                last_bad = t
            for item in parts.values():
                max_speed = max(max_speed,1000*math.hypot(*xyz(item["linvel"])))
                max_spin = max(max_spin,math.hypot(*xyz(item["angvel"])))
            if max_speed>TOL["still_mm_s"]+EPS or max_spin>TOL["still_rad_s"]+EPS:
                last_bad = t
        for n in COLORS:
            x,y,z = xyz(parts[n]["pos"])
            if i==0:
                ax,ay,_ = starts[n]
                if abs(x-ax)>s["aperture"]/2 or abs(y-ay)>s["aperture"]/2 or z<=bottom or draw:
                    raise ValueError("not loaded at start")
            if z<bottom:
                drop.setdefault(n,t)
            if n in drop:
                low[n] = min(z,low.get(n,z))
                rise[n] = max(rise.get(n,0.),z-low[n])
            if z<s["outlet_z"]:
                exit_t.setdefault(n,t)
            if z<rim:
                arrive.setdefault(n,t)
            if n in arrive:
                a,b = wells[n]
                if z>=rim or abs(x-a)>ux+EPS or abs(y-b)>uy+EPS:
                    wrong.setdefault(n,t)
            if tail:
                level_error = 1000*abs(z-s["floor_z"]-r)
                max_level_error = max(max_level_error,level_error)
                if n not in arrive or level_error>TOL["floor_mm"]+EPS:
                    last_bad = t

    first = min(drop.values(),default=None)
    last = max(drop.values()) if len(drop)==6 else None
    all_out = max(exit_t.values()) if len(exit_t)==6 else None
    finish = max(arrive.values()) if len(arrive)==6 else None
    spread = last-first if last is not None else None
    elapsed = finish-first if finish is not None else None
    drawn = max(draw.values()) if len(draw)==3 else None
    together = (drawn is not None and last is not None and spread<=TOL["release_span_s"]+EPS
                and all(draw[source[n]]<=drop[n]+EPS for n in COLORS))
    clear = all_out is not None and (not arrive or all_out<=min(arrive.values()))
    down = (clear and finish is not None and elapsed<=TOL["batch_s"]+EPS
            and max(rise.values())<=r*TOL["rise_radii"]+EPS)
    matched = finish is not None and not wrong
    quiet = (times[-1]-times[0]>=TOL["hold_s"]-EPS and last_bad is None
             and finish is not None and times[-1]-finish>=TOL["hold_s"]-EPS)
    checks = dict(physics_integrity=dict(ok=integrity(audit)),
        common_release=dict(ok=together,gate_s=draw,below_gate_s=drop,span_s=spread),
        single_descent=dict(ok=down,all_clear_s=all_out,clear_before_arrival=clear,
                            duration_s=elapsed,rise_mm={k:v*1000 for k,v in rise.items()}),
        color_match=dict(ok=matched,arrival_s=arrive,first_mismatch_s=wrong),
        released_and_still=dict(ok=quiet,last_bad_s=last_bad,peak_mm_s=max_speed,
                               peak_rad_s=max_spin,peak_height_error_mm=max_level_error))
    success = all(c["ok"] for c in checks.values())
    stamps = [drawn,last if together else None,finish if together and down and matched else None,
              times[-1] if success else None]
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
