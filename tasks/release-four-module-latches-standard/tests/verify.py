"""Measure simultaneous release, complete clearance and stable independent support."""
import json
import math
import sys
from pathlib import Path

STAGES = ["four catches open", "flange past hooks", "socket clear", "done"]
TOL = dict(open_deg=7., enter_mm=14., exit_mm=24., hold_s=1., contact_N=.005,
           upright_deg=3., surface_mm=3., settled_mm_s=5., settled_rad_s=.08)
NAMES = ("blue", "amber", "purple", "red")


def quat(body):
    q = body["quat_wxyz"]
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm == 0:
        raise ValueError("invalid quaternion")
    return tuple(x/norm for x in q)


def opening(body, latch):
    w, x, y, z = quat(body)
    return -latch["side"] * math.degrees(math.atan2(2*(w*y + x*z), 1-2*(x*x + y*y)))


def flange(body):
    w, x, y, z = quat(body)
    column_x = (1-2*(y*y+z*z), 2*(x*y+w*z), 2*(x*z-w*y))
    column_y = (2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x))
    points = [tuple(c + u*dx + v*dy for c, u, v in zip(body["pos"], column_x, column_y))
              for dx in (-.044, .044) for dy in (-.040, .040)]
    if any(len(p) != 3 or not all(map(math.isfinite, p)) for p in points):
        raise ValueError("invalid position")
    return points, 1-2*(x*x+y*y)


def score(s, rows, audit):
    if s["task"] != "release-four-module-latches" or not rows:
        raise ValueError("invalid record")
    if [q["name"] for q in s["latches"]] != list(NAMES):
        raise ValueError("wrong latches")
    times = [r["t"] for r in rows]
    if not all(map(math.isfinite, times)) or any(not 0 < b-a < .04 for a, b in zip(times, times[1:])):
        raise ValueError("incomplete trace")

    joints = audit["joints_referencing_parts"]
    expected = {"/World/Cell/Rockers/" + n for n in NAMES}
    enabled = [j["path"] for j in joints if j["enabled"]]
    integrity = (set(audit["parts"]) == set(NAMES) | {"module"}
                 and all(v["rigid_body_enabled"] and not v["kinematic"] and not v["gravity_disabled"]
                         for v in audit["parts"].values())
                 and not audit.get("pose_writes_to_parts_after_reset", 0)
                 and all(j["declared"] for j in joints)
                 and len(enabled) == len(expected) and set(enabled) == expected)
    start = enter = violation = exit_time = clear = last_bad = None
    left_socket = False
    contact = False
    first_bad = {}
    for r in rows:
        t = r["t"]
        module = r["parts"]["module"]
        points, up = flange(module)
        low = min(p[2] for p in points) - s["deck"]
        high = max(p[2] for p in points) - s["deck"]
        # Clearance is physical, even if a closed hook spoiled the crossing.
        left_socket |= low > s["rim_height"]
        if not left_socket and high*1000 < TOL["enter_mm"]:
            enter = violation = exit_time = None
            first_bad = {}
        if exit_time is None:
            angles = {q["name"]: opening(r["parts"][q["name"]], q) for q in s["latches"]}
            opened = min(angles.values()) >= TOL["open_deg"]
            if opened and start is None:
                start = t
            if enter is None and high*1000 >= TOL["enter_mm"]:
                enter = t
            if enter is not None:
                if not opened and violation is None:
                    violation = t
                    first_bad = angles
                if low*1000 >= TOL["exit_mm"] and violation is None:
                    exit_time = t
        if exit_time is not None and clear is None and low > s["rim_height"]:
            clear = t
        if times[-1] - t <= TOL["hold_s"] + 1e-5:
            free = not r["attached"]
            for pair, val in r["contacts"].items():
                names = pair.split("|")
                if "module" not in names or val["F"] <= TOL["contact_N"]:
                    continue
                if "green_pad" in names:
                    contact = True
                if any(n.startswith(("robot:", "tool:")) for n in names):
                    free = False
            px, py, pz = s["pad"]
            on_pad = all(abs(x-px) <= s["pad_size"][0]/2 and abs(y-py) <= s["pad_size"][1]/2
                         and abs(z-pz)*1000 <= TOL["surface_mm"] for x, y, z in points)
            if not (free and on_pad and up >= math.cos(math.radians(TOL["upright_deg"]))
                    and math.hypot(*module["linvel"])*1000 <= TOL["settled_mm_s"]
                    and math.hypot(*module["angvel"]) <= TOL["settled_rad_s"]):
                last_bad = t
    landed = clear is not None and times[-1]-clear >= TOL["hold_s"] and contact and last_bad is None
    predicates = dict(physics_integrity=dict(ok=integrity),
                      simultaneous=dict(ok=exit_time is not None, enter_s=enter,
                                        first_violation_s=violation, first_bad_deg=first_bad),
                      clear=dict(ok=clear is not None),
                      landed=dict(ok=landed, pad_contact=contact, last_unsettled_s=last_bad))
    success = all(p["ok"] for p in predicates.values())
    stamp = (start, exit_time, clear, times[-1] if success else None)
    return dict(success=success, predicates=predicates, tolerances=TOL,
                stages=[dict(name=k, ok=t is not None, t=t) for k, t in zip(STAGES, stamp)])


def verify(ep_dir):
    p = Path(ep_dir)
    try:
        return score(json.loads((p/"scene_spec.json").read_bytes()),
                     [json.loads(x) for x in (p/"trace.jsonl").read_text().splitlines() if x.strip()],
                     json.loads((p/"audit.json").read_bytes()))
    except (KeyError, ValueError, TypeError, IndexError, OSError, OverflowError) as err:
        return dict(success=False, predicates={"record": dict(ok=False, reason=str(err))}, tolerances=TOL,
                    stages=[dict(name=k, ok=False, t=None) for k in STAGES])


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
