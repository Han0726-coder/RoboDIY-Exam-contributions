"""Judge alignment during threading and a released, stationary pin through all six bores."""
import json
import math
import sys
from pathlib import Path

STAGES = ["eyes level", "pin entered", "pin through", "done"]
NAMES = ("blue", "orange", "violet", "lime")
TOL = dict(level_mm=2.5, protrusion_mm=5., face_mm=.5, hold_s=1.,
           contact_N=.005, still_mm_s=5., still_rad_s=.08)


def shaft(pin):
    w, x, y, z = pin["quat_wxyz"]
    norm2 = w*w+x*x+y*y+z*z
    if not math.isfinite(norm2) or norm2 == 0:
        raise ValueError("invalid pin orientation")
    return 1-2*(y*y+z*z)/norm2, 2*(x*y+w*z)/norm2, 2*(x*z-w*y)/norm2


def through(parts, direction, tip, s):
    # Intersect the actual shaft axis with both faces of all six polygonal bores.
    px, py, pz = parts["pin"]["pos"]
    dx, dy, dz = direction
    a, b = s["guide_x"]
    half = s["rim_depth"]/2
    eps = TOL["face_mm"]/1000
    if dx <= 0 or px > a-half+eps or tip < b+half+TOL["protrusion_mm"]/1000-1e-10:
        return False
    _, y, z = s["origin"]
    holes = [(a,y,z), (b,y,z)] + [parts[k]["pos"] for k in NAMES]
    limit = s["bore_radius"] - s["pin_radius"] + eps
    for hx, hy, hz in holes:
        for side in (-half, half):
            u = (hx+side-px)/dx
            for i in range(s["sides"]):
                angle = 2*math.pi*i/s["sides"]
                if (py+u*dy-hy)*math.cos(angle)+(pz+u*dz-hz)*math.sin(angle) > limit+1e-10:
                    return False
    return True


def rotation_angle(first, second):
    # Use the relative quaternion to resolve small angles without acos near one.
    # Its absolute scalar component selects the short arc even if a sign flips.
    def unit(q):
        length = math.hypot(*q)
        if len(q) != 4 or not math.isfinite(length) or not length:
            raise ValueError("invalid part orientation")
        return tuple(x / length for x in q)

    w, x, y, z = unit(first)
    a, b, c, d = unit(second)
    scalar = w*a + x*b + y*c + z*d
    vector = (w*b - x*a + z*c - y*d,
              w*c - y*a + x*d - z*b,
              w*d - z*a + y*b - x*c)
    return 2 * math.atan2(math.hypot(*vector), abs(scalar))


def quiet(r, previous):
    if r["attached"]:
        return False
    for pair, hit in r["contacts"].items():
        names = pair.split("|")
        if (any(k in r["parts"] for k in names) and any(k.startswith(("tool:","robot:")) for k in names)
                and hit["F"] > TOL["contact_N"]):
            return False
    if previous is None:
        return True
    # Constrained bodies can report nonzero solver velocities while their
    # poses are stationary. Use the elapsed time of each recorded interval.
    dt = r["t"] - previous["t"]
    for name, part in r["parts"].items():
        before = previous["parts"][name]
        if math.dist(before["pos"], part["pos"]) * 1000 / dt > TOL["still_mm_s"]:
            return False
        if rotation_angle(before["quat_wxyz"], part["quat_wxyz"]) / dt > TOL["still_rad_s"]:
            return False
    return True


def score(s, rows, audit):
    expected = {"/World/Cell/Slides/"+k for k in NAMES}
    joints = audit["joints_referencing_parts"]
    physical = (set(audit["parts"]) == set(NAMES)|{"pin"}
                and all(b["rigid_body_enabled"] and not b["kinematic"] and not b["gravity_disabled"]
                        for b in audit["parts"].values())
                and all(j["declared"] for j in joints)
                and {j["path"] for j in joints if j["enabled"]} == expected
                and not audit.get("pose_writes_to_parts_after_reset",0))
    if not rows or [e["name"] for e in s["eyes"]] != list(NAMES):
        raise ValueError("missing record")
    times = [r["t"] for r in rows]
    if (not all(math.isfinite(t) for t in times) or
            any(not 0 < b-a < .04 for a,b in zip(times,times[1:]))):
        raise ValueError("trace gap")
    level_t = entry_t = full_t = lost_t = bad_hold_t = None
    first_entry = first_full = None
    previous_level = False
    previous_tip = None
    near = s["eyes"][0]["x"] - s["rim_depth"]/2
    peak_mm = 0.
    previous = None
    for r in rows:
        t, parts = r["t"], r["parts"]
        pin = parts["pin"]
        x = pin["pos"][0]
        direction = shaft(pin)
        tip = x + s["pin_length"] * direction[0]
        heights = [parts[k]["pos"][2] for k in NAMES]
        if (not all(math.isfinite(v) for p in parts.values() for v in p["pos"]) or
                previous_tip is None and tip >= near):
            raise ValueError("invalid poses or pin already inserted")
        error = max(abs(h-s["origin"][2]) for h in heights)*1000
        level = error <= TOL["level_mm"]+1e-7
        if level and level_t is None:
            level_t = t
        if tip < near:
            entry_t = full_t = None
            peak_mm = 0.
        elif previous_tip < near and level and previous_level:
            entry_t = t
            if first_entry is None:
                first_entry = t
        if entry_t is not None:
            if full_t is None:
                peak_mm = max(peak_mm, error)
                if not level:
                    lost_t = t
                    entry_t = None
                elif through(parts, direction, tip, s):
                    full_t = t
                    if first_full is None:
                        first_full = t
            elif tip < s["eyes"][-1]["x"] + s["rim_depth"]/2:
                entry_t = full_t = None
                lost_t = t
        if times[-1]-t <= TOL["hold_s"]+1e-5:
            if full_t is None or not through(parts, direction, tip, s) or not quiet(r, previous):
                bad_hold_t = t
            previous = r
        previous_level, previous_tip = level, tip
    held = (full_t is not None and times[-1]-full_t >= TOL["hold_s"]-1e-7 and bad_hold_t is None)
    preds = dict(physics_integrity=dict(ok=physical),
                 simultaneous=dict(ok=entry_t is not None, last_loss_s=lost_t, peak_error_mm=peak_mm),
                 threaded=dict(ok=full_t is not None), released_and_settled=dict(ok=held, last_bad_s=bad_hold_t))
    success = all(test["ok"] for test in preds.values())
    stamps = [level_t, first_entry, first_full, times[-1] if success else None]
    return dict(success=success, predicates=preds, tolerances=TOL,
                stages=[dict(name=k, t=t, ok=t is not None) for k,t in zip(STAGES,stamps)])


def verify(ep_dir):
    d = Path(ep_dir)
    try:
        return score(json.loads((d/"scene_spec.json").read_bytes()),
                     [json.loads(line) for line in (d/"trace.jsonl").read_text().splitlines() if line.strip()],
                     json.loads((d/"audit.json").read_bytes()))
    except (KeyError, ValueError, TypeError, IndexError, OSError) as exc:
        return dict(success=False, predicates=dict(record=dict(ok=False, reason=str(exc))), tolerances=TOL,
                    stages=[dict(name=k,t=None,ok=False) for k in STAGES])


if __name__ == "__main__":
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2))
    sys.exit(0 if result["success"] else 1)
