"""Measure signed turns and the hand stroke from the single-arm episode record."""
import json
import math
import sys
from pathlib import Path

NAMES = ('amber', 'blue', 'green', 'magenta', 'white')
STAGES = ['dials turning', 'all engaged', 'marks reached', 'done']
TOL = dict(start_deg=4., engage_by_deg=30., mark_deg=8., backslide_deg=6.,
           line_mm=3., reverse_mm=2., orientation_deg=5., hold_s=1.,
           still_mm_s=3., still_rad_s=.05, released_N=.005, frame_gap_s=.04)
EPS = 1e-9  # floating point roundoff at inclusive limits


def number(x):
    if type(x) not in (int, float) or not math.isfinite(x):
        raise ValueError('expected finite measurement')
    return x


def vector(v, n=3):
    if len(v) != n:
        raise ValueError('wrong vector length')
    return tuple(number(x) for x in v)


def unit_quat(v):
    q = vector(v, 4)
    size = math.hypot(*q)
    if not size or not math.isfinite(size):
        raise ValueError('invalid quaternion')
    return tuple(x / size for x in q)


def heading(q,axis):
    # Face-plane projection of the dial's local +X axis is invariant under q -> -q.
    w, x, y, z = unit_quat(q)
    a, b = w*w + x*x - y*y - z*z, 2*(x*y + w*z)
    if axis[1]:
        b = axis[1]*2*(w*y - x*z)
    if not math.hypot(a, b):
        raise ValueError('undefined heading')
    return a, b


def turn(previous, current):
    # Shortest signed face-angle increment, including when the heading crosses +/-180.
    x, y = previous
    a, b = current
    delta = math.degrees(math.atan2(x*b - y*a, x*a + y*b))
    if abs(delta) == 180.:
        raise ValueError('ambiguous half-turn between samples')
    return delta


def integrity(audit):
    parts = audit['parts']
    joints = audit['joints_referencing_parts']
    expected = sorted('/World/Cell/Guides/' + name for name in NAMES)
    return (set(parts) == set(NAMES) and
            all(p['rigid_body_enabled'] is True and p['kinematic'] is False and
                p['gravity_disabled'] is False for p in parts.values()) and
            all(j['declared'] is True and type(j['enabled']) is bool and
                (not j['enabled'] or j['kind'] == 'task_mechanism') for j in joints) and
            sorted(j['path'] for j in joints if j['enabled']) == expected)


def released(row):
    if row['attached'] is not None:
        return False
    for key, contact in row['contacts'].items():
        a, b = key.split('|')
        if ((a in NAMES and b.startswith(('tool:', 'robot:'))) or
                (b in NAMES and a.startswith(('tool:', 'robot:')))):
            if number(contact['F']) > TOL['released_N']:
                return False
    return True


def stroke(poses, begin, end):
    if begin is None or end is None or begin >= end:
        return dict(ok=False, reason='missing stroke endpoints')
    start, q0 = poses[begin]
    chord = [b-a for a, b in zip(start, poses[end][0])]
    length = math.hypot(*chord)
    if not length:
        return dict(ok=False, reason='coincident stroke endpoints')
    axis = [a/length for a in chord]
    high = lateral = retreat = rotation = 0.
    for p, q in poses[begin:end+1]:
        delta = [b-a for a, b in zip(start, p)]
        along = sum(a*b for a, b in zip(delta, axis))
        lateral = max(lateral, 1000*math.hypot(*(a-along*b for a, b in zip(delta, axis))))
        retreat = max(retreat, 1000*(high-along))
        high = max(high, along)
        dot = abs(sum(a*b for a, b in zip(q0, q)))
        rotation = max(rotation, math.degrees(2*math.acos(min(1., dot))))
    return dict(ok=(lateral <= TOL['line_mm']+EPS and retreat <= TOL['reverse_mm']+EPS
                    and rotation <= TOL['orientation_deg']+EPS),
                chord_mm=1000*length, lateral_mm=lateral, reverse_mm=retreat, orientation_deg=rotation)


def score(spec, rows, audit):
    dials = spec['dials']
    targets = {d['name']: number(d['target_deg']) for d in dials}
    if (len(dials) != 5 or set(targets) != set(NAMES)
            or any(abs(t) not in (45, 90, 135, 180) for t in targets.values())):
        raise ValueError('invalid dial targets')
    axes = {d['name']:vector(d['face_axis']) for d in dials}
    if [axes[n] for n in NAMES] != [(0,-1,0), (0,0,1), (0,0,1), (0,0,1), (0,1,0)]:
        raise ValueError('invalid face normals')
    times = [number(r['t']) for r in rows]
    if not times or not all(0 < b-a <= TOL['frame_gap_s'] for a, b in zip(times, times[1:])):
        raise ValueError('empty or discontinuous trace')

    # The fixed zero reference is the world +X direction, even if the first sample has drifted.
    prev = dict.fromkeys(NAMES, (1., 0.))
    angles = dict.fromkeys(NAMES, 0.)
    peaks = dict.fromkeys(NAMES, 0.)
    begin = engaged = marks = deadline = None
    late = []
    worst_wrong = worst_back = worst_past = 0.
    direction_error = left_marks = last_bad = None
    max_error = max_speed = max_spin = 0.
    poses = []
    for i, row in enumerate(rows):
        t = times[i]
        poses.append((vector(row['hand_pos']), unit_quat(row['hand_quat'])))
        tail = times[-1]-t <= TOL['hold_s']+EPS
        progress = {}
        error = 0.
        for name in NAMES:
            state = row['parts'][name]
            current = heading(state['quat_wxyz'],axes[name])
            angles[name] += turn(prev[name], current)
            prev[name] = current
            target = targets[name]
            x = angles[name] if target > 0 else -angles[name]
            progress[name] = x
            peaks[name] = max(peaks[name], x)
            worst_wrong = max(worst_wrong, -x)
            worst_back = max(worst_back, peaks[name]-x)
            worst_past = max(worst_past, x-abs(target))
            error = max(error, abs(angles[name]-target))
        if direction_error is None and (worst_wrong > TOL['start_deg']+EPS or
                worst_back > TOL['backslide_deg']+EPS or worst_past > TOL['mark_deg']+EPS):
            direction_error = t
        if begin is None and max(map(abs, progress.values())) > TOL['start_deg']+EPS:
            begin = i
        if deadline is None and max(progress.values()) > TOL['engage_by_deg']+EPS:
            deadline = i
            late = [n for n in NAMES if progress[n] <= TOL['start_deg']+EPS]
        if engaged is None and not late and min(progress.values()) > TOL['start_deg']+EPS:
            engaged = i
        if marks is None and error <= TOL['mark_deg']+EPS:
            marks = i
        if marks is not None and left_marks is None and error > TOL['mark_deg']+EPS:
            left_marks = t
        if tail:
            speed = max(1000*math.hypot(*vector(row['parts'][n]['linvel'])) for n in NAMES)
            spin = max(math.hypot(*vector(row['parts'][n]['angvel'])) for n in NAMES)
            max_error, max_speed, max_spin = max(error,max_error), max(speed,max_speed), max(spin,max_spin)
            if (error > TOL['mark_deg']+EPS or speed > TOL['still_mm_s']+EPS or
                    spin > TOL['still_rad_s']+EPS or not released(row)):
                last_bad = t

    preds = {
        'physics_integrity': dict(ok=integrity(audit)),
        'coordinated': dict(ok=engaged is not None and not late, late=late,
                            deadline_s=None if deadline is None else times[deadline]),
        'directed_rotation': dict(ok=direction_error is None and left_marks is None,
            wrong_deg=worst_wrong, backslide_deg=worst_back, overshoot_deg=worst_past,
            first_violation_s=direction_error, left_marks_s=left_marks, final_deg=angles),
        'one_stroke': stroke(poses, begin, marks),
        'released_on_marks': dict(ok=times[-1]-times[0]+EPS >= TOL['hold_s'] and last_bad is None,
            max_error_deg=max_error, max_mm_s=max_speed, max_rad_s=max_spin, last_violation_s=last_bad)}
    success = all(p['ok'] for p in preds.values())
    stages = []
    previous = 0
    for name, index in zip(STAGES, (begin, engaged, marks, len(rows)-1 if success else None)):
        valid = index is not None and previous is not None and index >= previous
        stages.append(dict(name=name, ok=valid, t=times[index] if valid else None))
        previous = index if valid else None
    return dict(success=success, predicates=preds, stages=stages, tolerances=TOL)


def verify(record_dir):
    root = Path(record_dir)
    try:
        return score(json.loads((root/'scene_spec.json').read_bytes()),
                     [json.loads(s) for s in (root/'trace.jsonl').read_text().splitlines() if s.strip()],
                     json.loads((root/'audit.json').read_bytes()))
    except (OSError, KeyError, ValueError, TypeError, AttributeError, IndexError, OverflowError) as exc:
        return dict(success=False, predicates={'record': dict(ok=False, reason=str(exc))},
                    stages=[dict(name=n, ok=False, t=None) for n in STAGES], tolerances=TOL)


if __name__ == '__main__':
    result = verify(sys.argv[1])
    print(json.dumps(result, indent=2, allow_nan=False))
    sys.exit(0 if result['success'] else 1)
