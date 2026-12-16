"""Grade the contact record of the tube cleaning episode."""
import json
from pathlib import Path

import numpy as np

TOL = dict(coverage=.90, per_patch=.75,
           still_s=2., drift_m=.002, clear_m=.015)


def verify(record_dir):
    root = Path(record_dir)
    audit = json.loads((root / 'audit.json').read_text())
    seed_spec = json.loads((root / 'scene_spec.json').read_text())
    radius = seed_spec['working_bore_radius_m']
    rows = [json.loads(line) for line in (root / 'trace.jsonl').read_text().splitlines() if line]
    final = rows[-1]
    final_t = final['t']
    tail = [row for row in rows if row['t'] >= final_t - TOL['still_s'] - 1e-6]
    support_time = final['placement_released_checkpoint_t']
    body_audit = audit['parts']
    integrity = (set(body_audit) == {'rack', 'tube'} and
                 all(s['rigid_body_enabled'] and not s['gravity_disabled'] and not s['kinematic']
                     for s in body_audit.values()) and
                 not any(j.get('enabled', True) and not j['declared'] for j in audit['joints_referencing_parts']))
    peak = 0.
    inner_peak = 0.
    stock_depth = None
    cleaned_t = None
    patch_counts = [0] * 4
    for row in rows:
        for sample in row['raw_tube_contact_samples']:
            if not sample['other'].startswith(('tool:', 'robot:')):
                continue
            force = sample['impulse_norm_N']
            peak = max(peak, force)
            wall_z = [z for x, y, z in sample['local_points_m']
                      if abs(np.hypot(x, y) - radius) <= .0015 and -.092 <= z <= .064]
            if wall_z and support_time is not None and sample['t'] >= support_time and sample['other'] == 'tool:T00':
                depth = seed_spec['tube']['length'] / 2 - min(wall_z)
                stock_depth = depth if stock_depth is None else max(depth, stock_depth)
            if wall_z:
                inner_peak = max(inner_peak, force)
        cleaned = set(row['soil_cleaned_cells'])
        patch_counts = [len(cleaned.intersection(range(9*p, 9*p+9))) for p in range(4)]
        if (cleaned_t is None and support_time is not None and row['t'] >= support_time and
            sum(patch_counts) >= 36 * TOL['coverage'] and min(patch_counts) >= 9 * TOL['per_patch']):
            cleaned_t = row['t']
    stable = final_t - tail[0]['t'] >= TOL['still_s'] - .035
    drift = {}
    tilt = {}
    for name in ('tube', 'rack'):
        positions = np.array([row['parts'][name]['pos'] for row in tail])
        drift[name] = float(np.linalg.norm(np.ptp(positions, axis=0)))
        quats = np.asarray([row['parts'][name]['quat_wxyz'] for row in tail])
        cos_tilt = 1 - 2 * (quats[:, 1]**2 + quats[:, 2]**2)
        tilt[name] = float(np.degrees(np.arccos(np.clip(cos_tilt.min(), -1, 1))))
        stable = stable and drift[name] <= TOL['drift_m']
    clear = all(row['tcp'][2] >= row['parts']['tube']['pos'][2] + .095 + TOL['clear_m'] for row in tail)
    checks = dict(physics_integrity=integrity, tube_supported=support_time is not None,
                  patches_clean=cleaned_t is not None,
                  released_and_still=stable and all(row['placement_released_now'] for row in tail),
                  tool_clear=clear)
    success = all(checks.values())
    times = [('tube supported', support_time), ('patches clean', cleaned_t),
             ('done', final_t if success else None)]
    return {'success': bool(success), 'predicates': {k: {'ok': bool(v)} for k,v in checks.items()},
            'stages': [{'name': k, 'ok': v is not None, 't': v} for k,v in times],
            'metrics': {'patch_counts': patch_counts, 'peak_tube_N': peak, 'peak_inner_N': inner_peak,
                        'deepest_seated_stock_wall_contact_m': stock_depth,
                        'final_window_drift_m': drift, 'final_window_tilt_deg': tilt,
                        'cells_above_required': sum(patch_counts) - 33,
                        'min_patch_cells_above_required': min(patch_counts) - 7},
            'tolerances': TOL}
