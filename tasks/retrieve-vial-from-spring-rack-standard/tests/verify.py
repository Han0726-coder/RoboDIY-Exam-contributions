"""Score the live poses and contacts of the rack and twelve vials."""
import json
import math
from pathlib import Path

TOL = dict(hold_s=2., settle_s=2., drift_m=.002, slot_radius_m=.009, tilt_deg=15.)
VIAL_RADIUS = math.hypot(.020, .009)
TABLE_Z = .9


def neighbors_seated(parts, rack_x):
    tray = parts['tray']['pos']
    for tier in ('upper', 'lower'):
        origin = tray if tier == 'upper' else (rack_x, 0., TABLE_Z)
        for n in range(6):
            if tier == 'lower' and n == 2:
                continue
            body = parts[tier + str(n)]
            # The prismatic guide fixes the tray orientation.
            expected = (origin[0] + .025 * (n // 2 - 1), origin[1] + .0125 * (2 * (n % 2) - 1),
                        origin[2] + (.025 if tier == 'upper' else .020))
            _, x, y, _ = body['quat_wxyz']
            if math.dist(expected, body['pos']) > TOL['slot_radius_m'] or 1-2*(x*x+y*y) < math.cos(math.radians(TOL['tilt_deg'])):
                return False
    return True


def verify(record_dir):
    root = Path(record_dir)
    spec = json.loads((root/'scene_spec.json').read_text())
    audit = json.loads((root/'audit.json').read_text())
    rows = [json.loads(s) for s in (root/'trace.jsonl').read_text().splitlines() if s]
    rows = [r for r in rows if r['phase'] in ('program','tool_service','post_finish_hold')]
    x0 = spec['rack_x']
    required_parts = {'B7','tray','block','rod','wood','card','bottle'} | {'upper'+str(i) for i in range(6)} | {'lower'+str(i) for i in (0,1,3,4,5)}
    physics = (set(audit['parts']) == required_parts and audit.get('pose_writes_to_parts_after_reset',0) == 0 and
               all(p['rigid_body_enabled'] and not p['kinematic'] and not p['gravity_disabled'] for p in audit['parts'].values()) and
               all(not j.get('enabled',True) or j['declared'] for j in audit['joints_referencing_parts']))
    held_since = held_at = None
    settled = []
    retained = bool(rows)
    table_contact = False
    for r in rows:
        t = r['t']
        parts = r['parts']
        pos = parts['B7']['pos']
        x,y,z = pos
        contacts = [other for pair,hit in r['contacts'].items() if hit['F']>0
                    for names in [pair.split('|')] if 'B7' in names for other in names if other!='B7']
        grasp = r['attached']=='B7' or any(k.startswith(('tool:','robot:')) for k in contacts)
        outside_xy = abs(x-x0)>.0535+VIAL_RADIUS or abs(y)>.0455+VIAL_RADIUS
        clear = outside_xy or z > TABLE_Z+.042+VIAL_RADIUS
        retained = retained and neighbors_seated(parts,x0)
        if held_at is None:
            if clear and grasp and z>TABLE_Z+VIAL_RADIUS and all(k.startswith(('tool:','robot:')) for k in contacts):
                if held_since is None: held_since=t
                if t-held_since >= TOL['hold_s']-1e-5: held_at=t
            else: held_since=None
        if held_at is not None and outside_xy and 'tabletop' in contacts:
            table_contact=True
        if held_at is not None and outside_xy and not grasp and .02<x<.84 and abs(y)<.41 and TABLE_Z < z <= TABLE_Z+VIAL_RADIUS+.001:
            settled.append((t,pos))
        else:
            settled.clear()
            table_contact=False
    still = False
    if settled and settled[-1][0]-settled[0][0] >= TOL['settle_s']-1e-5:
        tail=[p for t,p in settled if t>=settled[-1][0]-TOL['settle_s']-1e-5]
        still=table_contact and math.dist([min(vals) for vals in zip(*tail)],[max(vals) for vals in zip(*tail)]) <= TOL['drift_m']
    checks=dict(physics_integrity=physics, others_in_slots=retained, held_clear=held_at is not None, released_on_worktop=still)
    done=all(checks.values())
    return dict(success=done, predicates={k:{'ok':v} for k,v in checks.items()}, tolerances=TOL,
                stages=[dict(name='held clear',ok=held_at is not None,t=held_at),
                        dict(name='done',ok=done,t=rows[-1]['t'] if done else None)])
