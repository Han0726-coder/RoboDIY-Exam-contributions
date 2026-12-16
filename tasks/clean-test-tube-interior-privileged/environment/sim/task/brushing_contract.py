"""Contact-and-stroke bookkeeping, not a physical or formal PASS.

All points and TCP positions are measured in the actual tube's moving frame.
Cleaning is a stated task effect of sustained brushing contact; no body dynamics
are changed by this module. Stationary touching and separated pokes do not count.
"""
import math


def cells(radius, stains, rim_z):
    result = []
    for patch, stain in enumerate(stains):
        for da in (-10., 0., 10.):
            theta = math.radians(stain['angle_deg'] + da)
            for row in (-.010, 0., .010):
                z = rim_z - stain['center_depth_m'] + row
                result.append({'id': len(result), 'patch': patch,
                               'theta': theta,
                               'point': [radius * math.cos(theta), radius * math.sin(theta), z]})
    return result


def inner_wall_points(sample, radius):
    return [
        point for point in sample.get('local_points_m', [])
        if len(point) == 3 and all(math.isfinite(float(x)) for x in point)
        and abs(math.hypot(point[0], point[1]) - radius) <= .0015
        and -.092 <= point[2] <= .064
    ]


class Coverage:
    def __init__(self, radius, stains, rim_z):
        self.radius = radius
        self.cells = cells(radius, stains, rim_z)
        self.stains = stains
        self.stats = {}
        self.cleaned = set()
        self.early_contacts = 0

    def feed(self, sample, placed_at, *, supported):
        if sample.get('other') != 'tool:' + str(sample.get('mounted_tool', '')):
            return
        force = float(sample.get('impulse_norm_N', 0.))
        if not math.isfinite(force) or force < .03:
            return
        t = float(sample['t'])
        if not math.isfinite(t):
            return
        tcp = sample['tool_tcp_in_tube_frame_m']
        if len(tcp) != 3 or not all(math.isfinite(float(x)) for x in tcp):
            return
        points = inner_wall_points(sample, self.radius)
        if not points:
            return
        if placed_at is None or t < placed_at:
            self.early_contacts += 1
            return
        if not supported:
            return
        for cell in self.cells:
            k = cell['id']
            if k in self.cleaned or not any(math.dist(p, cell['point']) <= .0045 for p in points):
                continue
            tangent = [-math.sin(cell['theta']), math.cos(cell['theta'])]
            u = tcp[0] * tangent[0] + tcp[1] * tangent[1]
            z = tcp[2]
            old = self.stats.get(k)
            if old is None or not 0. <= t - old['last_t'] <= .05:
                old = {'last_t': t, 'duration': 0., 'u_min': u, 'u_max': u,
                       'z_min': z, 'z_max': z, 'stroke_m': 0.}
                self.stats[k] = old
            else:
                old['duration'] += min(t - old['last_t'], 1 / 240.)
            old['last_t'] = t
            old['u_min'] = min(old['u_min'], u)
            old['u_max'] = max(old['u_max'], u)
            old['z_min'] = min(old['z_min'], z)
            old['z_max'] = max(old['z_max'], z)
            old['stroke_m'] = max(old['u_max'] - old['u_min'], old['z_max'] - old['z_min'])
            if old['duration'] >= .05 and old['stroke_m'] >= .003:
                self.cleaned.add(k)

    def observation(self):
        return {
            'cleaned_cells': len(self.cleaned),
            'total_cells': len(self.cells),
            'patches': [
                {
                    'id': patch,
                    'tube_frame_angle_deg': self.stains[patch]['angle_deg'],
                    'cleaned_cells': sum(c['id'] in self.cleaned for c in self.cells if c['patch'] == patch),
                    'total_cells': sum(c['patch'] == patch for c in self.cells),
                }
                for patch in range(4)
            ],
        }

    def state(self):
        return {'soil_cells_total': len(self.cells), 'soil_cleaned_cells': sorted(self.cleaned),
                'soil_coverage_fraction': len(self.cleaned) / len(self.cells),
                'brushing_before_placement_samples': self.early_contacts,
                'soil_cell_contact_strokes': self.stats}
