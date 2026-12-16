"""Seeded test tube and rack dimensions, in metres."""
import math

import numpy as np

TASK_ID = 'clean-test-tube-interior'

def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    tube_x = float(rng.uniform(.470, .510))
    rack_y = float(rng.uniform(-.005, .045))
    inner_radius = float(rng.uniform(.0128, .0148))
    # Patch positions are visible through the glass. Only the bore radius is hidden.
    rotation = float(rng.uniform(0., 360.))
    stains = [
        {'angle_deg': (rotation + 90 * i + float(rng.uniform(-12., 12.))) % 360,
         'center_depth_m': float(rng.uniform(.049, .065))}
        for i in range(4)
    ]
    return {
        'task': TASK_ID, 'seed': seed, 'units': 'm', 'hidden': ['working_bore_radius_m'], 'working_bore_radius_m': inner_radius,
        'worktop_z': .9, 'robot_base': [0., 0., .912], 'clear_top_z': 1.3,
        'station': {'center_xy': [.04, .58], 'top_z': 1.2,
                    'opening': [.25, .15], 'depth': .34},
        'rack': {'center_xy': [.46, rack_y], 'base_size': [.26, .22, .01],
                 'assembled_mass_kg': 4.97, 'post_pitch': .1,
                 'yaw_deg': float(rng.uniform(-10., 10.)),
                 'crossbar_bottom_above_bench': .138,
                 'crossbar_thickness': .012,
                 'cup_bore': .040, 'cup_floor_above_bench': .014,
                 'cup_depth': .012, 'upper_guide_bore': .044, 'cup_entry_bore': .044, 'cup_outer_diameter': .050, 'cup_leadin_height': .003},
        'tube': {'length': .19, 'mouth_radius': .0155, 'outer_radius': .017,
                 'bottom_thickness': .003, 'mass_kg': .136,
                 'initial_center': [tube_x, .30, .941],
                 'initial_quat_wxyz': [math.sqrt(.5), math.sqrt(.5), 0., 0.]},
        'initial_cradles': {'y_centers_m': [.232, .368], 'width_m': .016,
                            'inner_x_m': .005, 'outer_x_m': .023},
        'limits': {'sim_budget_s': 900., 'prints_max': 3,
                   'placement_retention_s': 2.},
        'cleaning': {'target': 'tube_inner_wall', 'stains': stains, 'coverage_required':.9, 'minimum_patch_fraction':.75, 'contact_force_min_N':.03, 'minimum_contact_stroke_m':.003},
    }

