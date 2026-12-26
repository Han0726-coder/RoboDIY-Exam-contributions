"""RoboDIY port of frozen r7 geometry; model admission is independently gated."""
from copy import deepcopy

TASK_ID = 'dock-the-egg-tray'
VARIANT = 'select_load_dock_and_restore_v1'
BASE = {
    'task': TASK_ID, 'variant': VARIANT, 'seed': 0,
    'robot_base': [0., 0., .912], 'worktop_z': .9,
    'clear_top_z':1.18,
    'delivery_shelf':{'center_xy':[.67,.50],'inside_xy':[.32,.26],'roof_underside_z':.986},
    'station': {'center_xy': [-.08, .58], 'top_z': 1.05,
                'opening': [.40, .46], 'depth': .42},
    'carton_initial': [.45, -.43, .952],
    'retrieval_box': {'center_xy':[.45,-.43], 'inside_xy':[.52,.72], 'rim_z':1.02, 'wall_m':.012},
    'carton_work_xy': [-.35,-.35],
    'plate_initial': [.28, .17, .922],
    'carton_storage_xy': [-.35, -.35],
    'plate_delivery_xy': [.67, .50],
    'carton_inside_size': [.28, .24],
    'carton_bottom_gap_m': .048,
    'carton_support_feet': {'x_centres': [-.133,.133], 'y_centres': [-.09,.09], 'size': [.014,.04,.048], 'z_centre': -.028},
    'balanced_support_revision': 'two-foot carton and loaded tray r7',
    'plate_inside_size': [.22, .17],
    'carton_wall_height_m': .064,
    'carton_handle_local': [.175, 0., .065],
    'carton_extraction_handle_local': [-.175,0.,.065],
    'egg_radii': [.021, .021, .027],
    'carton_slots': [[-.065,-.045,.024],[.065,-.045,.024],[-.065,.045,.024],[.065,.045,.024]],
    'plate_slots': [[-.05, 0., .032], [.05, 0., .032]],
    'egg_names': ['egg_orange', 'egg_white', 'egg_blue', 'egg_green'],
    'requested': {'egg_orange': 0},
    'retained': {'egg_white': 1, 'egg_blue': 2, 'egg_green':3},
    'lid_hinge_local': [0., .126, .068],
    'limits': {'maximum_prints': 3, 'first_print_cost_s': 60.,
               'simulated_budget_s': 900., 'final_still_s': 2.,
               'final_position_span_max_m': .002,
               'final_orientation_span_max_deg': 2.},
    'commissioning_only': False,
    'egg_bottom_flat_z_local_m':-.020,
    'disclosure': 'Flat-bottom rigid egg-shaped proxies for stable seating. No shell fracture simulation or hidden force-only failure. No required tool count.',
}


def make_spec(seed, variant=None):
    import numpy as np
    rng=np.random.default_rng(int(seed))
    spec=deepcopy(BASE)
    spec.update(seed=int(seed),hidden=['egg_friction'],egg_friction=float(rng.uniform(.45,.60)))
    def shift(xy,dx,dy):
        xy[0]+=float(rng.uniform(-dx,dx))
        xy[1]+=float(rng.uniform(-dy,dy))
    shift(spec['carton_initial'],.012,.012)
    shift(spec['plate_initial'],.012,.010)
    shift(spec['delivery_shelf']['center_xy'],.012,.008)
    spec['plate_delivery_xy']=spec['delivery_shelf']['center_xy'][:]
    return spec
