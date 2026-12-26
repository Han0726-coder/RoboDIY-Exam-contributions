"""Scene module of the RoboDIY Exam task pizza-service-clear-plate-cover (OmniGibson: a BEHAVIOR-1K house): the steel
warming dome stands on the round pizza board; clear the board (the dome to the side table), move the pizza from the
baking sheet onto the board, then cover it with the dome.

Coordinates: metres, Z up, the house's frame (Beechwood_0_int; only its kitchen is loaded). The arm stands on a cart east
of the kitchen island, facing west (-x) over the island top (z 0.87). On the island: a rimmed baking sheet (380 x 420 mm)
holding a BEHAVIOR pepperoni pizza (264-302 mm, 0.75 kg), and the round wooden pizza board (380 mm) north of it, with
the warming dome (outer 340 mm, 75 mm tall; a polished 24 mm knob with a ring groove) standing on it, centred. A low side
table south of the arm (top z 0.75) is empty. Hidden: the dome's mass (a light one or a heavy cast one) and the baking
sheet's friction. Dynamic parts: the pizza (BEHAVIOR), the sheet, the board, the dome. No declared mechanism.
"""
import math

import numpy as np

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

TASK_ID = "pizza-service-clear-plate-cover"
TITLE = "Pizza service: clear the board, plate the pizza, cover it"
GOAL = ("The warming dome is standing on the pizza board. Clear the board, move the pizza from the baking sheet onto the "
        "board, then cover the pizza with the warming dome.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = "BEHAVIOR-1K kitchen (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · dome mass hidden"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). The dome's mass and the baking sheet's grip are not reported."
ISLAND_Z = 0.8698                             # the kitchen island's top (measured: its countertop collider)
CART_Z = 0.780                                # the arm's base, on its cart
TABLE_Z = 0.750                               # the side table's top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -7.10, 1.75), (-0.05, -7.55, 0.90), 24.0)
PIP_OFF = (0.20, 0.22, 0.14)
PIP_FOCAL = 34.0
PARTS = {"tray": ROOT + "/Tray", "board": ROOT + "/Board", "dome": ROOT + "/Dome"}     # + "pizza" (BEHAVIOR; og_backend adds it)
SEALABLE = {"tray": False, "board": False, "dome": False, "pizza": False}
DECLARED_JOINTS = []
IK_SMOOTH = True
PIZZA_R_AT_SCALE_1 = 0.2358                   # the BEHAVIOR pizza vyfhkm: radius at scale 1 (measured)
PIZZA_H_AT_SCALE_1 = 0.0300                   # its thickness at scale 1 (measured)
PIZZA_ORIGIN_AT_SCALE_1 = 0.0075              # its origin above its underside at scale 1 (measured: 4.5 mm at scale 0.60)
PAN = {"lx": 0.38, "ly": 0.42, "rim_h": 0.016, "floor_t": 0.002, "wall_t": 0.002, "flare": 0.004, "mass": 0.6}
BOARD = {"d": 0.380, "t": 0.025, "mass": 1.6, "mu": 0.5}
DOME = {"d": 0.340, "wall": 0.003, "h": 0.075, "top": 0.003, "knob_d": 0.024, "knob_h": 0.040, "groove_z0": 0.020,
        "groove_h": 0.004, "groove_depth": 0.0025, "knob_mu": 0.1, "mu": 0.5}
TABLE = {"size": 0.36, "t": 0.03}


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: where the sheet sits and where the pizza lies on it (and the pizza's size and turn),
    the board's place (the dome stands on it, centred), the dome's turn; hidden: the dome's mass (a light dome or a heavy
    cast one) and the sheet's friction against the pizza."""
    rng = np.random.default_rng(3300 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    pan = [-0.17 + j(0.02), -7.64 + j(0.015)]
    scale = 0.60 + j(0.04)
    r = PIZZA_R_AT_SCALE_1 * scale
    slack_x = max(0.0, PAN["lx"] / 2 - PAN["wall_t"] - r - 0.008)
    slack_y = max(0.0, PAN["ly"] / 2 - PAN["wall_t"] - r - 0.008)
    pizza_xy = [pan[0] + j(min(0.02, slack_x)), pan[1] + j(min(0.02, slack_y))]
    heavy = bool(rng.random() >= 0.25)
    dome_mass = float(rng.uniform(2.1, 2.6)) if heavy else 0.35
    pan_mu = float(rng.choice([0.15, 0.30, 0.55, 0.80]))
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": ISLAND_Z,
        "robot_base": [0.40, -7.42, CART_Z], "robot_base_quat_wxyz": [0.0, 0.0, 0.0, 1.0],     # facing -x (west)
        "pan": {"center_xy": pan, **PAN, "mu": pan_mu},
        "pizza": {"xy": pizza_xy, "scale": scale, "radius": r, "height": PIZZA_H_AT_SCALE_1 * scale, "yaw_deg": float(rng.uniform(-180, 180)),
                  "mass": 0.75, "origin_above_underside": PIZZA_ORIGIN_AT_SCALE_1 * scale},
        "board": {"center_xy": [-0.17 + j(0.01), -7.205 + j(0.006)], **BOARD},
        "table": {"center_xy": [0.30, -8.05], "top_z": TABLE_Z, **TABLE},
        "dome": {"center_xy": None, "rim_z": ISLAND_Z + BOARD["t"], "yaw_deg": float(rng.uniform(0.0, 30.0)), "mass": dome_mass, **DOME},
        "station": {"center_xy": [0.40, -6.82], "top_z": CART_Z + 0.30, "opening": [0.40, 0.22], "depth": 0.34},   # wide: the tongs span 320 mm
        "clear_top_z": ISLAND_Z + 0.15,           # above the knob of the dome on the board (z 1.013): higher up the arm may change its configuration
        "limits": {"board_xy_mm": 40.0},
        "hidden": ["dome.mass", "pan.mu"],
    }
    spec["dome"]["center_xy"] = list(spec["board"]["center_xy"])          # the dome starts on the board, centred
    spec["derived"] = {"pan_floor_top_z": ISLAND_Z + PAN["floor_t"], "board_top_z": ISLAND_Z + BOARD["t"],
                       "dome_inner_r": DOME["d"] / 2 - DOME["wall"],
                       "knob_top_above_rim": DOME["h"] + DOME["top"] + DOME["knob_h"]}
    return spec


def workspace(spec):
    return {"x": [-0.60, 0.75], "y": [-8.30, -6.55], "z": [0.78, 1.50]}


# ------------------------------------------------------------------------------------------------ OmniGibson
def OG_SCENE(spec):
    return {"scene_model": "Beechwood_0_int", "load_room_instances": ["kitchen_0"]}


def OG_OBJECTS(spec):
    p = spec["pizza"]; y = math.radians(p["yaw_deg"])
    return [{"name": "pizza", "category": "pizza", "model": "vyfhkm", "scale": [p["scale"]] * 3, "mass": p["mass"],
             "position": [p["xy"][0], p["xy"][1], spec["derived"]["pan_floor_top_z"] + p["origin_above_underside"] + 0.0008],
             "orientation": [0.0, 0.0, math.sin(y / 2), math.cos(y / 2)], "part": True}]


# ------------------------------------------------------------------------------------------------ geometry helpers
def _cyl(r, z0, z1, n=24, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase), z] for k in range(n) for z in (z0, z1)]


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    cart = A.mat("CartGrey", (.42, .44, .46), .45, .4)
    A.box(ROOT + "/Cart/Top", (bx, by, bz - 0.015), (0.50, 0.50, 0.03), cart, .003)
    A.box(ROOT + "/Cart/Body", (bx, by, (bz - 0.03) / 2), (0.44, 0.44, bz - 0.03), A.mat("CartBody", (.30, .31, .33), .5, .3), .004)
    A.collider_box(ROOT + "/Cart/Col", (bx, by, bz / 2), (0.50, 0.50, bz), A.pmat("cart", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    info["table"] = add_table(A, spec)
    info["tray"] = add_tray(A, spec)
    info["board"] = add_board(A, spec)
    info["dome"] = add_dome(A, spec)
    return info


def add_table(A, spec):
    t = spec["table"]; cx, cy = t["center_xy"]; h = t["size"] / 2; zt = t["top_z"]
    oak = A.mat("Oak", (.45, .30, .18), .6); pm = A.pmat("table", .6, .5)
    P = ROOT + "/SideTable"
    A.box(P + "/Top", (cx, cy, zt - t["t"] / 2), (t["size"], t["size"], t["t"]), oak, .003)
    A.collider_box(P + "/TopCol", (cx, cy, zt - t["t"] / 2), (t["size"], t["size"], t["t"]), pm)
    for sx in (-1, 1):
        for sy in (-1, 1):
            lx, ly = cx + sx * (h - 0.03), cy + sy * (h - 0.03)
            A.box(P + f"/Leg{sx}{sy}", (lx, ly, (zt - t["t"]) / 2), (0.036, 0.036, zt - t["t"]), oak, .002)
            A.collider_box(P + f"/LegCol{sx}{sy}", (lx, ly, (zt - t["t"]) / 2), (0.036, 0.036, zt - t["t"]), pm)
    return {"path": P}


def add_tray(A, spec):
    """The rimmed baking sheet: floor + 4 flared walls + rolled lips (one rigid body). Its friction is hidden."""
    p = spec["pan"]; cx, cy = p["center_xy"]; P = PARTS["tray"]
    S.rigid(A, P, (cx, cy, ISLAND_Z + 0.0005), 0.0, p["mass"])
    lk = A.mat("SheetPan", (.16, .16, .17), .42, .85)
    pm = A.pmat(f"pan_{int(round(p['mu'] * 100))}", p["mu"], p["mu"], "average")
    hx, hy, tf, tw, fl, zt = p["lx"] / 2, p["ly"] / 2, p["floor_t"], p["wall_t"], p["flare"], p["floor_t"] + p["rim_h"]
    parts = [_box([-hx, -hy, 0.0], [hx, hy, tf])]
    for sx in (-1, 1):
        parts.append([[sx * (hx - tw), -hy, 0], [sx * hx, -hy, 0], [sx * (hx - tw + fl), -hy, zt], [sx * (hx + fl), -hy, zt],
                      [sx * (hx - tw), hy, 0], [sx * hx, hy, 0], [sx * (hx - tw + fl), hy, zt], [sx * (hx + fl), hy, zt]])
        a, b = sorted((sx * (hx + fl - 0.005), sx * (hx + fl + 0.001)))
        parts.append(_box([a, -hy - fl, zt - 0.004], [b, hy + fl, zt + 0.0015]))
    for sy in (-1, 1):
        parts.append([[-hx, sy * (hy - tw), 0], [-hx, sy * hy, 0], [-hx, sy * (hy - tw + fl), zt], [-hx, sy * (hy + fl), zt],
                      [hx, sy * (hy - tw), 0], [hx, sy * hy, 0], [hx, sy * (hy - tw + fl), zt], [hx, sy * (hy + fl), zt]])
        a, b = sorted((sy * (hy + fl - 0.005), sy * (hy + fl + 0.001)))
        parts.append(_box([-hx - fl, a, zt - 0.004], [hx + fl, b, zt + 0.0015]))
    for k, pts in enumerate(parts):
        A.make_collider(A.hull(P + f"/P{k}", pts, lk), pm, .0005)
    return {"path": P}


def add_board(A, spec):
    b = spec["board"]; cx, cy = b["center_xy"]; P = PARTS["board"]
    S.rigid(A, P, (cx, cy, ISLAND_Z + 0.0005), 0.0, b["mass"])
    h = A.hull(P + "/Wood", _cyl(b["d"] / 2, 0.0, b["t"], n=32), A.mat("BoardWood", (.72, .52, .30), .6))
    A.make_collider(h, A.pmat("board", b["mu"], b["mu"]), .0005)
    return {"path": P}


def add_dome(A, spec):
    """The warming dome: 24 wall panels, the top plate and the polished knob with its ring groove (one rigid body, open
    at the bottom, resting on its rim). Its mass is hidden."""
    d = spec["dome"]; cx, cy = d["center_xy"]; P = PARTS["dome"]
    S.rigid(A, P, (cx, cy, d["rim_z"] + 0.0005), d["yaw_deg"], d["mass"])
    steel = A.mat("DomeSteel", (.78, .79, .80), .25, .9); chrome = A.mat("KnobChrome", (.86, .87, .89), .12, 1.0)
    groove = A.mat("KnobGroove", (.35, .35, .37), .3, 1.0)
    pm = A.pmat("dome", d["mu"], d["mu"]); km = A.pmat("knob", d["knob_mu"], d["knob_mu"], "min")
    n = 24; ro = d["d"] / 2; ri = ro - d["wall"]; c = math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        # it stands on four of its panels, 0.1 mm lower than the others: on all 24 the load jumped from one to the next, and the dome crept over the board by itself (6 mm in 100 s)
        pts = [[r * math.cos(a) / c, r * math.sin(a) / c, z] for a in (a0, a1) for r in (ri, ro) for z in (0.0 if k % 6 else -0.0001, d["h"])]
        A.make_collider(A.hull(P + f"/Wall{k}", pts, steel), pm, .0005)
    zt = d["h"] + d["top"]
    A.make_collider(A.hull(P + "/Top", _cyl(ro / c, d["h"], zt, n=n), steel), pm, .0005)
    g0, g1 = zt + d["groove_z0"], zt + d["groove_z0"] + d["groove_h"]
    kr = d["knob_d"] / 2
    A.make_collider(A.hull(P + "/KnobLow", _cyl(kr, zt, g0), chrome), km, .0003)
    A.make_collider(A.hull(P + "/KnobGroove", _cyl(kr - d["groove_depth"], g0, g1), groove), km, .0003)
    A.make_collider(A.hull(P + "/KnobHigh", _cyl(kr, g1, zt + d["knob_h"]), chrome), km, .0003)
    return {"path": P}


def add_lights(A, spec):
    return None                                       # the house is lit


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/SideTable" in p: return "side_table"
    if "/Cart" in p: return "cart"
    if "/World/scene_" in p:                          # the house: floors, walls, the island's countertop, cabinets
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def hud(env):
    try:
        z = env.part_state("dome")["pos"][2] - env.spec["table"]["top_z"]
        return f"Measured: dome rim {1000 * z:.0f} mm above the side table"
    except Exception:
        return ""


def _aabb(c, r, z0, z1):
    return [[round(c[0] - r, 4), round(c[1] - r, 4), round(z0, 4)], [round(c[0] + r, 4), round(c[1] + r, 4), round(z1, 4)]]


def privileged_observation(env):
    sp = env.spec; pz = env.part_state("pizza"); tr = env.part_state("tray"); bd = env.part_state("board"); dm = env.part_state("dome")
    r = sp["pizza"]["radius"]; pa = sp["pan"]; d = sp["dome"]
    rnd = lambda v, n=5: np.round(np.asarray(v, float), n).tolist()
    return {"objects": {
                "pizza": {"pos": rnd(pz["pos"]), "quat_wxyz": rnd(pz["quat_wxyz"]), "diameter_m": round(2 * r, 4),
                          "thickness_m": round(sp["pizza"]["height"], 4), "mass_kg": sp["pizza"]["mass"],
                          "aabb": _aabb(pz["pos"], r, pz["pos"][2] - sp["pizza"]["origin_above_underside"], pz["pos"][2] - sp["pizza"]["origin_above_underside"] + sp["pizza"]["height"]),
                          "underside_below_pos_m": round(sp["pizza"]["origin_above_underside"], 4),
                          "note": "rigid (BEHAVIOR-1K pepperoni pizza); its underside is underside_below_pos_m below pos"},
                "tray": {"pos": rnd(tr["pos"]), "quat_wxyz": rnd(tr["quat_wxyz"]),
                         "aabb": [[round(tr["pos"][0] - pa["lx"] / 2 - pa["flare"], 4), round(tr["pos"][1] - pa["ly"] / 2 - pa["flare"], 4), round(tr["pos"][2], 4)],
                                  [round(tr["pos"][0] + pa["lx"] / 2 + pa["flare"], 4), round(tr["pos"][1] + pa["ly"] / 2 + pa["flare"], 4), round(tr["pos"][2] + pa["floor_t"] + pa["rim_h"], 4)]],
                         "note": "rimmed baking sheet; pos = centre of its floor's underside; its grip on the pizza is not reported"},
                "board": {"pos": rnd(bd["pos"]), "quat_wxyz": rnd(bd["quat_wxyz"]), "diameter_m": sp["board"]["d"], "thickness_m": sp["board"]["t"]},
                "dome": {"pos": rnd(dm["pos"]), "quat_wxyz": rnd(dm["quat_wxyz"]),
                         "note": "pos = centre of the rim plane; mass not reported (a light dome or a heavy cast one)"}},
            "fixtures": {"tray_floor_top_z": round(sp["derived"]["pan_floor_top_z"], 5),
                         "board_centre_xy": rnd(bd["pos"][:2]), "board_top_z": round(bd["pos"][2] + sp["board"]["t"], 5),
                         "dome": {"outer_diameter_m": d["d"], "inner_diameter_m": round(d["d"] - 2 * d["wall"], 4), "inner_height_m": d["h"],
                                  "top_plate_m": d["top"], "knob_diameter_m": d["knob_d"], "knob_height_m": d["knob_h"],
                                  "knob_top_above_rim_m": round(sp["derived"]["knob_top_above_rim"], 4),
                                  "knob_groove": {"bottom_above_top_plate_m": d["groove_z0"], "height_m": d["groove_h"], "depth_m": d["groove_depth"]},
                                  "knob_friction": "polished: mu 0.1 against anything"},
                         "side_table": {"top_z": sp["table"]["top_z"], "center_xy": sp["table"]["center_xy"], "size_m": sp["table"]["size"]},
                         "island_top_z": ISLAND_Z, "robot_base_xyz": sp["robot_base"], "robot_faces": "-x (west)",
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "island": ((-0.10, -7.42, 2.20), (-0.17, -7.42, 0.88), 28.0),      # above the arm: lower and further back it stands inside the elbow
        "side_table": ((0.85, -8.30, 1.30), (0.30, -8.05, 0.78), 32.0),
    }
