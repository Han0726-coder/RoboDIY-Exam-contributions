"""Scene module of the RoboDIY Exam task key-card-into-the-holder (OmniGibson: a BEHAVIOR-1K house): pick up the hotel key
card that lies flat on a glass desk top and put it into the card holder's slot.

Coordinates: metres, Z up, the house's frame (hotel_suite_small; only its bedroom_0 is loaded). The arm stands on a
pedestal east of the room's desk (top z 0.820), facing west (-x). On the desk lies a 10 mm glass top in a wooden frame
that stands 5 mm proud of the glass; on it, a hotel key
card (ISO ID-1: 85.6 x 54 x 0.8 mm, PVC, 5-6 g, friction 0.4) lies flat inside a low fixed frame, and a heavy card holder (1.2 kg, felt pad)
stands north of it with one slot (3 x 64 mm, 32 mm deep) leaning back by 15-18 deg. Dynamic parts: the card and the
holder. No declared mechanism.
"""
import math

import numpy as np

from robodiy_sim import author as S

TASK_ID = "key-card-into-the-holder"
TITLE = "Key card into the holder"
GOAL = "Pick up the hotel key card from the glass desk and put it in the card holder."
LEVEL = "easy"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "BEHAVIOR-1K hotel room (OmniGibson 3.9.2) · tool change and 3D print = assumed black-box service (print time charged) · vacuum modeled"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints)."
DESK_Z = 0.820                                # hotel_suite_small desk_sjugsf_0 top (x -5.108..-4.55, y -0.993..2.073)
GLASS_T = 0.010
TOP_Z = DESK_Z + GLASS_T
CARD = (0.0856, 0.054, 0.0008)
CARD_FRAME = {"gap": 0.0015, "width": 0.006, "height": 0.003}   # fixed on the glass round the card: no fingertip gets beside its edges
BASE = [-4.28, 0.10, 0.86]
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-3.95, -0.45, 1.45), (-4.82, 0.15, 0.84), 26.0)
PIP_OFF = (0.16, 0.16, 0.12)
PIP_FOCAL = 40.0
PARTS = {"key_card": ROOT + "/KeyCard", "card_holder": ROOT + "/CardHolder"}
SEALABLE = {"key_card": True, "card_holder": False}
DECLARED_JOINTS = []
IK_SMOOTH = True


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the card's place and turn, the holder's place and turn, the slot's lean (15-18 deg),
    the card's mass. Nothing is hidden beyond the scene itself."""
    rng = np.random.default_rng(500 + int(seed))
    U = lambda a, b: float(rng.uniform(a, b))
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": TOP_Z,
        "robot_base": list(BASE), "robot_base_quat_wxyz": [0.0, 0.0, 0.0, 1.0],          # facing -x (west)
        "card": {"xy": [U(-4.84, -4.76), U(-0.12, 0.02)], "yaw_deg": U(55.0, 125.0), "mass": U(0.005, 0.006), "size": list(CARD), "mu": 0.4},
        "holder": {"xy": [U(-4.88, -4.82), U(0.36, 0.44)], "yaw_deg": U(80.0, 100.0), "slot_deg": float(int(round(U(15.0, 18.0)))), "mass": 1.2},
        "glass": {"center_xy": [-4.829, 0.10], "size": [0.52, 0.90]},
        "station": {"center_xy": [-4.05, -0.50], "top_z": BASE[2] + 0.22, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": TOP_Z + 0.06,
        "hidden": [],
    }
    return spec


def workspace(spec):
    return {"x": [-5.10, -3.70], "y": [-1.10, 0.90], "z": [0.82, 1.50]}


def OG_SCENE(spec):
    return {"scene_model": "hotel_suite_small", "load_room_instances": ["bedroom_0"]}


def OG_OBJECTS(spec):
    return []


# ------------------------------------------------------------------------------------------------ geometry
def _slot_local(th):
    """Slot frame in the holder's frame: u along the slot, w along its depth (up, leaning back by th about x), v its normal."""
    c, s = math.cos(th), math.sin(th)
    P = lambda u, v, w: [u, v * c + w * s, 0.012 + (-v * s + w * c)]
    return P, np.array([1.0, 0, 0]), np.array([0.0, c, -s]), np.array([0.0, s, c])


def slot_geom(pos, quat_wxyz, th_deg):
    """The slot's mouth centre and axes in the world, from the holder's pose."""
    P, u, v, w = _slot_local(math.radians(th_deg))
    R = _quat_mat(quat_wxyz); o = np.asarray(pos, float)
    return {"mouth": o + R @ np.array(P(0.0, 0.0, 0.036)), "u": R @ u, "v": R @ v, "w": R @ w}


def _quat_mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yawq(deg):
    y = math.radians(deg)
    return [math.cos(y / 2), 0.0, 0.0, math.sin(y / 2)]


# ------------------------------------------------------------------------------------------------ build
def build_scene(A, spec, backdrop=False):
    info = {}
    bx, by, bz = spec["robot_base"]
    ped = A.mat("PedestalGrey", (.40, .42, .44), .45, .4)
    A.box(ROOT + "/Pedestal/Body", (bx, by, bz / 2), (0.24, 0.24, bz), ped, .004)
    A.collider_box(ROOT + "/Pedestal/Col", (bx, by, bz / 2), (0.24, 0.24, bz), A.pmat("pedestal", .6, .5))
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.86, .86, .84), stripe=(.85, .15, .15), cabinet=True)
    g = spec["glass"]; gx, gy = g["center_xy"]
    glass = A.mat("Glass", (.72, .86, .86), .04, 0.0, opacity=0.35)
    A.box(ROOT + "/GlassTop/Vis", (gx, gy, DESK_Z + GLASS_T / 2 + 0.0002), (g["size"][0], g["size"][1], GLASS_T), glass, .002)
    A.collider_box(ROOT + "/GlassTop/Col", (gx, gy, DESK_Z + GLASS_T / 2 + 0.0002), (g["size"][0], g["size"][1], GLASS_T), A.pmat("glass", .5, .5))
    rim = A.mat("RimWood", (.36, .24, .15), .6); rpm = A.pmat("rim", .5, .5); hx, hy = g["size"][0] / 2, g["size"][1] / 2
    zr = DESK_Z + 0.0002 + (GLASS_T + 0.005) / 2                     # a 12 mm wooden frame, 5 mm proud of the glass, round it
    for n, c, sz in (("N", (gx, gy + hy + 0.006, zr), (2 * hx + 0.024, 0.012, GLASS_T + 0.005)),
                     ("S", (gx, gy - hy - 0.006, zr), (2 * hx + 0.024, 0.012, GLASS_T + 0.005)),
                     ("E", (gx + hx + 0.006, gy, zr), (0.012, 2 * hy, GLASS_T + 0.005)),
                     ("W", (gx - hx - 0.006, gy, zr), (0.012, 2 * hy, GLASS_T + 0.005))):
        A.box(ROOT + f"/GlassTop/Rim{n}", c, sz, rim, .001)
        A.collider_box(ROOT + f"/GlassTop/RimCol{n}", c, sz, rpm)
    add_card_frame(A, spec, rim, rpm)
    info["card"] = add_card(A, spec)
    info["holder"] = add_holder(A, spec)
    return info


def add_card_frame(A, spec, mat, pm):
    """A low frame fixed on the glass round the card. It lies where the card lies (no draw of its own)."""
    cd = spec["card"]; f = CARD_FRAME; a = math.radians(cd["yaw_deg"]); c, s = math.cos(a), math.sin(a)
    x0, y0 = CARD[0] / 2 + f["gap"], CARD[1] / 2 + f["gap"]; x1, y1 = x0 + f["width"], y0 + f["width"]; z = TOP_Z + 0.0002
    for n, xs, ys in (("A", (x0, x1), (-y1, y1)), ("B", (-x1, -x0), (-y1, y1)), ("C", (-x0, x0), (y0, y1)), ("D", (-x0, x0), (-y1, -y0))):
        pts = [[cd["xy"][0] + c * x - s * y, cd["xy"][1] + s * x + c * y, h] for x in xs for y in ys for h in (z, z + f["height"])]
        A.make_collider(A.hull(ROOT + "/CardFrame/" + n, pts, mat), pm, .0004)


def add_card(A, spec):
    cd = spec["card"]; P = PARTS["key_card"]; L, W, T = CARD
    S.rigid(A, P, (cd["xy"][0], cd["xy"][1], TOP_Z + 0.0002 + T / 2 + 0.0002), cd["yaw_deg"], cd["mass"])
    A.box(P + "/Body", (0, 0, 0), (L, W, T), A.mat("CardWhite", (.93, .93, .95), .35), .0002)
    A.box(P + "/Logo", (-L / 2 + 0.018, 0, T / 2 + 0.0001), (0.024, W - 0.012, 0.0002), A.mat("CardLogo", (.55, .10, .12), .4), .00005)
    A.collider_box(P + "/Col", (0, 0, 0), (L, W, T), A.pmat("card", cd["mu"], cd["mu"]), .0004)
    return {"path": P}


def add_holder(A, spec):
    hd = spec["holder"]; P = PARTS["card_holder"]
    S.rigid(A, P, (hd["xy"][0], hd["xy"][1], TOP_Z + 0.0017), hd["yaw_deg"], hd["mass"])
    metal = A.mat("HolderMetal", (.16, .16, .18), .35, .8); felt = A.mat("Felt", (.10, .10, .10), .9)
    pm = A.pmat("holder", .5, .5)
    Pt, _, _, _ = _slot_local(math.radians(hd["slot_deg"]))
    tb = lambda u0, u1, v0, v1, w0, w1: [Pt(u, v, w) for u in (u0, u1) for v in (v0, v1) for w in (w0, w1)]
    box = lambda lo, hi: [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    pieces = [("Base", box([-0.055, -0.040, 0.0], [0.055, 0.050, 0.012]), metal),
              ("Felt", box([-0.053, -0.038, -0.0015], [0.053, 0.048, 0.0]), felt),
              ("Front", tb(-0.040, 0.040, -0.0115, -0.0015, -0.004, 0.036), metal),
              ("Back", tb(-0.040, 0.040, 0.0015, 0.0115, -0.004, 0.036), metal),
              ("EndA", tb(-0.040, -0.032, -0.0015, 0.0015, -0.004, 0.036), metal),
              ("EndB", tb(0.032, 0.040, -0.0015, 0.0015, -0.004, 0.036), metal),
              ("Floor", tb(-0.032, 0.032, -0.0015, 0.0015, -0.004, 0.004), metal)]
    for n, pts, mat in pieces:
        A.make_collider(A.hull(P + "/" + n, pts, mat), pm, .0004)
    return {"path": P}


def add_lights(A, spec):
    return None


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Pedestal" in p: return "pedestal"
    if "/GlassTop" in p: return "glass_top"
    if "/CardFrame" in p: return "card_frame"
    if "/World/scene_" in p:
        parts = p.split("/")
        return "house:" + (parts[3] if len(parts) > 3 else "?")
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    sp = env.spec; card = env.part_state("key_card"); hold = env.part_state("card_holder")
    g = slot_geom(hold["pos"], hold["quat_wxyz"], sp["holder"]["slot_deg"])
    rnd = lambda v: np.round(np.asarray(v, float), 5).tolist()
    return {"objects": {"key_card": {"pos": rnd(card["pos"]), "quat_wxyz": rnd(card["quat_wxyz"]),
                                     "note": "box 85.6 x 54 x 0.8 mm: local x = its long side, z = its normal"},
                        "card_holder": {"pos": rnd(hold["pos"]), "quat_wxyz": rnd(hold["quat_wxyz"])}},
            "fixtures": {"glass_top_z": round(TOP_Z, 4), "desk_area": {"x": [-5.10, -4.56], "y": [-0.98, 1.0]},
                         "card_size_m": list(CARD),
                         "card_frame": {"center_xy": rnd(sp["card"]["xy"]), "yaw_deg": round(sp["card"]["yaw_deg"], 3), "gap_round_the_card_m": CARD_FRAME["gap"],
                                        "bar_width_m": CARD_FRAME["width"], "top_z": round(TOP_Z + 0.0002 + CARD_FRAME["height"], 4)},
                         "holder": {"slot_mouth_centre": rnd(g["mouth"]), "slot_along_axis": rnd(g["u"]), "slot_depth_axis_up": rnd(g["w"]),
                                    "slot_normal": rnd(g["v"]), "slot_width_m": 0.003, "slot_length_m": 0.064, "slot_depth_m": 0.032,
                                    "slot_tilt_from_vertical_deg": sp["holder"]["slot_deg"]},
                         "robot_base_xyz": sp["robot_base"], "robot_faces": "-x (west)",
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames; a printed vacuum cup)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "desk": ((-4.55, 0.10, 1.35), (-4.82, 0.15, 0.83), 18.0),       # wide enough for the card and the holder of every seed
        "holder_side": ((-4.85, -0.25, 1.00), (-4.85, 0.40, 0.86), 36.0),
    }
