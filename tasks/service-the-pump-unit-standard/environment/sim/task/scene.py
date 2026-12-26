"""Scene module of the RoboDIY Exam task service-the-pump-unit.

One pump unit on a maintenance bench, two jobs due in one visit. On a common steel base plate stand
  * the valve body (robot's middle): a flush cover held by two slotted screws and by the line vacuum, an old gasket under
    it, and a vent plug (13 mm hex) at the bottom of a deep pocket in a boss cast onto the body;
  * the vertical drive shaft in its stand (0.30 m to the robot's right of the valve): from the top a guard cap with a
    captive 13 mm nut at the bottom of its well, a circlip, a press-fitted flat-belt pulley and a drive key.
Beside them: the new gasket on a tray, a scrap bin, a parts tray, a mat, a key rack and the new pulley.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a part can
touch is a real PhysX collider; the room, the hose, the cable and the pipe stubs are visual only.

Declared mechanisms (DECLARED_JOINTS, all under /World/Cell/Mech; true force limits, switched only by extra_state):
  * vent plug and cover screws: links of fixed-base articulations, a revolute joint with a Coulomb friction torque
    (saturated damping drive) and a one-sided stop at the seat; each thread hand is hidden;
  * cover clamp: a fixed joint cover <-> world, released only while the vent plug is open >= 1 turn AND both cover screws
    are backed out >= 2 turns; re-created when the cover is seated again and both screws are back within 30 deg of their seat;
  * guard cap and captive nut: a floating articulation (the cap the root link, the nut on a revolute joint with a Coulomb
    friction torque, hidden, and limits that let it turn only the loosening way, hidden). A fixed joint world -> cap
    stands for the thread: the hook disables it when the nut has turned two full turns the loosening way;
  * circlip: a floating articulation (the band the root, each lug on a spring slide of hidden stiffness); the groove is a
    fixed joint world -> band, lowered to 0.3 N once both lugs have been spread 0.7 mm;
  * press fit of a pulley on the journal: a D6 joint world -> pulley, all axes free, with a velocity-0 drive along the
    shaft capped at the hidden force, and small ones against turning and rocking: it exists only while the pulley is within
    10 mm of its seat, for either pulley, either way;
  * the old key's seat: a breakable D6 joint world -> key that resists only lifting (hidden force).
The downward load that a tool puts on the new pulley outside its hub is measured (hub_out_impulse_Ns), not simulated.
"""
import math

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "service-the-pump-unit"
TITLE = "Pump unit service: vent plug, gasket, circlip, pulley and key"
GOAL = ("Service the pump unit. Valve: open the vent plug, replace the gasket under the cover (old gasket into the scrap bin), "
        "put the cover back, screw it down and close the vent plug. Drive shaft: take off the guard cap, the circlip, the worn "
        "pulley and the old key, then fit the new key and the new pulley, pressed down to its seat.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = ("Tool change and 3D print = assumed black-box service · vent plug, screws, cover clamp, nut, circlip, press fits, key seat "
          "= declared joints (forces and thread hands hidden) · load outside the pulley's hub measured")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 8 prints). Hidden: four thread hands, the label spot, the groove depth, every torque and force."
BENCH_Z = 0.80

Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.46, -0.12, 1.62), (0.36, -0.09, 0.93), 24.0)
PIP_OFF = (0.18, -0.02, 0.15)
PIP_FOCAL = 40.0
CAP_ART, RING_ART = ROOT + "/Mech/CapNut", ROOT + "/Mech/Circlip"
VALVE_PARTS = {"cover": ROOT + "/Cover", "old_gasket": ROOT + "/OldGasket", "new_gasket": ROOT + "/NewGasket"}
SHAFT_PARTS = {"cap": CAP_ART + "/Cap", "nut": CAP_ART + "/Nut",
               "ring": RING_ART + "/Ring", "lug_l": RING_ART + "/LugL", "lug_r": RING_ART + "/LugR",
               "old_pulley": ROOT + "/OldPulley", "old_key": ROOT + "/OldKey",
               "new_pulley": ROOT + "/NewPulley", "new_key": ROOT + "/NewKey"}
PARTS = {**VALVE_PARTS, **SHAFT_PARTS}
SEALABLE = {k: k == "cover" for k in PARTS}
CLAMP = ROOT + "/Mech/CoverClamp"
NUT_J, THREAD_J = CAP_ART + "/NutTurn", ROOT + "/Mech/CapThread"
SLIDE_L, SLIDE_R, GROOVE_J = RING_ART + "/SlideL", RING_ART + "/SlideR", ROOT + "/Mech/RingGroove"
KEYSEAT_J, FIT_J = ROOT + "/Mech/KeySeat", ROOT + "/Mech/PressFit"
DECLARED_JOINTS = [ROOT + "/Mech/"]
HDRI = S.SKIES + "/Indoor/old_bus_depot_4k.hdr"
FAST_CONTACTS = True                          # gaskets in grooves give many shape pairs per step
FRICTION_ANCHORS = True                       # on_contact needs the friction impulses
IK_SMOOTH = True
PHYS_DT = 1.0 / 240.0

# ================================================================ the valve (all from valve-service-with-vent-plug)
COVER_R, COVER_T = 0.045, 0.008       # cover radius / thickness
RECESS_R, RECESS_D = 0.0453, 0.008    # spigot recess radius / depth (0.3 mm side play)
SCREW_R = 0.038                       # screw circle radius (body frame), screws at 90 / 270 deg
SLOT_HALF_DEG = 12.0                  # cover slot half-angle around each screw
HEAD_R, HEAD_H = 0.0050, 0.005        # slotted cheese-head screw head
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6   # screw link (head + shank) mass, diagonal inertia (kg m2)
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003   # screwdriver slot width / depth / mouth chamfer (slot along head local y)
G_RI, G_RO, G_T = 0.0243, 0.0277, 0.0025   # gasket inner / outer radius, thickness (collision band 24.3-27.55, 24 segments)
G_RO_COL = 0.02755
GR_RI, GR_RO = 0.0240, 0.0280         # groove inner / outer radius
NOTCH_R0, NOTCH_R1, NOTCH_HALF_DEG, NOTCH_EXTRA = 0.0255, 0.036, 5.0, 0.0032
CH = 0.0005                           # 45 deg chamfer on both groove edges
LABEL_SPOTS = {"centre": (0.0, 0.0), "east": (0.024, 0.0), "west": (-0.024, 0.0)}   # label centre in the cover frame
LABEL_SIZE = (0.014, 0.040)           # paper strip (x, y): crosses the rim of any Ø30 cup put over it, misses the other two spots
LOOSE_DEG, TIGHT_DEG = 720.0, 30.0
# ---- vent plug in a deep pocket (the recessed-hex-bolt geometry), on a boss cast onto the valve body at local +x
VMECH = ROOT + "/Mech/Vent"
VENT_LOCAL = (0.115, 0.0)             # boss / pocket axis in the valve frame
VENT_AF, VENT_HEAD_H, VENT_HEAD_GAP = 0.013, 0.0055, 0.0010   # hex across flats, head height, washer face under the hex corners
VENT_BOSS_R, VENT_POCKET_R = 0.026, 0.014
VENT_RIM_ABOVE_TOP = 0.030            # boss rim 30 mm above the valve top face
VENT_SLOT_LOCAL_DEG, VENT_SLOT_HALF_DEG = 50.0, 18.75   # inspection slot in the boss wall, toward the main camera
VENT_OPEN_DEG, VENT_TIGHT_DEG = 360.0, 30.0
VENT_DAMPING = 100.0

# ================================================================ the drive shaft (all from strip-the-pulley-shaft)
# ---- the stand and the shaft (heights above the seat = the socket's floor)
SEAT_Z = BENCH_Z + 0.030
BASE = (0.130, 0.130, 0.012)
POST = 0.028                                  # the stand's square post: half its side
SOCK_RI, SOCK_RO, SOCK_H = 0.0220, 0.0280, 0.007          # the wall round the socket
JOURNAL_R, STUD_R = 0.0100, 0.0040
POCKET = (0.0087, 0.0046, 0.0085)             # the key's pocket: radial, tangential, deep
POCKET_CH = 0.0010                            # its mouth's chamfer
KEY_R = 0.0165                                # the key's middle from the shaft's axis
KEY = (0.0080, 0.0040, 0.0130)                # the key: radial, tangential, tall
KEY_MASS = 0.030                              # (a real one: 3 g; heavier is steadier in the solver)
# ---- the pulley (its frame: z = 0 at the boss's underside, x towards its key slot)
PUL_R, BORE_R, BOSS_R = 0.0320, 0.0105, 0.0205
RIM_Z0, PUL_H = 0.017, 0.030
KEYSLOT_W, KEYSLOT_D = 0.0058, 0.0060
PUL_MASS = 0.42
MAX_CONTACT_N = 60.0                          # the most one contact point on a pulley carries (a solver bound)
HUB_R = 0.018                                 # a tool may press on the new pulley inside this radius only
FIT_LEN = 0.010                               # the press fit acts within this height of the seat
# ---- the circlip (circlip-off-the-shaft's)
RING_T = 0.0012
RING_RI, RING_RI_COL, RING_RO = 0.0100, 0.0108, 0.0126
BAND_A = 28.0
SHAFT_UP = 0.005                              # the journal's end above the ring's top
LUG_C, LUG_SZ, HOLE = (0.0130, 0.0030), (0.0050, 0.0050), 0.0020
TRAVEL, PRELOAD, FREE_AT = 0.0015, 0.0005, 0.0007
RING_MASS, LUG_MASS = 0.050, 0.020
LOOSE_BREAK_N = 0.3
JOURNAL_TOP = PUL_H + 0.00005 + RING_T + SHAFT_UP
# ---- the guard cap and its captive nut (heights above the cap's underside, which stands on the pulley's top face)
CAP_R, CAP_H = 0.0240, 0.047
CAV_R, CAV_H, WEB_T, WEB_HOLE = 0.0190, 0.008, 0.003, 0.0055
WELL_R = 0.0120
WASHER_T, NUT_AF, NUT_H, NUT_HOLE = 0.0016, 0.013, 0.0065, 0.0046
NUT_R = NUT_AF / math.sqrt(3.0)
NUT_Z = CAV_H + WEB_T + WASHER_T + 0.0002
CAP_MASS, NUT_MASS = 0.20, 0.010
NUT_LOOSE_DEG, LIMIT_DEG = 720.0, 1080.0
STUD_TOP = PUL_H + NUT_Z + NUT_H + 0.0015
# ---- beside the stand
TRAY_IN, TRAY_WALL, TRAY_H, TRAY_FLOOR = (0.120, 0.090), 0.004, 0.020, 0.003
MAT = (0.120, 0.250, 0.002)
RACK = (0.050, 0.040, 0.0105)
# ---- the common base plate: the plate under valve and stand, and its lug under the vent boss (x0, x1, y0, y1)
PLATE_T = 0.005
PLATE = ((0.410, 0.582, -0.375, 0.165), (0.578, 0.665, -0.065, 0.105))


# ----------------------------------------------------------------------------------------------- the scene of a seed
def make_spec(seed, variant=None):
    """The scene of a seed: the valve and the shaft side by side, each drawn from its own generators."""
    v, s = valve_spec(int(seed)), shaft_spec(int(seed))
    return {"task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
            "clear_top_z": max(v.pop("clear_top_z"), s.pop("clear_top_z")),
            "station": {"center_xy": [-0.02, -0.60], "top_z": BENCH_Z + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
            "hidden": v.pop("hidden") + s.pop("hidden"), **v, **s}


def valve_spec(seed):
    """The valve, its gasket tray and the scrap bin (rng 16000 + seed; the screw hands from rng 16900 + seed) and the vent
    plug (rng 26000 + seed). Hidden: the label spot, the groove depth, the torques, every thread hand."""
    rng = np.random.default_rng(16000 + seed)
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    vx, vy = 0.50 + j(0.012), 0.02 + j(0.012)
    yaw = j(10.0)
    z_top = BENCH_Z + 0.070
    gd = float(rng.uniform(0.0026, 0.0030))
    lab = ["centre", "east", "west"][int(rng.integers(0, 3))]
    spec = {
        "valve": {"center_xy": [vx, vy], "yaw_deg": yaw, "top_z": z_top, "seat_z": z_top - RECESS_D, "recess_r": RECESS_R,
                  "groove": {"r_in": GR_RI, "r_out": GR_RO, "depth": gd, "floor_z": z_top - RECESS_D - gd,
                             "notch": {"r0": NOTCH_R0, "r1": NOTCH_R1, "half_deg": NOTCH_HALF_DEG, "extra_depth": NOTCH_EXTRA, "angle_deg": 0.0}}},
        "screws": {"r": SCREW_R, "angles_deg": [90.0, 270.0], "head_r": HEAD_R, "head_h": HEAD_H, "slot_width": SLOT_W, "slot_depth": SLOT_D,
                   "slot_yaw_deg": [j(90.0), j(90.0)], "friction_torque_Nm": float(rng.uniform(0.35, 0.60)), "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "cover": {"r": COVER_R, "t": COVER_T, "slot_half_deg": SLOT_HALF_DEG, "mass": 0.40, "mu": 0.35,
                  "label": {"spot": lab, "xy_local": list(LABEL_SPOTS[lab]), "size": list(LABEL_SIZE)}},
        "gasket": {"r_in": G_RI, "r_out": G_RO, "t": G_T, "mass": 0.006, "mu": 0.9},
        "gasket_tray": {"center_xy": [0.31 + j(0.01), -0.22 + j(0.01)], "top_z": BENCH_Z + 0.012, "pin_h": 0.008, "pin_r": 0.0015, "pin_angles_deg": [90.0, 210.0, 330.0],
                        "gasket_yaw_deg": j(30.0)},
        "bin": {"center_xy": [0.34 + j(0.01), 0.26 + j(0.01)], "inner": [0.12, 0.09], "wall_h": 0.045, "floor_z": BENCH_Z + 0.004},
    }
    hr = np.random.default_rng(16900 + seed)
    spec["screws"]["thread_hand"] = ["left" if hr.random() < 0.5 else "right" for _ in range(2)]
    vr = np.random.default_rng(26000 + seed)
    rim = z_top + VENT_RIM_ABOVE_TOP
    head_top = rim - float(vr.uniform(0.055, 0.065)); washer_t = 0.0016
    spec["vent"] = {"axis_xy": body_to_world(spec, VENT_LOCAL), "boss_r": VENT_BOSS_R, "pocket_r": VENT_POCKET_R, "rim_z": rim, "pocket_depth_m": rim - head_top,
                    "slot_local_deg": VENT_SLOT_LOCAL_DEG, "slot_half_deg": VENT_SLOT_HALF_DEG,
                    "af_m": VENT_AF, "head_h_m": VENT_HEAD_H, "head_top_z": head_top, "hex_yaw_deg": float(vr.uniform(0, 60)),
                    "washer_d_m": 1.7 * VENT_AF, "washer_t_m": washer_t,
                    "pocket_floor_z": head_top - VENT_HEAD_H - VENT_HEAD_GAP - washer_t, "mass_kg": 0.05, "mu": 0.4,
                    "thread_friction_torque_Nm": float(vr.uniform(1.6, 3.0)),
                    "thread_hand": "left" if vr.random() < 0.5 else "right",
                    "open_deg": VENT_OPEN_DEG, "tight_deg": VENT_TIGHT_DEG}
    spec["clear_top_z"] = max(z_top + 0.05, rim + 0.005)
    spec["hidden"] = ["cover.label.spot", "valve.groove.depth", "screws.friction_torque_Nm", "screws.thread_hand", "vent.thread_hand", "vent.thread_friction_torque_Nm"]
    return spec


def shaft_spec(seed):
    """The shaft and what lies beside it: every value from np.random.default_rng(93000 + seed), drawn in this order."""
    rng = np.random.default_rng(93000 + seed)
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    sx, sy = 0.50 + j(0.015), -0.28 + j(0.020)
    key_deg = float(rng.uniform(-90.0, 90.0))                          # where the key stands round the shaft
    lug_dir = float(rng.uniform(-90.0, 90.0))
    nut_rest = float(rng.uniform(0.0, 60.0))
    nx, ny, nyaw = 0.555 + j(0.015), -0.455 + j(0.020), float(rng.uniform(-90.0, 90.0))
    kx, ky, kyaw = 0.29 + j(0.012), -0.365 + j(0.015), j(30.0)
    tx, ty = 0.42 + j(0.012), -0.445 + j(0.012)
    mx, my = 0.655 + j(0.010), -0.265 + j(0.010)
    sign = 1 if rng.random() < 0.5 else -1                             # hidden from here on
    torque = float(rng.uniform(0.15, 0.35))
    spread_n = float(rng.uniform(18.0, 30.0))
    pull_off, press_on = float(rng.uniform(50.0, 75.0)), float(rng.uniform(50.0, 80.0))
    key_n = float(rng.uniform(2.0, 4.0))
    dx, dy = _turned(key_deg, KEY_R, 0.0)
    return {
        "clear_top_z": round(SEAT_Z + PUL_H + CAP_H + 0.04, 5),
        "shaft": {"center_xy": r5([sx, sy]), "seat_z": SEAT_Z, "journal_r": JOURNAL_R, "journal_top_z": round(SEAT_Z + JOURNAL_TOP, 5),
                  "stud_r": STUD_R, "stud_top_z": round(SEAT_Z + STUD_TOP, 5), "key_deg": round(key_deg, 3)},
        "pocket": {"center_xy": r5([sx + dx, sy + dy]), "yaw_deg": round(key_deg, 3), "size": list(POCKET), "floor_z": round(SEAT_Z - POCKET[2], 5)},
        "cap": {"r": CAP_R, "h": CAP_H, "mass": CAP_MASS, "bottom_z": round(SEAT_Z + PUL_H + 0.0001, 5), "well_r": WELL_R},
        "nut": {"af": NUT_AF, "h": NUT_H, "rest_deg": round(nut_rest, 3), "loosen_sign": sign, "friction_torque_Nm": round(torque, 4)},
        "ring": {"center_xy": r5([sx, sy]), "bottom_z": round(SEAT_Z + PUL_H + 0.00005, 6), "lug_dir_deg": round(lug_dir, 3),
                 "spread_N": round(spread_n, 3), "stiffness_N_per_m": round(spread_n / (FREE_AT + PRELOAD), 1)},
        "pulley": {"r": PUL_R, "h": PUL_H, "rim_z0": RIM_Z0, "bore_r": BORE_R, "mass": PUL_MASS, "hub_r": HUB_R,
                   "pull_off_N": round(pull_off, 3), "press_on_N": round(press_on, 3)},
        "new_pulley": {"center_xy": r5([nx, ny]), "yaw_deg": round(nyaw, 3)},
        "key": {"size": list(KEY), "mass": KEY_MASS, "seat_N": round(key_n, 3)},
        "rack": {"center_xy": r5([kx, ky]), "yaw_deg": round(kyaw, 3), "floor_z": round(BENCH_Z + RACK[2] - POCKET[2], 5), "top_z": round(BENCH_Z + RACK[2], 5)},
        "parts_tray": {"center_xy": r5([tx, ty]), "inner": list(TRAY_IN), "floor_z": round(BENCH_Z + TRAY_FLOOR, 5), "rim_z": round(BENCH_Z + TRAY_H, 5)},
        "mat": {"center_xy": r5([mx, my]), "size": list(MAT), "top_z": round(BENCH_Z + MAT[2], 5)},
        "hidden": ["nut.loosen_sign", "nut.friction_torque_Nm", "ring.spread_N / ring.stiffness_N_per_m", "pulley.pull_off_N",
                   "pulley.press_on_N", "key.seat_N"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z - 0.005, BENCH_Z + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopConcrete", (.46, .45, .43), .8), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_bench(A)
    info["station"] = S.add_station(A, spec, stripe=(.10, .55, .25))
    UsdGeom.Scope.Define(A.stage, ROOT + "/Mech")
    add_base_plate(A, spec)
    # ---- the valve
    info["valve"] = add_valve(A, spec)
    info["screws"] = add_screws(A, spec)
    info["cover"] = add_cover(A, spec)
    info["gaskets"] = add_gaskets(A, spec)
    info["bin"] = add_bin(A, spec)
    info["vent"] = add_vent(A, spec)
    # ---- the drive shaft
    add_stand(A, spec)
    add_beside(A, spec)
    add_cap(A, spec)
    add_circlip(A, spec)
    sx, sy = spec["shaft"]["center_xy"]; kd = spec["shaft"]["key_deg"]; px, py = spec["pocket"]["center_xy"]; n = spec["new_pulley"]; r = spec["rack"]
    add_pulley(A, "old_pulley", (sx, sy, SEAT_Z + 0.0001), kd, worn=True)
    add_pulley(A, "new_pulley", (n["center_xy"][0], n["center_xy"][1], BENCH_Z + 0.0002), n["yaw_deg"], worn=False)
    add_key(A, "old_key", (px, py, spec["pocket"]["floor_z"] + 0.0001), kd, worn=True)
    add_key(A, "new_key", (r["center_xy"][0], r["center_xy"][1], r["floor_z"] + 0.0001), r["yaw_deg"], worn=False)
    return info



# --------------------------------------------------------------------------------------------------------- small helpers
def vent_sign(spec):
    """+1: right-hand vent plug (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["vent"]["thread_hand"] == "left" else 1.0


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _rotm(yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s], [s, c]])


def body_to_world(spec, xy):
    v = spec["valve"]; return (np.array(v["center_xy"]) + _rotm(v["yaw_deg"]) @ np.asarray(xy, float)).tolist()


def screw_xy(spec, k):
    a = math.radians(spec["screws"]["angles_deg"][k]); r = spec["screws"]["r"]
    return body_to_world(spec, [r * math.cos(a), r * math.sin(a)])


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _sector(cx, cy, yaw, r0, r1, a0, a1, n=2):
    """Annulus sector polygon (world xy) between radii r0..r1 and body-frame angles a0..a1 (deg)."""
    R = _rotm(yaw); out = []
    for k in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * k / n); out.append([r1 * math.cos(a) / math.cos(math.radians((a1 - a0) / (2 * n))), r1 * math.sin(a) / math.cos(math.radians((a1 - a0) / (2 * n)))])
    for k in range(n, -1, -1):
        a = math.radians(a0 + (a1 - a0) * k / n); out.append([r0 * math.cos(a), r0 * math.sin(a)])
    return [(np.array([cx, cy]) + R @ np.array(p)).tolist() for p in out]


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def _ring_visual(A, path, cx, cy, r0, r1, z, mat, n=72, yaw=0.0, ks=None):
    pts, faces = [], []; y0 = math.radians(yaw)
    for k in range(n) if ks is None else ks:
        a0, a1 = y0 + 2 * math.pi * k / n, y0 + 2 * math.pi * (k + 1) / n
        q = [[cx + r0 * math.cos(a0), cy + r0 * math.sin(a0)], [cx + r1 * math.cos(a0), cy + r1 * math.sin(a0)],
             [cx + r1 * math.cos(a1), cy + r1 * math.sin(a1)], [cx + r0 * math.cos(a1), cy + r0 * math.sin(a1)]]
        i0 = len(pts); pts += [[x, y, z] for x, y in q]; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    return A.mesh(path, pts, faces, mat, 0.05)


def _hex12(af, e_ratio=0.99):
    """Hex outline with slightly truncated corners: 12 points CCW; flats perpendicular to local x."""
    Rr = af / math.sqrt(3); rho = Rr * e_ratio
    t = math.sqrt(max(rho ** 2 - (af / 2) ** 2, 0.0))
    pts = []
    for k in range(6):
        ph = math.radians(60 * k); n = np.array([math.cos(ph), math.sin(ph)]); tp = np.array([-n[1], n[0]])
        pts.append(af / 2 * n - t * tp); pts.append(af / 2 * n + t * tp)
    return pts


def _polyprism(A, path, poly, z0, z1, mat, collider_pm=None):
    pts = [[pp[0], pp[1], z] for z in (z0, z1) for pp in poly]
    h = A.hull(path, pts, mat)
    if collider_pm is not None:
        A.make_collider(h, collider_pm, .0004)
    return h


def _turned(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _arc(A, path, ri, ro, z0, z1, a0, a1, mat, n=48):
    """Visual C-shaped band: the annulus ri..ro, z0..z1 from angle a0 to a1 (degrees), with its two end faces."""
    pts, faces = [], []
    m = n + 1
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(m):
                a = math.radians(a0 + (a1 - a0) * k / n)
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, m, 2 * m, 3 * m
    for k in range(n):
        q = k + 1
        faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
        faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    faces.append([o0, o1, i1, i0])
    faces.append([o0 + n, i0 + n, i1 + n, o1 + n])
    return A.mesh(path, pts, faces, mat)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _sectors(A, path, r_in, r_out, z0, z1, a0, a1, n, pm, offset=0.0003):
    """Collider sectors of the annulus r_in..r_out from angle a0 to a1 (degrees); the inner chords clear r_in."""
    da = (a1 - a0) / n
    ri = r_in / math.cos(math.radians(da) / 2)
    for k in range(n):
        b0, b1 = math.radians(a0 + da * k), math.radians(a0 + da * (k + 1))
        pts = [[r * math.cos(a), r * math.sin(a), z] for a in (b0, b1) for r in (ri, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, pm=pm, offset=offset)


def _wide_sectors(A, path, r_in, r_out, z0, z1, a0, a1, n, pm):
    """Collider sectors as _sectors makes them, but wide, each with a round outside: few seams for a tool to catch on."""
    da = math.radians((a1 - a0) / n); ri = r_in / math.cos(da / 2)
    for k in range(n):
        b = math.radians(a0) + da * k
        poly = [(ri * math.cos(t), ri * math.sin(t)) for t in (b, b + da)] + [(r_out * math.cos(b + da * i / 6), r_out * math.sin(b + da * i / 6)) for i in range(7)]
        _hull(A, path + f"{k:02d}", [[x, y, z] for x, y in poly for z in (z0, z1)], pm=pm)


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _lug_boxes(side):
    """A lug's four walls round its square hole, in the lug's frame (its centre, the ring's bottom plane): (name, lo, hi)."""
    rx, ty = LUG_SZ[0] / 2, LUG_SZ[1] / 2; h = HOLE / 2
    return [("In", (-rx, -ty, 0.0), (-h, ty, RING_T)), ("Out", (h, -ty, 0.0), (rx, ty, RING_T)),
            ("Near", (-h, -ty, 0.0), (h, -h, RING_T)), ("Far", (-h, h, 0.0), (h, ty, RING_T))]


def _cyl(r, z0, z1, n=32, ch=0.0):
    """Points of an n-gon cylinder, its top edge chamfered by ch."""
    ring = lambda rr, z: [[rr * math.cos(2 * math.pi * k / n), rr * math.sin(2 * math.pi * k / n), z] for k in range(n)]   # noqa: E731
    return ring(r, z0) + ring(r, z1) if not ch else ring(r, z0) + ring(r, z1 - ch) + ring(r - ch, z1)


def _pocket_block(A, P, half_x, half_y, cx, z0, z1, mat, pm):
    """The top layer z0..z1 of a block |x| <= half_x, |y| <= half_y with the key's pocket at (cx, 0) through it: four bars
    round it, the long edges of the pocket's mouth chamfered."""
    a, b = cx - POCKET[0] / 2, cx + POCKET[0] / 2; w = POCKET[1] / 2
    for nm_, lo, hi in (("In", (-half_x, -half_y, z0), (a, half_y, z1)), ("Out", (b, -half_y, z0), (half_x, half_y, z1))):
        A.make_collider(A.hull(P + "/" + nm_, box_pts(lo, hi), mat), pm, .0003)
    for nm_, lo, hi, sign in (("Yp", (a, w, z0), (b, half_y, z1), -1), ("Ym", (a, -half_y, z0), (b, -w, z1), 1)):
        A.make_collider(A.chamfered_bar(P + "/" + nm_, lo, hi, 1, sign, POCKET_CH, mat=mat), pm, .0003)


def _art_root(A, path, iters=32):
    art = UsdGeom.Xform.Define(A.stage, path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(iters); pa.CreateSolverVelocityIterationCountAttr(4)


def _world_joint(stage, kind, path, part, pos, quat, brk=None, brk_t=None, in_art=False):
    """A joint world -> part at the part's pose pos, quat (Gf.Quatf)."""
    k = kind.Define(stage, path)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); k.CreateLocalRot0Attr(quat)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    if brk is not None:
        k.CreateBreakForceAttr(float(brk)); k.CreateBreakTorqueAttr(float(brk_t))
    k.CreateExcludeFromArticulationAttr(bool(in_art)); k.CreateJointEnabledAttr(True)
    return k


def _press_fit(stage, path, part, pos, quat, force_N):
    """The press fit as Coulomb friction: a D6 joint, every axis free, with saturated velocity-0 drives along the shaft
    (the hidden force) and about it and across it (it turns and rocks stiffly)."""
    k = _world_joint(stage, UsdPhysics.Joint, path, part, pos, quat); k.CreateCollisionEnabledAttr(True)
    for axis, damp, cap in (("transZ", 1.0e5, force_N), ("rotZ", 1.0e2, 1.5), ("rotX", 1.0e2, 0.3), ("rotY", 1.0e2, 0.3)):
        d = UsdPhysics.DriveAPI.Apply(k.GetPrim(), axis)
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(damp); d.CreateTargetVelocityAttr(0.0)
        d.CreateMaxForceAttr(float(cap))

# --------------------------------------------------------------------------------------------- the room and the bench
def add_backdrop(A, spec):
    """Visual-only pump room: concrete floor, block wall with a pipe rack (pipes, flanges, red handwheels),
    a maintenance cart and SimReady shelving/drums. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("ShopConcrete", (.46, .45, .43), .8), .001, 2.0)
    wall = A.mat("BlockWall", (.66, .68, .64), .85)
    X0 = -1.15
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.55, 1.6), (6.0, 0.12, 3.2), A.mat("WallCream", (.80, .77, .68), .8), .002, 3.0)
    A.box(P + "/WainscotStripe", (X0 + 0.002, 0.0, 1.0), (0.004, 6.0, 0.08), A.mat("SafetyGreen", (.10, .42, .22), .5), .001)
    pipe = A.mat("PipeGrey", (.42, .45, .48), .4, .6); red = A.mat("HandwheelRed", (.70, .07, .05), .45, .2); fl = A.mat("FlangeDark", (.20, .21, .22), .4, .7)
    for i, (z, r) in enumerate(((1.25, 0.045), (1.55, 0.035), (1.85, 0.06))):
        A.prism(P + f"/Pipe{i}", (X0 + 0.12 + 0.1 * i, 0.0, z), r, 4.5, pipe, 28, axis="Y")
        for yy in (-1.2, 0.2, 1.4):
            A.prism(P + f"/Pipe{i}/Flange{yy:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (X0 + 0.12 + 0.1 * i, yy, z), r + 0.025, 0.03, fl, 28, axis="Y")
    for i, (yy, z) in enumerate(((-0.6, 1.25), (0.9, 1.55))):
        A.prism(P + f"/Valve{i}/Body", (X0 + 0.12 + 0.1 * i, yy, z), 0.07, 0.16, fl, 24, axis="Y")
        A.prism(P + f"/Valve{i}/Stem", (X0 + 0.12 + 0.1 * i, yy, z + 0.16), 0.012, 0.18, pipe, 16)
        A.prism(P + f"/Valve{i}/Wheel", (X0 + 0.12 + 0.1 * i, yy, z + 0.26), 0.10, 0.02, red, 32)
    cart = A.mat("CartBlue", (.10, .25, .55), .45, .2)
    A.box(P + "/Cart/Top", (1.05, -0.95, 0.85), (0.6, 0.45, 0.03), cart, .005)
    A.box(P + "/Cart/Shelf", (1.05, -0.95, 0.30), (0.6, 0.45, 0.03), cart, .005)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.box(P + f"/Cart/Leg_{sx}_{sy}".replace("-", "m"), (1.05 + sx * 0.28, -0.95 + sy * 0.20, 0.43), (0.025, 0.025, 0.85), pipe, .003)
    for name, asset, xy, yaw in [("Shelf", "industrialsteelshelving_a08", (X0 + 0.35, 1.25), 90.0), ("DrumA", "steeldrum_a03", (1.45, 1.05), 0.0),
                                 ("DrumB", "steeldrum_a03", (1.75, 0.95), 0.0), ("Tote", "tote_b02", (1.20, 1.15), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("ShopLamp", (.95, .95, .95), .3, 0, emissive=(8.0, 8.4, 8.8))
    for x in (-0.1, 1.1):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.18, 0.04), lamp, .002)
    return info


def add_bench(A):
    """Steel maintenance bench (x -0.34..0.85, y -0.53..0.48; the tool station stands beyond its -y end), the robot on a
    riser plate."""
    top = A.mat("BenchSteelTop", (.36, .38, .40), .45, .6)
    frame = A.mat("BenchGreen", (.12, .30, .18), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.85, -0.53, 0.48; c, sz = ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04)
    A.box(ROOT + "/Bench/Top", c, sz, top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", c, sz, A.pmat("bench", .5, .45))
    for i, x in enumerate((x0 + 0.04, x1 - 0.04)):
        for k, y in enumerate((y0 + 0.04, y1 - 0.04)):
            A.box(ROOT + f"/Bench/Leg{i}{k}", (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)


def add_base_plate(A, spec):
    """What makes the two halves one machine: the common steel base plate (real colliders; valve body and stand stand
    through it on the bench), an oil drip tray between them, and, visual only, a hose, the motor cable and a name plate."""
    P = ROOT + "/BasePlate"; grey = A.mat("PlateGrey", (.23, .25, .27), .5, .6); dark = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    pm = A.pmat("base_plate", .5, .45); z1 = BENCH_Z + PLATE_T
    for k, (x0, x1, y0, y1) in enumerate(PLATE):
        c, sz = ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z + PLATE_T / 2), (x1 - x0, y1 - y0, PLATE_T)
        A.box(P + f"/Plate{k}", c, sz, grey, .001); A.collider_box(P + f"/PlateCol{k}", c, sz, pm, .0005)
    x0, x1, y0, y1 = PLATE[0]
    for k, (x, y) in enumerate(((x0 + 0.012, y0 + 0.012), (x1 - 0.012, y0 + 0.012), (x0 + 0.012, y1 - 0.012), (x1 - 0.012, y1 - 0.012))):
        A.prism(P + f"/Bolt{k}", (x, y, z1 + 0.002), 0.006, 0.004, dark, 6)
    # the drip tray, where the hose joins the two
    cx, cy = 0.49, -0.155; W, D, w, h = 0.130, 0.055, 0.003, 0.010; drip = A.mat("DripTrayYellow", (.72, .55, .10), .5, .2)
    for nm, c, sz in (("Floor", (cx, cy, z1 + 0.001), (W, D, 0.002)), ("Xm", (cx - W / 2, cy, z1 + h / 2), (w, D, h)), ("Xp", (cx + W / 2, cy, z1 + h / 2), (w, D, h)),
                      ("Ym", (cx, cy - D / 2, z1 + h / 2), (W, w, h)), ("Yp", (cx, cy + D / 2, z1 + h / 2), (W, w, h))):
        A.box(P + "/Drip" + nm, c, sz, drip, .0005); A.collider_box(P + "/DripCol" + nm, c, sz, pm, .0005)
    A.box(P + "/DripOil", (cx, cy, z1 + 0.0022), (W - w, D - w, 0.0005), A.mat("OilBrown", (.09, .05, .02), .12), .0001)
    vx, vy = body_to_world(spec, (0.0, -0.116)); sx, sy = spec["shaft"]["center_xy"]; rubber = A.mat("HoseBlack", (.04, .04, .045), .6)
    b = [(vx, vy, BENCH_Z + 0.035), (vx, vy - 0.02, BENCH_Z + 0.030), (sx, sy + 0.075, z1 + 0.014), (sx, sy + 0.050, z1 + 0.012)]      # a cubic from flange to stand
    A.curve(P + "/Hose", [[sum(w_ * q[i] for w_, q in zip(((1 - t) ** 3, 3 * t * (1 - t) ** 2, 3 * t * t * (1 - t), t ** 3), b)) for i in range(3)]
                          for t in np.linspace(0, 1, 16)], 0.012, rubber)
    A.curve(P + "/Cable", [[x1 - 0.01, -0.115, z1 + 0.004], [0.66, -0.105, BENCH_Z + 0.004], [0.76, -0.09, BENCH_Z + 0.004], [0.853, -0.09, BENCH_Z + 0.004],
                           [0.858, -0.09, BENCH_Z - 0.06], [0.858, -0.09, 0.02]], 0.007, rubber)
    A.box(P + "/NamePlate", (0.545, 0.150, z1 + 0.0004), (0.050, 0.018, 0.0008), A.mat("PlateBrass", (.75, .62, .30), .35, .8), .0002)


def add_lights(A, spec):
    rects = [("ShopA", (-0.1, 0.0, 2.9), (1.2, 0.3), 2100., 5600.), ("ShopB", (1.1, 0.0, 2.9), (1.2, 0.3), 1900., 5600.),
             ("KeyFront", (1.7, 1.3, 2.0), (1.0, 0.8), 900., 4600.), ("FillLeft", (0.6, -1.4, 1.6), (0.8, 0.6), 450., 6000.),
             ("TaskLamp", (0.75, -0.10, 1.95), (0.40, 0.25), 420., 5000.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 450., 140.0))


# --------------------------------------------------------- the valve: body, screws, cover, gaskets, scrap bin, vent plug
def add_valve(A, spec):
    v = spec["valve"]; g = v["groove"]; cx, cy = v["center_xy"]; yaw = v["yaw_deg"]; R = _rotm(yaw)
    zt, zs, zf = v["top_z"], v["seat_z"], g["floor_z"]
    body = A.mat("ValveBodyBlue", (.10, .22, .48), .45, .3); mach = A.mat("ValveMachined", (.68, .70, .72), .2, 1.)
    pm = A.pmat("valve_steel", .35, .30)
    P = ROOT + "/Valve"; A.xform(P)
    def W(lx, ly):
        return (np.array([cx, cy]) + R @ np.array([lx, ly])).tolist()
    # main block below the seat (visual + collider), pipe stubs and flanges (visual)
    bz0 = BENCH_Z
    # visual block: solid below the deepest groove/notch, then 36 wall sectors from the recess circle out to the square
    # outline up to the top face (a solid block up to the top hid the screw heads, the seat, the groove and the gaskets)
    zb_vis = zf - NOTCH_EXTRA - 0.004
    _prism_hull(A, P + "/Block", [W(-0.07, -0.06), W(0.07, -0.06), W(0.07, 0.06), W(-0.07, 0.06)], bz0, zb_vis, body)
    def _sq(a):                                           # ray from the valve centre at body angle a -> square outline point
        c, s_ = math.cos(a), math.sin(a); t = min(0.07 / abs(c) if abs(c) > 1e-9 else 1e9, 0.06 / abs(s_) if abs(s_) > 1e-9 else 1e9)
        return (t * c, t * s_)
    corners = [math.atan2(sy, sx) for sx, sy in ((0.07, 0.06), (-0.07, 0.06), (-0.07, -0.06), (0.07, -0.06))]
    for k in range(36):
        a0, a1 = 2 * math.pi * k / 36, 2 * math.pi * (k + 1) / 36
        loc = [(RECESS_R * math.cos(a0), RECESS_R * math.sin(a0)), (RECESS_R * math.cos(a1), RECESS_R * math.sin(a1)), _sq(a1), _sq(a0)]
        loc += [(0.07 * math.copysign(1, math.cos(cr)), 0.06 * math.copysign(1, math.sin(cr))) for cr in corners if a0 < (cr % (2 * math.pi)) < a1]
        _prism_hull(A, P + f"/WallVis/W{k:02d}", [W(*xy) for xy in loc], zb_vis, zt - 0.0002, body)
    for sx in (-1, 1):
        A.prism(P + f"/Stub{'P' if sx > 0 else 'M'}", (*W(0.0, sx * 0.085), BENCH_Z + 0.035), 0.022, 0.05, body, 24, axis="Y")
        A.prism(P + f"/Flange{'P' if sx > 0 else 'M'}", (*W(0.0, sx * 0.11), BENCH_Z + 0.035), 0.034, 0.012, mach, 24, axis="Y")
    # colliders: the block below the deepest groove/notch, the rim around the recess, the recess wall, the seat face
    zb_core = zf - NOTCH_EXTRA - 0.004
    _prism_hull(A, P + "/CoreCol", [W(-0.07, -0.06), W(0.07, -0.06), W(0.07, 0.06), W(-0.07, 0.06)], bz0, zb_core, None, pm, invisible=True)
    # rim outside the recess: square block top minus the circular recess
    for h_ in S.ring_colliders(A, P + "/RecessWall", (cx, cy), RECESS_R, 0.075, zs, zt - 0.0008, pm, n=36) + \
              S.cone_ring_colliders(A, P + "/RecessMouth", (cx, cy), RECESS_R, RECESS_R + 0.0008, 0.075, zt - 0.0008, zt, pm, n=36):
        PhysxSchema.PhysxCollisionAPI(h_ if isinstance(h_, Usd.Prim) else h_.GetPrim()).CreateContactOffsetAttr(0.00015)
    # seat face (z_seat) from the groove outer radius to the recess wall, with the notch cut out (body angle 0)
    nh = g["notch"]["half_deg"]; n = 36; step = 360.0 / n
    for k in range(n):
        a0, a1 = -180.0 + k * step, -180.0 + (k + 1) * step
        in_notch = (a1 > -nh - 1e-6 and a0 < nh + 1e-6)
        r0 = NOTCH_R1 if in_notch else GR_RO
        lo = _sector(cx, cy, yaw, r0, RECESS_R + 0.002, a0, a1); hi = _sector(cx, cy, yaw, r0 + (0.0 if in_notch else CH), RECESS_R + 0.002, a0, a1)
        h = A.hull(P + f"/Seat/S{k:02d}", [[x, y, z] for x, y in lo for z in (zb_core, zs - CH)] + [[x, y, zs] for x, y in hi], None)
        A.make_collider(h, pm, .0002); UsdGeom.Imageable(h).MakeInvisible()
    # groove floor: one disc (r <= NOTCH_R0) at zf + 18 sectors NOTCH_R0..GR_RO+1 mm (the notch sector is NOTCH_EXTRA lower
    # and reaches NOTCH_R1)
    h = A.hull(P + "/GrooveFloor/Disc", [[cx + x, cy + y, z] for x, y in _poly(NOTCH_R0, 32) for z in (zb_core, zf)], None)
    A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
    for k in range(18):
        a0, a1 = -180.0 + 20.0 * k, -180.0 + 20.0 * (k + 1)
        if a1 > -nh - 1e-6 and a0 < nh + 1e-6:
            continue
        _prism_hull(A, P + f"/GrooveFloor/F{k:02d}", _sector(cx, cy, yaw, NOTCH_R0 - 0.0005, GR_RO + 0.001, a0, a1), zb_core, zf, None, pm, offset=.0003, invisible=True)
    for k, (a0, a1) in enumerate(((-10.0, -nh), (-nh, nh), (nh, 10.0))):
        notch = (a0, a1) == (-nh, nh)
        _prism_hull(A, P + f"/NotchFloor/F{k}", _sector(cx, cy, yaw, NOTCH_R0 - 0.0005, (NOTCH_R1 if notch else GR_RO + 0.001), a0, a1),
                    zb_core, zf - (NOTCH_EXTRA if notch else 0.0), None, pm, offset=.0003, invisible=True)
    # island inside the groove: a plain core up to the seat face and a chamfered rim of 48 small sectors. (One fine hull with
    # the 0.5 mm chamfer was cooked up to 0.6 mm wrong at its top, by the seed: the cover then stood proud of its seat.)
    h = A.hull(P + "/Island/Core", [[cx + x, cy + y, z] for x, y in _poly(GR_RI - CH, 32) for z in (zb_core, zs)], None)
    A.make_collider(h, pm, .0002); UsdGeom.Imageable(h).MakeInvisible()
    for k in range(48):
        a = [2 * math.pi * (k + i) / 48 for i in (0, 1)]; at = lambda r, z: [[cx + r * math.cos(t), cy + r * math.sin(t), z] for t in a]   # noqa: E731
        h = A.hull(P + f"/Island/Rim{k:02d}", at(0.019, zb_core) + at(0.019, zs - 0.0001) + at(GR_RI, zb_core) + at(GR_RI, zs - CH) + at(GR_RI - CH + 0.0001, zs - 0.0001), None)
        A.make_collider(h, pm, .0002); UsdGeom.Imageable(h).MakeInvisible()
    # visuals of the machined seat: seat face ring, groove (dark), notch (dark), island face
    dark = A.mat("GrooveDark", (.08, .08, .09), .6, .3)
    cut, at = range(1, 71), (0, 71)                       # the notch, 5 deg to each side of the valve's +x, stays open
    _ring_visual(A, P + "/SeatFaceVis", cx, cy, GR_RO, RECESS_R, zs + 0.0001, mach, yaw=yaw, ks=cut)
    _ring_visual(A, P + "/SeatFaceNotchVis", cx, cy, NOTCH_R1, RECESS_R, zs + 0.0001, mach, yaw=yaw, ks=at)
    _ring_visual(A, P + "/GrooveVis", cx, cy, GR_RI, GR_RO, zf + 0.0001, dark, yaw=yaw, ks=cut)
    _ring_visual(A, P + "/GrooveNotchVis", cx, cy, GR_RI, NOTCH_R0, zf + 0.0001, dark, yaw=yaw, ks=at)
    _ring_visual(A, P + "/IslandVis", cx, cy, 0.0, GR_RI, zs + 0.0001, mach)
    _prism_hull(A, P + "/NotchVis", _sector(cx, cy, yaw, NOTCH_R0, NOTCH_R1, -nh, nh), zf - NOTCH_EXTRA, zf - NOTCH_EXTRA + 0.0002, dark)
    # the block's top face around the recess (visual)
    _ring_visual(A, P + "/TopFaceVis", cx, cy, RECESS_R + 0.0008, 0.0595, zt + 0.0001, body)
    return {"valve": P}


def add_screws(A, spec):
    """Two socket-head screws, each the link of a fixed-base articulation: revolute joint (z), angular drive with
    stiffness 0, damping, max torque = friction torque (Coulomb friction), one-sided stop at the seat (tightening)."""
    st = A.stage; sc = spec["screws"]; v = spec["valve"]; zt = v["top_z"]
    steel = A.mat("ScrewBlack", (.06, .06, .07), .35, .8)
    pm = A.pmat("screw_steel", .35, .30)
    out = []
    for k in range(2):
        sx, sy = screw_xy(spec, k)
        PM = ROOT + f"/Mech/Screw{k}"
        z_top = zt - 0.0005; z_bot = z_top - HEAD_H
        base = _fixed_base_articulation(A, PM, (sx, sy, z_bot - 0.004))
        PL = PM + "/Head"
        hy = sc["slot_yaw_deg"][k]
        hp = S._rigid(A, PL, (sx, sy, z_top), hy, SCREW_MASS)               # head frame yaw = slot yaw (slot along local y)
        # screw link = head + shank; explicit inertia: with the 4 g / 5e-8 kg m2 of the bare head, blade contacts on the
        # slot walls saturated at ~13 N (0.05 N m) against the heavy hand and the blade sank through the wall
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        # head collider (head frame): two half-cheese pieces either side of the slot (0.3 mm chamfer at the slot mouth)
        # + the floor under the slot
        w2 = SLOT_W / 2
        for side in (-1, 1):
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            arc = [[x, y] for x, y in arc if abs(x) >= w2]
            lo = [[side * w2, -math.sqrt(HEAD_R ** 2 - w2 ** 2)], [side * w2, math.sqrt(HEAD_R ** 2 - w2 ** 2)]] + arc
            hi = [[side * (w2 + SLOT_CH), -math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)], [side * (w2 + SLOT_CH), math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)]] + [[x, y] for x, y in arc if abs(x) >= w2 + SLOT_CH]
            pts = [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi]
            h = A.hull(PL + f"/Col/Half{'P' if side > 0 else 'M'}", pts, None); A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
        fl = A.hull(PL + "/Col/Floor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], None)
        A.make_collider(fl, pm, .0003); UsdGeom.Imageable(fl).MakeInvisible()
        # visual: cheese head with a dark slot
        A.prism(PL + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
        A.box(PL + "/VisSlot", (0, 0, -SLOT_D / 2 + 0.0001), (SLOT_W, 2 * HEAD_R - 0.0002, SLOT_D), A.mat("SlotDark", (.02, .02, .02), .7), .00005)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
        jt.CreateBody0Rel().SetTargets([base]); jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Z")
        qh = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(hy)).GetQuat()
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(HEAD_H + 0.004))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(qh.GetReal()), *map(float, qh.GetImaginary())))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateCollisionEnabledAttr(False)
        lo, hi = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(float(lo)); jt.CreateUpperLimitAttr(float(hi))   # seated: no turning in the tightening direction
        drv = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(20.0)
        drv.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
        # visual shank stub below the cover slot
        A.prism(PM + "/ShankVis", (sx, sy, z_bot - 0.004), 0.0025, 0.008, steel, 16)
        out.append(PL)
    return out


def add_cover(A, spec):
    """Bonnet cover: dynamic disc Ø90 x 8 with two open slots for the screw heads; collider = inner 64-gon disc +
    outer annulus sectors (slots left open). Paper label (collider named Label) at a hidden spot. Clamped at start."""
    st = A.stage; v = spec["valve"]; cv = spec["cover"]; cx, cy = v["center_xy"]; yaw = v["yaw_deg"]
    zs = v["seat_z"]; zc = zs + COVER_T / 2 + 0.0001
    PC = PARTS["cover"]
    S._rigid(A, PC, (cx, cy, zc), yaw, cv["mass"])
    PhysxSchema.PhysxRigidBodyAPI(st.GetPrimAtPath(PC)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_steel", cv["mu"], cv["mu"] - .05)
    steel = A.mat("CoverSteel", (.62, .64, .66), .28, 1.)
    h2 = COVER_T / 2; r_in = SCREW_R - HEAD_R - 0.0012
    disc = A.hull(PC + "/Col/Core", [[x, y, z] for x, y in _poly(r_in, 32) for z in (-h2, h2)], steel)
    A.make_collider(disc, pm, .0002)
    sh = cv["slot_half_deg"]
    for nm, (a0, a1) in (("E", (-90.0 + sh, 90.0 - sh)), ("W", (90.0 + sh, 270.0 - sh))):
        arc = [[COVER_R * math.cos(math.radians(a)), COVER_R * math.sin(math.radians(a))] for a in np.linspace(a0, a1, 25)]
        h = A.hull(PC + f"/Col/{nm}", [[x, y, z] for x, y in arc + [[0.0, 0.0]] for z in (-h2, h2)], steel)
        A.make_collider(h, pm, .0002)
    lab = cv["label"]; lx, ly = lab["xy_local"]; sx_, sy_ = lab["size"]
    paper = A.mat("LabelPaper", (.93, .92, .86), .9)
    lb = A.box(PC + "/Label", (lx, ly, h2 + 0.0001), (sx_, sy_, 0.0002), paper, .00005)
    A.make_collider(A.stage.GetPrimAtPath(PC + "/Label"), A.pmat("paper", .5, .45), .0002)
    for i, yy in enumerate((0.012, 0.006, 0.0, -0.006)):
        A.box(PC + f"/LabelText{i}", (lx, ly + yy, h2 + 0.00022), (sx_ * (0.7 if i else 0.8), 0.0018, 0.00002), A.mat("LabelInk", (.1, .1, .12), .8), .00001)
    A.box(PC + "/LabelTextRed", (lx, ly - 0.013, h2 + 0.00022), (sx_ * 0.6, 0.004, 0.00002), A.mat("LabelInkRed", (.6, .06, .05), .8), .00001)
    # declared clamp: cover held to the world while the screws are tight
    cj = UsdPhysics.FixedJoint.Define(st, CLAMP)
    cj.CreateBody1Rel().SetTargets([PC])
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw)).GetQuat()
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(cx), float(cy), float(zc))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return {"cover": PC, "clamp": CLAMP}


def _gasket(A, path, xyz, yaw, spec, mat):
    g = spec["gasket"]
    S._rigid(A, path, xyz, yaw, g["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(path)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("gasket_rubber", g["mu"], g["mu"] - .1)
    n = 24; h2 = g["t"] / 2
    for k in range(n):
        poly = _sector(0.0, 0.0, 0.0, g["r_in"] / math.cos(math.pi / n), G_RO_COL, 360.0 * k / n, 360.0 * (k + 1) / n, n=1)
        h = A.hull(path + f"/Col/S{k:02d}", [[x, y, z] for x, y in poly for z in (-h2, h2)], None)
        A.make_collider(h, pm, .00015); UsdGeom.Imageable(h).MakeInvisible()
    pts, faces = [], []
    m = 96
    for k in range(m):
        a0, a1 = 2 * math.pi * k / m, 2 * math.pi * (k + 1) / m
        for (ra, rb_, za, zb) in ((g["r_in"], g["r_out"], h2, h2), (g["r_out"], g["r_in"], -h2, -h2)):
            q = [[ra * math.cos(a0), ra * math.sin(a0), za], [rb_ * math.cos(a0), rb_ * math.sin(a0), zb],
                 [rb_ * math.cos(a1), rb_ * math.sin(a1), zb], [ra * math.cos(a1), ra * math.sin(a1), za]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
        for r, sgn in ((g["r_out"], 1), (g["r_in"], -1)):
            q = [[r * math.cos(a0), r * math.sin(a0), -h2], [r * math.cos(a1), r * math.sin(a1), -h2], [r * math.cos(a1), r * math.sin(a1), h2], [r * math.cos(a0), r * math.sin(a0), h2]]
            if sgn < 0: q = q[::-1]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    A.mesh(path + "/Vis", pts, faces, mat, 0.05)


def add_gaskets(A, spec):
    v = spec["valve"]; g = spec["gasket"]; cx, cy = v["center_xy"]; zf = v["groove"]["floor_z"]
    _gasket(A, PARTS["old_gasket"], (cx, cy, zf + g["t"] / 2 + 0.0001), v["yaw_deg"], spec, A.mat("GasketOldBlack", (.04, .04, .045), .85))
    t = spec["gasket_tray"]; tx, ty = t["center_xy"]
    tray = A.mat("PartsTrayGrey", (.30, .32, .34), .55, .2); pin = A.mat("TrayPin", (.70, .70, .72), .3, 1.)
    pm = A.pmat("gasket_tray", .5, .45)
    A.box(ROOT + "/GasketTray/Base", (tx, ty, BENCH_Z + 0.006), (0.11, 0.11, 0.012), tray, .003)
    A.collider_box(ROOT + "/GasketTray/BaseCol", (tx, ty, BENCH_Z + 0.006), (0.11, 0.11, 0.012), pm)
    zt = t["top_z"]
    for k, a in enumerate(t["pin_angles_deg"]):
        ar = math.radians(a + t["gasket_yaw_deg"]); px, py = tx + 0.026 * math.cos(ar), ty + 0.026 * math.sin(ar)
        h = _prism_hull(A, ROOT + f"/GasketTray/Pin{k}", [(px + p[0], py + p[1]) for p in _poly(t["pin_r"], 12)], zt, zt + t["pin_h"], pin, pm)
    _gasket(A, PARTS["new_gasket"], (tx, ty, zt + t["pin_h"] + g["t"] / 2 + 0.0001), t["gasket_yaw_deg"], spec, A.mat("GasketNewGreen", (.10, .42, .18), .7))
    return {"old": PARTS["old_gasket"], "new": PARTS["new_gasket"]}


def add_bin(A, spec):
    b = spec["bin"]; bx, by = b["center_xy"]; ix, iy = b["inner"]; h = b["wall_h"]; w = 0.004
    red = A.mat("ScrapBinRed", (.62, .12, .08), .5, .2); pm = A.pmat("bin", .5, .45)
    A.box(ROOT + "/Bin/Floor", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), red, .001)
    A.collider_box(ROOT + "/Bin/FloorCol", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), pm)
    for nm, c, sz in (("N", (bx, by + iy / 2 + w / 2), (ix + 2 * w, w)), ("S", (bx, by - iy / 2 - w / 2), (ix + 2 * w, w)),
                      ("E", (bx + ix / 2 + w / 2, by), (w, iy)), ("W", (bx - ix / 2 - w / 2, by), (w, iy))):
        A.box(ROOT + f"/Bin/Wall{nm}", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), red, .001)
        A.collider_box(ROOT + f"/Bin/Wall{nm}Col", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), pm)
    A.box(ROOT + "/Bin/Sign", (bx, by - iy / 2 - w - 0.0005, BENCH_Z + 0.030), (0.05, 0.001, 0.018), A.mat("SignWhite", (.92, .92, .9), .6), .0003)
    return {"bin": ROOT + "/Bin"}


def add_vent(A, spec):
    """Vent boss cast onto the valve body (local +x), with a deep pocket (the recessed-hex-bolt geometry: Ø28 pocket, inspection slot,
    washer) and the vent plug: a 13 mm hex bolt, link of a fixed-base articulation; revolute joint (axis z), angular drive
    stiffness 0, damping, max torque = thread friction torque (Coulomb friction), one-sided stop at the seat."""
    st = A.stage; vt = spec["vent"]; v = spec["valve"]
    ax, ay = vt["axis_xy"]; zf = vt["pocket_floor_z"]; zt = vt["rim_z"]
    body = A.mat("ValveBodyBlue", (.10, .22, .48), .45, .3); mach = A.mat("ValveMachined", (.68, .70, .72), .2, 1.)
    zinc = A.mat("BoltZinc", (.72, .72, .70), .28, 1.0)
    pm = A.pmat("vent_cast", .4, .35)
    P = ROOT + "/VentBoss"; A.xform(P)
    n = 40
    circ = [[VENT_BOSS_R * math.cos(2 * math.pi * k / n), VENT_BOSS_R * math.sin(2 * math.pi * k / n)] for k in range(n)]
    A.xform(P + "/Boss", (ax, ay, 0.0))
    _polyprism(A, P + "/Boss/Solid", circ, BENCH_Z - 0.001, zf, body, pm)
    slot_c = (v["yaw_deg"] + vt["slot_local_deg"]) % 360.0
    slot_top = vt["head_top_z"] + 0.022
    def in_slot(adeg):
        d = (adeg - slot_c + 180.0) % 360.0 - 180.0
        return abs(d) < vt["slot_half_deg"]
    S.ring_colliders(A, P + "/Boss/Wall", (0, 0), VENT_POCKET_R, VENT_BOSS_R, zf, zt, pm, n=n, skip=in_slot, visual_mat=body)
    S.ring_colliders(A, P + "/Boss/WallAboveSlot", (0, 0), VENT_POCKET_R, VENT_BOSS_R, slot_top, zt, pm, n=n, skip=lambda a: not in_slot(a), visual_mat=body)
    pts, faces = [], []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        q = ([VENT_POCKET_R * math.cos(a0), VENT_POCKET_R * math.sin(a0)], [VENT_BOSS_R * math.cos(a0), VENT_BOSS_R * math.sin(a0)],
             [VENT_BOSS_R * math.cos(a1), VENT_BOSS_R * math.sin(a1)], [VENT_POCKET_R * math.cos(a1), VENT_POCKET_R * math.sin(a1)])
        i = len(pts); pts += [[x, y, zt + 0.0003] for x, y in q]; faces.append([i, i + 1, i + 2, i + 3])
    A.mesh(P + "/Boss/RimFace", pts, faces, mach, 0.05)
    _polyprism(A, P + "/Boss/Floor", [[0.0139 * math.cos(2 * math.pi * k / 32), 0.0139 * math.sin(2 * math.pi * k / 32)] for k in range(32)], zf - 0.003, zf,
               A.mat("PocketDark", (.10, .11, .11), .7, .2), pm)
    wr = vt["washer_d_m"] / 2
    _polyprism(A, P + "/Boss/Washer", _poly(wr, 32), zf, zf + vt["washer_t_m"], zinc, pm)
    # web between the boss and the valve block (visual, below the valve top) + a small "VENT" tag
    R = _rotm(v["yaw_deg"]); cx, cy = v["center_xy"]
    W = lambda lx, ly: (np.array([cx, cy]) + R @ np.array([lx, ly])).tolist()
    _prism_hull(A, P + "/Web", [W(0.066, -0.012), W(0.092, -0.012), W(0.092, 0.012), W(0.066, 0.012)], BENCH_Z, v["top_z"] - 0.012, body)
    A.box(P + "/Tag", (*W(0.115, -VENT_BOSS_R - 0.0006), zt - 0.018), (0.022, 0.001, 0.010), A.mat("TagYellow", (.85, .65, .05), .5), .0003)
    # ---- the vent plug (the recessed-hex-bolt mechanism). Origin = centre of the head's top face.
    k_ = vt["head_h_m"]; PM = VMECH; PB = VMECH + "/Plug"
    mech = UsdGeom.Xform.Define(st, PM)
    UsdPhysics.ArticulationRootAPI.Apply(mech.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(mech.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64); pa.CreateSolverVelocityIterationCountAttr(4)
    zb = vt["head_top_z"] - k_ - 0.004
    base = A.xform(PM + "/Base", (ax, ay, zb), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([PM + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(ax), float(ay), float(zb))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    S._rigid(A, PB, (ax, ay, vt["head_top_z"]), vt["hex_yaw_deg"], vt["mass_kg"])
    pmb = A.pmat("vent_bolt_steel", vt["mu"], vt["mu"] - .05)
    poly = _hex12(vt["af_m"])
    _polyprism(A, PB + "/Head", poly, -k_, 0.0, zinc, pmb)
    _polyprism(A, PB + "/TopChamfer", [[0.93 * x, 0.93 * y] for x, y in poly], -0.0003, 0.0002, zinc)
    A.prism(PB + "/WasherFace", (0, 0, -k_ - VENT_HEAD_GAP / 2), vt["af_m"] * 0.46, VENT_HEAD_GAP, zinc, 32)
    for i, (dx, dy) in enumerate([(-0.0022, 0.0), (0.0022, 0.0)]):
        A.box(PB + f"/Mark{i}", (dx, dy, 0.00022), (0.0012, 0.0025, 0.0001), A.mat("MarkDark", (.25, .25, .25), .6), .00003)
    j = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
    j.CreateBody0Rel().SetTargets([PM + "/Base"]); j.CreateBody1Rel().SetTargets([PB])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(k_ + 0.004)))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), vt["hex_yaw_deg"]).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(VENT_DAMPING)
    drv.CreateMaxForceAttr(float(vt["thread_friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.3, 7200.0) if vt["thread_hand"] == "right" else (-7200.0, 0.3)
    j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))       # seated: no turning in the tightening direction
    return {"boss": P, "plug": PB, "thread_joint": PM + "/Thread",
            "thread_model": f"fixed-base articulation; revolute joint (plug axis), angular drive stiffness 0, damping {VENT_DAMPING} N*m*s/deg, max torque {vt['thread_friction_torque_Nm']:.3f} N*m (Coulomb friction), seat stop; no axial travel modeled"}


# ------------------------------------------------------------- the drive shaft: stand, guard cap, circlip, pulleys, keys
def add_stand(A, spec):
    """The bolted stand with the shaft (static): base plate, square post turned with the key's pocket, the socket's wall,
    journal and stud."""
    sh = spec["shaft"]; sx, sy = sh["center_xy"]
    iron = A.mat("StandBlue", (.13, .25, .40), .5, .4); steel = A.mat("ShaftGround", (.72, .73, .75), .22, .95)
    dark = A.mat("BoltBlack", (.05, .05, .055), .4, .7); seat = A.mat("SeatMachined", (.50, .52, .54), .3, .9)
    pm = A.pmat("stand_steel", .3, .25); pj = A.pmat("journal_oiled", .10, .08, "min")
    P = ROOT + "/Stand"; hs = SEAT_Z - BENCH_Z
    A.xform(P, (sx, sy, BENCH_Z), 0.0)
    A.box(P + "/Base", (0, 0, BASE[2] / 2), BASE, iron, .002)
    A.collider_box(P + "/BaseCol", (0, 0, BASE[2] / 2), BASE, pm, .0005)
    for k, (u, v) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        A.prism(P + f"/Bolt{k}", (u * 0.053, v * 0.053, BASE[2] + 0.003), 0.006, 0.006, dark, 6)
    Q = P + "/Post"; A.xform(Q, (0, 0, 0), sh["key_deg"])
    zp = hs - POCKET[2]
    A.box(Q + "/Body", (0, 0, (BASE[2] + zp) / 2), (2 * POST, 2 * POST, zp - BASE[2]), iron, .0005)
    A.collider_box(Q + "/BodyCol", (0, 0, (BASE[2] + zp) / 2), (2 * POST, 2 * POST, zp - BASE[2]), pm, .0003)
    _pocket_block(A, Q + "/Top", POST, POST, KEY_R, zp, hs, seat, pm)
    A.box(Q + "/PocketShade", (KEY_R, 0, zp + 0.0002), (POCKET[0] - 0.0004, POCKET[1] - 0.0004, 0.0003), A.mat("KeyPocketDark", (.04, .04, .045), .7), .0001)
    S.ring_colliders(A, Q + "/SocketWall", (0, 0), SOCK_RI, SOCK_RO, hs, hs + SOCK_H, pm, n=36, visual_mat=iron)
    _hull(A, P + "/JournalCol", _cyl(JOURNAL_R, hs, hs + JOURNAL_TOP, 32, 0.0015), pm=pj)
    _hull(A, P + "/Journal", _cyl(JOURNAL_R, hs, hs + JOURNAL_TOP, 48, 0.0015), steel)
    _hull(A, P + "/StudCol", _cyl(STUD_R, hs + JOURNAL_TOP - 0.001, hs + STUD_TOP, 20, 0.001), pm=pj)
    _hull(A, P + "/Stud", _cyl(STUD_R, hs + JOURNAL_TOP - 0.001, hs + STUD_TOP, 24, 0.001), dark)
    A.prism(P + "/Groove", (0, 0, hs + PUL_H + RING_T / 2 + 0.00005), JOURNAL_R + 0.00002, RING_T + 0.0004, dark, 48)


def add_beside(A, spec):
    """The parts tray (a floor and four walls), the grey mat for the big old parts, the key rack: all static."""
    t = spec["parts_tray"]; T = ROOT + "/PartsTray"; IX, IY = TRAY_IN; W = TRAY_WALL
    blue = A.mat("TrayBlue", (.10, .30, .62), .45); pmt = A.pmat("tray_pp", .5, .4)
    A.xform(T, (*t["center_xy"], BENCH_Z), 0.0)
    for nm_, c, sz in (("Floor", (0, 0, TRAY_FLOOR / 2), (IX + 2 * W, IY + 2 * W, TRAY_FLOOR)),
                       ("WallXm", (-(IX + W) / 2, 0, TRAY_H / 2), (W, IY + 2 * W, TRAY_H)), ("WallXp", ((IX + W) / 2, 0, TRAY_H / 2), (W, IY + 2 * W, TRAY_H)),
                       ("WallYm", (0, -(IY + W) / 2, TRAY_H / 2), (IX, W, TRAY_H)), ("WallYp", (0, (IY + W) / 2, TRAY_H / 2), (IX, W, TRAY_H))):
        A.box(T + "/" + nm_, c, sz, blue, .001); A.collider_box(T + "/Col" + nm_, c, sz, pmt, .0005)
    m = spec["mat"]; M = ROOT + "/Mat"
    A.xform(M, (*m["center_xy"], BENCH_Z), 0.0)
    A.box(M + "/Rubber", (0, 0, MAT[2] / 2), MAT, A.mat("MatGrey", (.33, .34, .35), .85), .0005)
    A.collider_box(M + "/RubberCol", (0, 0, MAT[2] / 2), MAT, A.pmat("mat_rubber", .7, .6), .0005)
    r = spec["rack"]; R = ROOT + "/Rack"; zp = RACK[2] - POCKET[2]
    wood = A.mat("RackBrass", (.70, .56, .28), .35, .8); pm = A.pmat("stand_steel", .3, .25)
    A.xform(R, (*r["center_xy"], BENCH_Z), r["yaw_deg"])
    A.box(R + "/Bottom", (0, 0, zp / 2), (RACK[0], RACK[1], zp), wood, .0003)
    A.collider_box(R + "/BottomCol", (0, 0, zp / 2), (RACK[0], RACK[1], zp), pm, .0003)
    _pocket_block(A, R + "/Top", RACK[0] / 2, RACK[1] / 2, 0.0, zp, RACK[2], wood, pm)


def add_pulley(A, name, xyz, yaw_deg, worn):
    """A flat-belt pulley: a rim, a hub boss under it, a bore, a slot for the key across the boss's underside at its +x, a
    white line on its top and rim above the slot. Colliders: rings of convex sectors and two fillers beside the slot."""
    P = PARTS[name]
    prim = S._rigid(A, P, xyz, yaw_deg, PUL_MASS)
    mapi = UsdPhysics.MassAPI(prim)
    mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(1.6e-4, 1.6e-4, 2.0e-4)); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0.0205))
    rb = PhysxSchema.PhysxRigidBodyAPI(prim)                          # a tool's edge on a seam between two sectors gives sideways contacts
    rb.CreateMaxDepenetrationVelocityAttr(0.1); rb.CreateMaxContactImpulseAttr(MAX_CONTACT_N * PHYS_DT)     # that fight: bound them
    look = A.mat("PulleyWorn", (.34, .28, .23), .65, .6) if worn else A.mat("PulleyNew", (.74, .75, .77), .25, .95)
    pm = A.pmat("pulley_oiled", .20, .16, "min")
    _wide_sectors(A, P + "/ColRim", BORE_R, PUL_R, RIM_Z0, PUL_H, 0.0, 360.0, 8, pm)
    _wide_sectors(A, P + "/ColBoss", BORE_R, BOSS_R, KEYSLOT_D, RIM_Z0, 0.0, 360.0, 12, pm)
    a0, w = 30.0, KEYSLOT_W / 2
    _wide_sectors(A, P + "/ColFoot", BORE_R, BOSS_R, 0.0, KEYSLOT_D, a0, 360.0 - a0, 10, pm)
    c, s = math.cos(math.radians(a0)), math.sin(math.radians(a0)); ri, ro = BORE_R / math.cos(math.radians(7.5)), BOSS_R
    for nm_, g in (("P", 1.0), ("M", -1.0)):
        poly = [(math.sqrt(ri ** 2 - w ** 2), w), (math.sqrt(ro ** 2 - w ** 2), w), (ro * math.cos(math.radians(19)), ro * math.sin(math.radians(19))),
                (ro * c, ro * s), (ri * c, ri * s)]
        pts = [[x, g * y, z] for x, y in poly for z in (0.0, KEYSLOT_D)]
        _hull(A, P + "/ColSlot" + nm_, pts, pm=pm); _hull(A, P + "/SlotSide" + nm_, pts, look)
    _tube(A, P + "/Rim", PUL_R, BORE_R, RIM_Z0, PUL_H, look, n=72)
    _tube(A, P + "/Boss", BOSS_R, BORE_R, KEYSLOT_D, RIM_Z0, look)
    _arc(A, P + "/Foot", BORE_R, BOSS_R, 0.0, KEYSLOT_D, a0, 360.0 - a0, look)
    _tube(A, P + "/HubFace", HUB_R, HUB_R - 0.0006, PUL_H - 0.0001, PUL_H + 0.0001, A.mat("HubLine", (.10, .10, .11), .5))
    white = A.mat("PaintWhite", (.93, .93, .90), .6)
    A.box(P + "/MarkTop", (0.0255, 0, PUL_H), (0.0120, 0.0020, 0.0002), white, .00005)
    A.box(P + "/MarkRim", (PUL_R, 0, (RIM_Z0 + PUL_H) / 2), (0.0004, 0.0020, PUL_H - RIM_Z0 - 0.001), white, .00005)


def add_key(A, name, xyz, yaw_deg, worn):
    """A drive key: a bar standing upright (its frame: the middle of its underside, x = radial), all ends chamfered."""
    K = PARTS[name]
    prim = S._rigid(A, K, xyz, yaw_deg, KEY_MASS)
    mapi = UsdPhysics.MassAPI(prim); mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6)); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, KEY[2] / 2))
    hx, hy, h = KEY[0] / 2, KEY[1] / 2, KEY[2]; c = 0.0005
    pts = [[u * (hx - d), v * (hy - d), z] for u in (-1, 1) for v in (-1, 1) for d, z in ((c, 0.0), (0.0, c), (0.0, h - c / 2), (c / 2, h))]
    look = A.mat("KeyWorn", (.30, .22, .16), .6, .7) if worn else A.mat("KeyBright", (.80, .81, .82), .2, .95)
    _hull(A, K + "/Body", pts, look)
    _hull(A, K + "/Col", pts, pm=A.pmat("key_steel", .45, .40, "min"))


def add_cap(A, spec):
    """The guard cap with its captive nut: a floating articulation (the cap the root link). The cap: a skirt round the
    circlip, a web with the stud's hole, a deep well; the nut: six sectors round the stud's hole, on a revolute joint
    (loosen-nut-in-counterbore's friction drive and one-way limits)."""
    st = A.stage; sx, sy = spec["shaft"]["center_xy"]; z0 = spec["cap"]["bottom_z"]; n = spec["nut"]
    _art_root(A, CAP_ART)
    alu = A.mat("CapAlu", (.62, .64, .67), .35, .85); zinc = A.mat("NutZinc", (.80, .74, .50), .3, .9); pm = A.pmat("cap_alu", .40, .35)
    C = PARTS["cap"]; cp = S._rigid(A, C, (sx, sy, z0), 0.0, CAP_MASS)
    mapi = UsdPhysics.MassAPI(cp); mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(9e-5, 9e-5, 8e-5)); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0.024))
    z1, z2 = CAV_H, CAV_H + WEB_T
    for nm_, ri, za, zb in (("Skirt", CAV_R, 0.0, z1), ("Web", WEB_HOLE, z1, z2), ("Well", WELL_R, z2, CAP_H)):
        _sectors(A, C + "/Col" + nm_, ri, CAP_R, za, zb, 0.0, 360.0, 24, pm)
        _tube(A, C + "/" + nm_, CAP_R, ri, za, zb, alu, n=64)
    _tube(A, C + "/Washer", 0.0080, WEB_HOLE, z2, z2 + WASHER_T, zinc)
    N = PARTS["nut"]; np_ = S._rigid(A, N, (sx, sy, z0 + NUT_Z), n["rest_deg"], NUT_MASS)
    UsdPhysics.MassAPI(np_).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 2e-6))
    pn = A.pmat("nut_zinc", .35, .3)
    for k in range(6):
        a, b = math.radians(60 * k), math.radians(60 * (k + 1))
        pts = [[r * math.cos(t), r * math.sin(t), z] for t in (a, b) for r in (NUT_HOLE / math.cos(math.pi / 6), NUT_R) for z in (0.0, NUT_H)]
        _hull(A, N + f"/Col{k}", pts, pm=pn); _hull(A, N + f"/Vis{k}", pts, zinc)
    jt = UsdPhysics.RevoluteJoint.Define(st, NUT_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(C)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(N)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(NUT_Z))); jt.CreateLocalRot0Attr().Set(_q(n["rest_deg"]))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(0.02); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(n["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.5, LIMIT_DEG) if n["loosen_sign"] > 0 else (-LIMIT_DEG, 0.5)
    jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)


def add_circlip(A, spec):
    """The circlip of circlip-off-the-shaft: a floating articulation (band = root link; two lugs on spring slides)."""
    st = A.stage; r = spec["ring"]; cx, cy = r["center_xy"]; yaw = r["lug_dir_deg"]; z0 = r["bottom_z"]
    _art_root(A, RING_ART)
    spring = A.mat("SpringSteelBlue", (.10, .12, .16), .25, .9)
    pm_r = A.pmat("circlip_oily", .15, .12, "min")                     # oily spring steel: friction does not spread it
    RP = PARTS["ring"]
    rp = S._rigid(A, RP, (float(cx), float(cy), float(z0)), yaw, RING_MASS)
    UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 2e-5))
    _arc(A, RP + "/Band", RING_RI, RING_RO, 0.0, RING_T, BAND_A, 360.0 - BAND_A, spring, 56)
    _sectors(A, RP + "/Col", RING_RI_COL, RING_RO, 0.0, RING_T, BAND_A, 360.0 - BAND_A, 28, pm_r, 0.0002)
    for side, path, jp in ((1, PARTS["lug_l"], SLIDE_L), (-1, PARTS["lug_r"], SLIDE_R)):
        lx, ly = LUG_C[0], side * LUG_C[1]
        wx, wy = _turned(yaw, lx, ly)
        lp = S._rigid(A, path, (float(cx + wx), float(cy + wy), float(z0)), yaw, LUG_MASS)
        UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 4e-6))
        for nm_, lo, hi in _lug_boxes(side):
            c = [(a + b) / 2 for a, b in zip(lo, hi)]; sz = [b - a for a, b in zip(lo, hi)]
            A.box(path + "/" + nm_, tuple(c), tuple(sz), spring, .0001)
            _hull(A, path + "/Col" + nm_, box_pts(lo, hi), pm=pm_r, offset=0.0005)
        sj = UsdPhysics.PrismaticJoint.Define(st, jp)
        sj.CreateBody0Rel().SetTargets([Sdf.Path(RP)]); sj.CreateBody1Rel().SetTargets([Sdf.Path(path)])
        sj.CreateAxisAttr("Y"); sj.CreateCollisionEnabledAttr(False)
        sj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), 0.0)); sj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        sj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); sj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        sj.CreateLowerLimitAttr(0.0 if side > 0 else -TRAVEL); sj.CreateUpperLimitAttr(TRAVEL if side > 0 else 0.0)
        dv = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), "linear")
        dv.CreateTypeAttr("force"); dv.CreateStiffnessAttr(float(r["stiffness_N_per_m"])); dv.CreateDampingAttr(10.0)
        dv.CreateTargetPositionAttr(float(-side * PRELOAD)); dv.CreateMaxForceAttr(1.0e3)


def post_build(H, spec):
    """The declared world joints as the scene starts: the cap's thread, the circlip's groove, the old key's seat and the old
    pulley's press fit (see the module's docstring; extra_state changes them)."""
    st = H["stage"]; sh = spec["shaft"]; sx, sy = sh["center_xy"]; p = spec["pocket"]; r = spec["ring"]
    k = _world_joint(st, UsdPhysics.FixedJoint, THREAD_J, "cap", (sx, sy, spec["cap"]["bottom_z"]), Gf.Quatf(1, 0, 0, 0), 1e6, 1e6, True)
    k.CreateCollisionEnabledAttr(True)
    _world_joint(st, UsdPhysics.FixedJoint, GROOVE_J, "ring", (sx, sy, r["bottom_z"]), _q(r["lug_dir_deg"]), 1e6, 1e6, True).CreateCollisionEnabledAttr(False)
    k = _world_joint(st, UsdPhysics.Joint, KEYSEAT_J, "old_key", (*p["center_xy"], p["floor_z"]), _q(p["yaw_deg"]), spec["key"]["seat_N"], 1e4)
    la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "transZ"); la.CreateLowAttr(-0.001); la.CreateHighAttr(0.0002); k.CreateCollisionEnabledAttr(True)
    _press_fit(st, FIT_J + "_old_pulley_0", "old_pulley", (sx, sy, SEAT_Z + 0.0001), _q(sh["key_deg"]), spec["pulley"]["pull_off_N"])
    return {"joints": [THREAD_J, GROOVE_J, KEYSEAT_J, FIT_J + "_old_pulley_0"]}


# ---------------------------------------------------------------------------------------------- runtime hooks: the valve
def _qyaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _valve_state(env):
    st = getattr(env, "_valve", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=ROOT + f"/Mech/Screw{k}/Head", name=f"valve_screw{k}"); h.initialize(); heads.append(h)
        y0 = [_qyaw(np.asarray(h.get_world_pose()[1], float)) for h in heads]
        vh = SingleRigidPrim(prim_path=VMECH + "/Plug", name="vent_plug"); vh.initialize()
        vy0 = _qyaw(np.asarray(vh.get_world_pose()[1], float))
        st = env._valve = {"heads": heads, "prev": y0, "acc": [0.0, 0.0], "max": [0.0, 0.0], "clamp": True, "clamp_path": CLAMP, "n_clamp": 0, "released_once": False,
                         "vent": vh, "vprev": vy0, "vacc": 0.0, "vmax": 0.0}
    return st


def vent_angle(env):
    """Vent plug loosening (deg, hand-aware: >= 360 = open, <= 30 = at its seat); st["vacc"] = raw head rotation
    (counter-clockwise from above positive), which is what observe() reports."""
    st = _valve_state(env)
    y = _qyaw(np.asarray(st["vent"].get_world_pose()[1], float))
    st["vacc"] += (y - st["vprev"] + 180.0) % 360.0 - 180.0; st["vprev"] = y
    a = vent_sign(env.spec) * st["vacc"]; st["vmax"] = max(st["vmax"], a)
    return a


def screw_angles(env):
    """Loosening progress per screw (deg, hand-aware: >= 720 = backed out, <= 30 = at the seat). st["acc"] keeps the
    raw head rotation (counter-clockwise from above positive), which is what observe() reports."""
    st = _valve_state(env)
    for k, h in enumerate(st["heads"]):
        y = _qyaw(np.asarray(h.get_world_pose()[1], float))
        st["acc"][k] += (y - st["prev"][k] + 180.0) % 360.0 - 180.0; st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(env.spec, k) * st["acc"][k])
    return [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]


def cover_seated(env, tol_mm=0.4, tol_deg=5.0):
    """(The screw heads in its slots stop the cover at 4.6 deg: lying on its seat it is always within tol_deg.)"""
    sp = env.spec; v = sp["valve"]; c = env.part_state("cover")
    p = np.array(c["pos"]); q = c["quat_wxyz"]
    lat = math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]) * 1000
    dz = (p[2] - COVER_T / 2 - v["seat_z"]) * 1000
    w, x, y, z = q; tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    dyaw = (_qyaw(q) - v["yaw_deg"] + 180.0) % 360.0 - 180.0
    dyaw = min(abs(dyaw), abs(abs(dyaw) - 180.0))         # the cover is symmetric under a half turn
    return bool(lat <= 1.0 and abs(dz) <= tol_mm and tilt < 1.0 and dyaw <= tol_deg), {"lat_mm": lat, "dz_mm": dz, "tilt_deg": tilt, "dyaw_deg": dyaw}


def valve_row(env):
    """30 Hz: screw angles; declared clamp release (both screws loosened >= 720 deg) / re-engage (cover seated and both
    screws back within 30 deg of their seat)."""
    st = _valve_state(env); acc = screw_angles(env); va = vent_angle(env)
    if st["clamp"] and all(a >= LOOSE_DEG for a in acc) and va >= VENT_OPEN_DEG:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["clamp_path"])).CreateJointEnabledAttr().Set(False)
        st["clamp"] = False; st["released_once"] = True
        env.event("cover_clamp_released", screws_deg=[round(a, 1) for a in acc], vent_deg=round(va, 1),
                  label="declared: vent plug open (>= 1 turn: line vacuum vented) and both screws backed out (>= 2 turns)")
    elif (not st["clamp"]) and st["released_once"] and all(a <= TIGHT_DEG for a in acc):
        ok, d = cover_seated(env)
        if ok:
            c = env.part_state("cover"); st["n_clamp"] += 1
            path = CLAMP + f"_{st['n_clamp']}"
            cj = UsdPhysics.FixedJoint.Define(env.stage, path)
            cj.CreateBody1Rel().SetTargets([PARTS["cover"]])
            p = c["pos"]; q = c["quat_wxyz"]
            cj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, p))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q[0]), float(q[1]), float(q[2]), float(q[3])))
            cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
            st["clamp"] = True; st["clamp_path"] = path
            env.event("cover_clamp_engaged", screws_deg=[round(a, 1) for a in acc], seat={k: round(v, 3) for k, v in d.items()},
                      label="declared: cover seated and both screws tightened to their seat")
    return {"screw_deg": [round(a, 2) for a in acc], "screw_raw_deg": [round(a, 2) for a in st["acc"]], "screw_max_deg": [round(a, 2) for a in st["max"]], "clamp": bool(st["clamp"]),
            "clamp_released_once": bool(st["released_once"]),
            "vent_deg": round(va, 2), "vent_raw_deg": round(st["vacc"], 2), "vent_max_deg": round(st["vmax"], 2)}


# ---------------------------------------------------------------------------------------------- runtime hooks: the shaft
def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def on_contact_wants(n0, n1):
    return "new_pulley" in (n0, n1) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """The load a tool puts down on the new pulley outside its hub: the vertical part of its contact impulses (normal and
    friction) on the pulley's top face (its upper 2 mm) at r > 18 mm, summed between two trace rows."""
    s = env.part_state("new_pulley"); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"])
    for pts in (points, friction):
        for pos, imp in pts:
            d = R.T @ (np.asarray(pos, float) - p)
            if d[2] > PUL_H - 0.002 and math.hypot(d[0], d[1]) > HUB_R:
                env._hub_out = getattr(env, "_hub_out", 0.0) + abs(float(imp[2]))


def nut_deg(env):
    """The nut's turn from its rest in the cap (deg, counter-clockwise +), unwrapped from the two links' poses."""
    st = env._ps; a = _yaw(_R(env.part_state("cap")["quat_wxyz"]).T @ _R(env.part_state("nut")["quat_wxyz"]))
    if st["nut_prev"] is None:
        st["nut_prev"] = env.spec["nut"]["rest_deg"]
    st["nut"] += (a - st["nut_prev"] + 180.0) % 360.0 - 180.0; st["nut_prev"] = a
    return st["nut"]


def ring_spread(env):
    """How far each lug is spread from its rest place (mm)."""
    s = env.part_state("ring"); p = np.asarray(s["pos"], float); y = _R(s["quat_wxyz"])[:, 1]
    return [1000.0 * (g * float(y @ (np.asarray(env.part_state(n)["pos"], float) - p)) - LUG_C[1]) for n, g in (("lug_l", 1), ("lug_r", -1))]


def on_shaft(env, name):
    """A pulley on the shaft: its underside's height above the seat (m), the axis offset there (m), its tilt (deg)."""
    s = env.part_state(name); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"]); sh = env.spec["shaft"]
    return float(p[2]) - SEAT_Z, math.hypot(p[0] - sh["center_xy"][0], p[1] - sh["center_xy"][1]), math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _shaft_state(env):
    st = getattr(env, "_ps", None)
    if st is None:
        st = env._ps = {"nut": 0.0, "nut_prev": None, "cap_free": False, "spread": False, "changes": [], "n": 1,
                        "fit": {"old_pulley": FIT_J + "_old_pulley_0", "new_pulley": None}}
        env.world.add_physics_callback("press_fit_entry", lambda dt: press_fit_entry(env))
    return st


def _set_enabled(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))


def press_fit_entry(env):
    """Every physics step (240 Hz: a falling pulley would cross the fit's 10 mm between two rows): a pulley that comes onto
    the journal's last 10 mm gets its press fit."""
    st = env._ps
    for name, key in (("old_pulley", "pull_off_N"), ("new_pulley", "press_on_N")):
        if st["fit"][name] or float(env.parts[name].get_world_pose()[0][2]) - SEAT_Z >= FIT_LEN:
            continue
        up, off, tilt = on_shaft(env, name)
        if off < 0.001 and tilt < 3.0:
            path = f"{FIT_J}_{name}_{st['n']}"; st["n"] += 1; s = env.part_state(name); q = s["quat_wxyz"]
            _press_fit(env.stage, path, name, s["pos"], Gf.Quatf(*map(float, q)), env.spec["pulley"][key])
            st["fit"][name] = path; st["changes"].append({"joint": path, "change": "created (pulley on the fit)", "t": round(float(env.world.current_time), 4)})
            env.event("press_fit_entered", part=name, up_mm=round(1000 * up, 2), label="the pulley is on its press fit")


def shaft_row(env):
    """30 Hz: nut_loosened_deg (+ = the loosening way), cap_free (latched: the thread let go at 720 deg), lug_spread_mm,
    ring_spread (latched: 0.7 mm each), old_fit / new_fit (the press fit holds that pulley now), hub_out_impulse_Ns (see
    on_contact). It makes the declared mechanisms' changes and logs an event for each."""
    st = _shaft_state(env); sp = env.spec; t = round(float(env.world.current_time), 4)
    d = sp["nut"]["loosen_sign"] * nut_deg(env)
    if not st["cap_free"] and d >= NUT_LOOSE_DEG:
        st["cap_free"] = True; _set_enabled(env, THREAD_J, False)
        st["changes"].append({"joint": THREAD_J, "change": "disabled (nut two turns loose)", "t": t})
        env.event("cap_free", turned_deg=round(d, 1), label="the nut is off its thread: the guard cap is free")
    spread = ring_spread(env)
    if not st["spread"] and min(spread) >= 1000.0 * FREE_AT:
        st["spread"] = True; j = UsdPhysics.Joint(env.stage.GetPrimAtPath(GROOVE_J))
        j.GetBreakForceAttr().Set(LOOSE_BREAK_N); j.GetBreakTorqueAttr().Set(0.01)
        st["changes"].append({"joint": GROOVE_J, "change": "breakForce -> 0.3 N (lugs spread)", "t": t})
        env.event("ring_spread", spread_mm=[round(v, 2) for v in spread], label="the lugs are spread: the circlip is out of its groove")
    for name in ("old_pulley", "new_pulley"):                          # (a pulley comes onto its fit in press_fit_entry)
        up, off, _ = on_shaft(env, name); fit = st["fit"][name]
        if fit and (up > FIT_LEN + 0.0005 or off > 0.002):
            _set_enabled(env, fit, False); st["fit"][name] = None
            st["changes"].append({"joint": fit, "change": "disabled (pulley off the fit)", "t": t})
            env.event("press_fit_left", part=name, up_mm=round(1000 * up, 2), label="the pulley is off its press fit")
    out = getattr(env, "_hub_out", 0.0); env._hub_out = 0.0
    return {"nut_loosened_deg": round(d, 2), "cap_free": st["cap_free"], "lug_spread_mm": [round(v, 3) for v in spread], "ring_spread": st["spread"],
            "old_fit": bool(st["fit"]["old_pulley"]), "new_fit": bool(st["fit"]["new_pulley"]), "hub_out_impulse_Ns": round(out, 5)}


# ----------------------------------------------------------------------------------------------- runtime hooks: the unit
def observe_valve(env):
    sp = env.spec; v = sp["valve"]; sc = sp["screws"]; o = {"objects": {}, "fixtures": {}}
    for k in ("cover", "old_gasket", "new_gasket"):
        s = env.part_state(k)
        o["objects"][k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()}
    o["objects"]["cover"].update(size_m={"diameter": 2 * COVER_R, "thickness": COVER_T},
                                 note="pos = centre; local z up; two open slots for the screw heads along the cover's local +-y; a paper label is stuck on its top (position not reported)")
    for k in ("old_gasket", "new_gasket"):
        o["objects"][k].update(size_m={"inner_diameter": 2 * G_RI, "outer_diameter": 2 * G_RO, "thickness": G_T}, note="flat rubber ring; pos = centre, local z = ring axis")
    st = getattr(env, "_valve", None)
    heads = []
    for k in range(2):
        if st is not None:
            p, q = st["heads"][k].get_world_pose(); p = np.asarray(p, float); hy = _qyaw(np.asarray(q, float))
        else:
            sx, sy = screw_xy(sp, k); p = np.array([sx, sy, v["top_z"] - 0.0005]); hy = sc["slot_yaw_deg"][k]
        heads.append({"head_top_center_xyz": np.round(p, 5).tolist(), "slot_yaw_deg": round(hy, 2), "head_diameter_m": 2 * HEAD_R,
                      "slot_width_m": SLOT_W, "slot_depth_m": SLOT_D, "turned_deg": round((st["acc"][k] if st else 0.0), 1),
                      "note": "the slot runs along slot_yaw_deg + 90 deg; turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand "
                              "(right: loosens counter-clockwise, left: clockwise) is not reported; turned the tightening way the screw is at its seat"})
    o["fixtures"] = {
        "valve": {"axis_xy": [round(x, 5) for x in v["center_xy"]], "yaw_deg": round(v["yaw_deg"], 3), "top_z": round(v["top_z"], 5),
                  "cover_seat_z": round(v["seat_z"], 5), "recess_diameter_m": 2 * RECESS_R,
                  "groove": {"inner_diameter_m": 2 * GR_RI, "outer_diameter_m": 2 * GR_RO,
                             "note": "gasket groove in the seat face; its depth (2.6-3.0 mm) is not reported; a removal notch (about 5 mm wide, 3.2 mm deeper than the groove, from 25.5 to 36 mm from the axis) "
                                     "cuts through its outer wall at the valve's local +x direction"},
                  "notch_center_xy": [round(x, 5) for x in body_to_world(sp, [(NOTCH_R0 + NOTCH_R1) / 2, 0.0])]},
        "screws": heads,
        "gasket_tray": {"center_xy": [round(x, 5) for x in sp["gasket_tray"]["center_xy"]], "top_z": sp["gasket_tray"]["top_z"], "note": "new gasket lies on three pins (8 mm tall)"},
        "scrap_bin": {"center_xy": [round(x, 5) for x in sp["bin"]["center_xy"]], "inner_size_m": sp["bin"]["inner"], "floor_z": sp["bin"]["floor_z"], "wall_height_m": sp["bin"]["wall_h"]},
        "cover_clamp": ("engaged" if (st is None or st["clamp"]) else "released")}
    vt = sp["vent"]
    if st is not None:
        p, q = st["vent"].get_world_pose(); p = np.asarray(p, float); q = np.asarray(q, float); vturn = st["vacc"]
    else:
        p = np.array([vt["axis_xy"][0], vt["axis_xy"][1], vt["head_top_z"]]); h_ = math.radians(vt["hex_yaw_deg"] / 2); q = np.array([math.cos(h_), 0, 0, math.sin(h_)]); vturn = 0.0
    o["fixtures"]["vent_plug"] = {"pocket_axis_xy": [round(x, 5) for x in vt["axis_xy"]], "pocket_rim_z": round(vt["rim_z"], 5),
                                  "pocket_diameter_m": 2 * VENT_POCKET_R, "boss_outer_diameter_m": 2 * VENT_BOSS_R,
                                  "inspection_slot_direction_deg": round((sp["valve"]["yaw_deg"] + vt["slot_local_deg"]) % 360.0, 2),
                                  "head_top_center_xyz": np.round(p, 5).tolist(), "head_quat_wxyz": np.round(q, 5).tolist(),
                                  "hex_yaw_deg": round(_qyaw(q), 2), "across_flats_m": VENT_AF, "head_height_m": VENT_HEAD_H,
                                  "turned_deg": round(vturn, 1),
                                  "note": "13 mm hex head; two flats are perpendicular to the head's local x axis (hex_yaw_deg; repeats every 60 deg); "
                                          "turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand "
                                          "(right: opens counter-clockwise, left: clockwise) is not reported; turned the closing way the plug is at its seat"}
    return o


def observe_shaft(env):
    sp = env.spec; st = _shaft_state(env); objs = {}
    for k in SHAFT_PARTS:
        s = env.part_state(k)
        objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(_yaw(_R(s["quat_wxyz"])), 3)}
    objs["cap"].update(diameter_m=2 * CAP_R, height_m=CAP_H, well_diameter_m=2 * WELL_R, well_floor_m=CAV_H + WEB_T, mass_kg=CAP_MASS,
                       note="pos = the middle of its underside; the nut is captive at the bottom of its well (well_floor_m above pos)")
    objs["nut"].update(af_m=NUT_AF, h_m=NUT_H, turned_deg=round(st["nut"], 2),
                       note="pos = the middle of its underside; a corner points along yaw_deg; turned_deg = its turn in the cap from rest, "
                            "counter-clockwise +; which way loosens and how hard it turns are not reported")
    s = env.part_state("ring"); R = _R(s["quat_wxyz"])
    holes = [np.round(np.asarray(env.part_state(n)["pos"], float) + R[:, 2] * RING_T, 5).tolist() for n in ("lug_l", "lug_r")]
    objs["ring"].update(lug_holes_xyz=holes, lug_spread_mm=[round(v, 3) for v in ring_spread(env)], thickness_m=RING_T, lug_hole_m=HOLE,
                        outer_diameter_m=2 * RING_RO, note="the circlip; pos = the centre of its underside; its x axis (yaw_deg) points to the gap "
                        "between the lugs; both lugs spread 0.7 mm free it; how hard they spring back is not reported")
    for k in ("old_pulley", "new_pulley"):
        objs[k].update(diameter_m=2 * PUL_R, height_m=PUL_H, rim_underside_m=RIM_Z0, boss_diameter_m=2 * BOSS_R, bore_diameter_m=2 * BORE_R,
                       slot_m=[KEYSLOT_W, KEYSLOT_D], hub_diameter_m=2 * HUB_R, mass_kg=PUL_MASS,
                       note="pos = the middle of its boss's underside; the key slot is at yaw_deg; the press fit's forces are not reported")
    for k in ("old_key", "new_key"):
        objs[k].update(size_m=list(KEY), note="pos = the middle of its underside; it stands upright, its 8 mm side along yaw_deg")
    sh = sp["shaft"]
    fx = {"shaft": {**{k: sh[k] for k in ("center_xy", "seat_z", "journal_top_z", "stud_top_z")}, "journal_diameter_m": 2 * JOURNAL_R, "stud_diameter_m": 2 * STUD_R,
                    "note": "seat_z = the floor of the stand's round socket, where the pulley's boss seats"},
          "stand": {"base_size_m": list(BASE), "socket_inner_diameter_m": 2 * SOCK_RI, "socket_outer_diameter_m": 2 * SOCK_RO, "socket_wall_top_z": round(SEAT_Z + SOCK_H, 5)},
          "key_pocket": {**sp["pocket"], "top_z": SEAT_Z}, "key_rack": {**sp["rack"], "pocket": list(POCKET)},
          "parts_tray": sp["parts_tray"], "mat": sp["mat"]}
    return {"objects": objs, "fixtures": fx}


def privileged_observation(env):
    v, s = observe_valve(env), observe_shaft(env); sp = env.spec
    return {"objects": {**v["objects"], **s["objects"]},
            "fixtures": {**v["fixtures"], **s["fixtures"], "worktop_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def extra_state(env):
    """30 Hz: both halves' measured states and the switches of their declared mechanisms; wrist_N: the net force that the wrist
    sensor reads (mean over the row)."""
    return {**valve_row(env), **shaft_row(env), "wrist_N": round(float(np.linalg.norm(env.wrist_wrench()[0])), 3)}


def name_of(p):
    if "/Mech/Vent/Plug" in p: return "vent_plug"
    if "/Mech/Vent" in p or "/VentBoss" in p: return "vent_boss"
    if "/Mech/Screw" in p: return "screw" + p.split("/Mech/Screw")[1][0]
    for key, nm in (("/Valve/", "valve"), ("/GasketTray/", "gasket_tray"), ("/Bin/", "bin"), ("/Stand/", "stand"), ("/PartsTray/", "parts_tray"),
                    ("/Mat/", "mat"), ("/Rack/", "rack"), ("/BasePlate/", "base_plate"), ("/Bench/", "bench")):
        if ROOT + key in p: return nm
    return None


def audit_extra(env):
    return {"declared_joint_changes": _shaft_state(env)["changes"], "note": "No pose writes to parts."}


def hud(env):
    try:
        st, sp = env._valve, env.spec
        a = [hand_sign(sp, k) * st["acc"][k] for k in range(2)]; up = 1000.0 * on_shaft(env, "new_pulley")[0]
        return (f"Measured: vent plug {vent_sign(sp) * st['vacc']:+.0f}° (open at ≥ 360°) · screws {a[0]:+.0f}° / {a[1]:+.0f}° (≥ 720°) · cover clamp "
                f"{'ON' if st['clamp'] else 'released'} · nut {sp['nut']['loosen_sign'] * env._ps['nut']:.0f}° loose (≥ 720°) · new pulley {up:.1f} mm above its seat")
    except Exception:
        return ""


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance bench would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "valve": ((0.65, 0.19, 1.02), (0.50, 0.02, 0.87), 38.0),
        "valve_top": ((0.52, 0.03, 1.09), (0.50, 0.02, 0.87), 40.0),              # from above, onto the cover
        "vent": ((0.742, 0.173, 0.95), (0.613, 0.02, 0.843), 38.0),               # toward the vent pocket's inspection slot
        "tray_and_bin": ((0.98, 0.0, BENCH_Z + 0.42), (0.33, 0.0, BENCH_Z + 0.02), 23.0),
        "stand_top": ((0.53, -0.33, BENCH_Z + 0.46), (0.50, -0.28, SEAT_Z), 30.0),   # from above, into the cap's well and the socket
        "stand_side": ((0.74, -0.04, BENCH_Z + 0.16), (0.50, -0.28, BENCH_Z + 0.05), 30.0),
        "mat_and_parts": ((0.90, -0.56, BENCH_Z + 0.46), (0.58, -0.34, BENCH_Z), 26.0),   # the mat, the new pulley, the parts tray
        "rack_and_tray": ((0.36, -0.66, BENCH_Z + 0.40), (0.35, -0.38, BENCH_Z), 26.0),   # the key rack and the parts tray
    }


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 8 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]
