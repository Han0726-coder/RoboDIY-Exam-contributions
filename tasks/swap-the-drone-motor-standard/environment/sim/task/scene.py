"""Scene module of the RoboDIY Exam task swap-the-drone-motor (long-running, hard).

One arm of a large camera drone is clamped in a fixture on an ESD bench; the motor at its end points upwards and its bearing
is worn. Swap the motor: undo the propeller nut, lift the propeller off, open the small clipped lid on the arm and pull the
motor's plug, undo two deep hex socket screws, take the worn motor (red ring) out of its seat and put the new one (green
ring) in, then close everything again in the reverse order.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. The arm's frame: origin
on the motor's axis, +x along the arm away from the robot, turned by arm.yaw_deg. Everything a tool or a part can touch is a
real PhysX collider; the drone's body, the brake pin and the bay around the bench are visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/), switched only by the runtime hook (extra_state) from measured states:
  * Nut (the thread of uncap-the-sample-tube): an invisible, collision-free thread link of a fixed-base articulation on a
    revolute joint with a Coulomb friction torque and a one-sided stop at the seat; the nut, a free rigid body, is held to it by
    a fixed coupling joint (NutCouple). Loosened 540 deg the coupling is switched off; when the nut stands on the hub of a seated
    propeller again a new one is made (the thread catches). Hidden: the thread hand, the torque;
  * PropFit: a breakable D6 joint world -> propeller that resists only lifting (hidden force);
  * Lid: the lid's hinge, a revolute joint of a fixed-base articulation with a friction drive: its torque cap is the hidden clip
    force x its lever while the lid is clipped shut, small otherwise;
  * PlugHold*: the socket's latch (unplug-the-network-cable): a D6 joint world -> plug that resists only pull-out, its break
    force the hidden grip while the plug's tab is pressed (>= 3 N), 1e4 N otherwise; made again when the plug is pushed home with
    its tab free (the click). PlugFit: friction along the last millimetres of the way in (hidden force);
  * Screw0, Screw1: links of fixed-base articulations, a revolute joint with a Coulomb friction torque and a one-sided stop at the
    seat (hidden: each thread hand, the torque);
  * MotorClamp*: a fixed joint world -> motor (the arm's split clamp): switched off while both screws are loosened a full turn and
    the plug is out, made again when a motor stands in the seat and both screws are back within 30 deg of their seat;
  * Magnets: a breakable D6 joint world -> worn motor that resists only lifting (hidden force).
Measured, not simulated: the load of the robot and its tools on a motor's bell and shaft and on the propeller's blades.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "swap-the-drone-motor"
TITLE = "Drone motor swap: propeller, plug, screws and new motor"
GOAL = ("Swap the drone's worn motor for the new one: propeller nut and propeller off, the motor's plug out, both deep screws "
        "undone, the worn motor into the scrap bin, the new motor into its seat, then close everything again.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 97000
FOOTER = ("Tool change and 3D print = assumed black-box service · nut, propeller fit, lid clip, plug latch, screws, motor clamp and "
          "magnets = declared joints (hands, torques and forces hidden)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: every thread hand, the torques, the release forces of propeller, lid, plug and motor."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.22, -0.72, 1.42), (0.47, 0.02, 0.83), 30.0)
PIP_OFF = (0.12, -0.15, 0.13)
PIP_FOCAL = 45.0
M = ROOT + "/Mech"
PARTS = {"nut": ROOT + "/Nut", "propeller": ROOT + "/Propeller", "plug": ROOT + "/Plug", "worn_motor": ROOT + "/WornMotor", "new_motor": ROOT + "/NewMotor"}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [M + "/"]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# ---- the arm (its frame: the motor's axis, z = 0 at the arm's top face)
ZA = BT + 0.066                               # the arm's top
HEAD, BOOM = (-0.036, 0.036, 0.040), (0.036, 0.150, 0.024)   # x from, x to, half width
SEAT_D, SEAT_R = 0.012, 0.0185                # the motor's seat: depth, radius (2.5 mm of room round the motor)
REG_H, REG_R, REG_FLAT, REG_CH = 0.0020, 0.01505, 0.01325, 0.0009   # the D-shaped register at its bottom, 0.25 mm wider than the motor's foot
# ---- the motors (origin: the middle of the underside)
BASE_R, BASE_FLAT, BASE_H = 0.016, 0.014, 0.008                  # the firm base ring, its flat at local +x
FOOT_R, FOOT_FLAT, FOOT_H = 0.0148, 0.0130, 0.0046               # its narrower foot: the ring overhangs it by 1.2 mm
BELL_R, BELL_Z = 0.0155, (0.0082, 0.0240)     # the bell: magnets and thin walls
COLLAR_R, COLLAR_Z = 0.005, 0.0280            # the shoulder the propeller stands on, 4 mm above the bell
SHAFT_R, SHAFT_FLAT, SHAFT_Z = 0.0030, 0.0022, 0.0368   # the D part ends just under the hub's top
THREAD_R, SHAFT_END = 0.0021, 0.0470
MOTOR_MASS, MOTOR_I = 0.15, (6e-5, 6e-5, 6e-5)
MU_BELL = 0.15
# ---- the propeller (origin: the middle of the hub's underside; blades along local +-x, the bore's flat at the angle bore_deg)
HUB_R, HUB_H, PROP_R = 0.012, 0.009, 0.095
BORE_R, BORE_FLAT = 0.0033, 0.00245
BLADE_Z, BLADE_T, BLADE_C, BLADE_X0 = 0.0045, 0.0020, (0.0180, 0.0100), 0.0075      # height of the blades' middle, thickness, chord at root and tip, the root inside the hub
PROP_MASS, PROP_I, MU_HUB = 0.040, (1.0e-5, 6.0e-5, 6.5e-5), 0.10
BLADE_FROM = 0.0130                           # a robot contact further out than this loads a blade
# ---- the nut (origin: the middle of its underside)
NUT_AF, NUT_H, NUT_HOLE = 0.010, 0.006, 0.0029
NUT_MASS, NUT_I, NUT_GAP = 0.030, 1e-4, 0.0002                   # heavier than a real one, for the solver
NUT_FREE_DEG, NUT_CATCH_DEG = 540.0, 30.0
LOOSE_DEG, TIGHT_DEG = 360.0, 30.0
# ---- the screws: hex socket heads at the bottom of deep wells beside the motor
WELL_Y, WELL_R, WELL_D = 0.0285, 0.0055, 0.030
HEAD_R, HEAD_H, HEX_AF, HEX_D = 0.0050, 0.0070, 0.0060, 0.0050
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
# ---- the lid and the plug's bay
BAY = (0.0510, 0.0810, 0.0145, 0.0180)        # x from, x to, half width, depth
LID_X, LID_HY, LID_T = (0.0503, 0.0817), 0.0170, 0.0020            # flush in a shallow recess of the arm's top
HINGE_X, LID_MAX = 0.0817, 108.0
SLOT_X, SLOT_Y, SLOT_W = (0.0540, 0.0630), 0.0090, 0.0025          # two slots in the lid: x range, middle |y|, width
CLIP_FREE_DEG, CLIP_SHUT_DEG = 3.0, 0.8
HINGE_NM, SNAP_NM = 0.010, 0.10               # friction of the loose hinge; of the clip on the way shut
PLUG_X = 0.0660                               # the plug's axis
SOCK, SOCK_CAV = (0.0135, 0.0110, 0.0070), (0.0086, 0.0066, 0.0065)   # the socket: x, y, height; its cavity: x, y, deep
NOSE, PHEAD = (0.0080, 0.0060, 0.0070), (0.0100, 0.0100, 0.0060)      # the plug: nose and head (x, y, height)
PLUG_MASS, PLUG_I, MU_PLUG = 0.030, 5e-6, 0.80
PRESS_N, LOCK_N, PLUG_CLICK, PLUG_LOOSE, PLUG_CLEAR = 3.0, 1.0e4, 0.0005, 0.0015, 0.010
CAPS_R, CAPS_Y, CAPS_X = 0.0025, 0.0110, (0.0005, 0.0060, 0.0115)      # three red capacitors, 3.5 mm beside the plug's head
CAPS_TOP = 0.0050                             # their top below the arm's top
# ---- beside the arm
DISH = {"inner": 0.100, "wall": 0.003, "h": 0.009, "floor": 0.002}
MAT = (0.215, 0.215, 0.003)
STAND = (0.060, 0.060, 0.004)
BIN = {"inner": (0.120, 0.090), "wall_h": 0.040, "wall_t": 0.003, "floor_t": 0.003}
REST, REST_CAV = (0.040, 0.030, 0.016), (0.0092, 0.0072, 0.0068)
LIMITS = {"bell_N": 40.0, "blade_N": 5.0, "capacitor_N": 5.0, "arm_N": 150.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: float(rng.uniform(a, b))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    ax, ay, yaw = 0.50 + j(.012), 0.02 + j(.012), j(8.0)
    W = lambda x, y: r5([ax + _rot(yaw, x, y)[0], ay + _rot(yaw, x, y)[1]])   # noqa: E731
    prop_deg = u(-55.0, 55.0)                                          # the blades' direction in the world
    worn_flat = u(0.0, 360.0)                                          # the worn motor's shaft flat from its base's flat
    nut_yaw, hexes = u(0.0, 60.0), [u(0.0, 60.0), u(0.0, 60.0)]
    # the new motor's yaw; its shaft's flat is drawn so that the propeller ends within +-55 deg of the arm's
    turn = u(25.0, 125.0) if rng.random() < 0.6 else u(-85.0, -25.0)
    bore = worn_flat + yaw - prop_deg                                  # the bore's flat from the blades' local +x
    new_flat = bore + u(-55.0, 55.0)
    dish, mat = r5([0.34 + j(.010), -0.30 + j(.010)]), r5([0.44 + j(.010), 0.32 + j(.010)])
    stand, binc = r5([0.47 + j(.006), -0.26 + j(.010)]), r5([0.61 + j(.008), -0.25 + j(.010)])
    rest, rest_yaw = r5([0.36 + j(.008), -0.13 + j(.008)]), j(20.0)
    # hidden from here on
    nut_hand = "left" if rng.random() < 0.5 else "right"
    nut_t, screw_t = u(0.60, 0.90), u(0.35, 0.60)
    odd = int(rng.integers(0, 3)); hands = ["left" if k == odd else "right" for k in range(2)]      # at most one is left-hand
    prop_n, clip_n, plug_n, fit_n, mag_n = u(20.0, 35.0), u(5.0, 10.0), u(6.0, 12.0), u(4.0, 8.0), u(12.0, 25.0)
    zs = ZA - SEAT_D; zp = ZA - BAY[3] + 0.0005
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008], "clear_top_z": round(zs + SHAFT_END + 0.03, 5),
        "arm": {"axis_xy": r5([ax, ay]), "yaw_deg": round(yaw, 3), "top_z": round(ZA, 5), "seat_z": round(zs, 5), "seat_r": SEAT_R},
        "motor": {"base_r": BASE_R, "base_h": BASE_H, "bell_r": BELL_R, "collar_z": COLLAR_Z, "shaft_end": SHAFT_END, "mass": MOTOR_MASS,
                  "worn_shaft_flat_deg": round(worn_flat, 3), "new_shaft_flat_deg": round(new_flat % 360.0, 3), "magnet_N": round(mag_n, 3)},
        "stand": {"center_xy": stand, "top_z": round(BT + STAND[2], 5), "motor_yaw_deg": round(yaw + turn, 3)},
        "propeller": {"yaw_deg": round(prop_deg, 3), "bore_flat_deg": round(bore % 360.0, 3), "hub_r": HUB_R, "hub_h": HUB_H, "tip_r": PROP_R, "mass": PROP_MASS,
                      "release_N": round(prop_n, 3)},
        "nut": {"af": NUT_AF, "h": NUT_H, "yaw_deg": round(nut_yaw, 3), "thread_hand": nut_hand, "friction_torque_Nm": round(nut_t, 4), "free_deg": NUT_FREE_DEG, "tight_deg": TIGHT_DEG},
        "screws": {"xy": [W(0.0, WELL_Y), W(0.0, -WELL_Y)], "head_top_z": round(ZA - WELL_D, 5), "well_r": WELL_R, "hex_yaw_deg": [round(v, 3) for v in hexes],
                   "af": HEX_AF, "socket_depth": HEX_D, "thread_hand": hands, "friction_torque_Nm": round(screw_t, 4), "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "lid": {"hinge_xy": W(HINGE_X, 0.0), "top_z": round(ZA, 5), "clip_N": round(clip_n, 3), "clip_torque_Nm": round(clip_n * (HINGE_X - LID_X[0]), 5)},
        "plug": {"seat_xyz": [*W(PLUG_X, 0.0), round(zp, 5)], "yaw_deg": round(yaw, 3), "grip_N": round(plug_n, 3), "push_in_N": round(fit_n, 3)},
        "rest": {"center_xy": rest, "yaw_deg": round(rest_yaw, 3), "top_z": round(BT + REST[2], 5), "floor_z": round(BT + REST[2] - REST_CAV[2], 5)},
        "dish": {"center_xy": dish, "inner": DISH["inner"], "floor_z": round(BT + DISH["floor"], 5), "rim_z": round(BT + DISH["h"], 5)},
        "mat": {"center_xy": mat, "size": list(MAT[:2]), "top_z": round(BT + MAT[2], 5)},
        "bin": {"center_xy": binc, "inner": list(BIN["inner"]), "floor_z": round(BT + BIN["floor_t"], 5), "rim_z": round(BT + BIN["floor_t"] + BIN["wall_h"], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "limits": dict(LIMITS),
        "hidden": ["nut.thread_hand", "nut.friction_torque_Nm", "screws.thread_hand", "screws.friction_torque_Nm", "propeller.release_N", "lid.clip_N", "plug.grip_N",
                   "plug.push_in_N", "motor.magnet_N"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    UsdGeom.Scope.Define(A.stage, M)
    for f in (add_arm, add_screws, add_motors, add_propeller, add_nut, add_lid, add_plug, add_beside):
        info[f.__name__[4:]] = f(A, spec)
    return info


# ----------------------------------------------------------------------------------------------------- small helpers
def _solid(A, path, lo, hi, mat, pm, bevel=.0004, offset=.0003):
    """A box from corner lo to corner hi: visual + collider (static, or a body's)."""
    c, sz = [(a + b) / 2 for a, b in zip(lo, hi)], [b - a for a, b in zip(lo, hi)]
    A.box(path, c, sz, mat, bevel)
    return A.collider_box(path + "_col", c, sz, pm, offset)


def _hull(A, path, pts, mat=None, pm=None, offset=.0002, k=100.0):
    """A convex hull: visual (mat), collider (pm) or both. Authored k times larger and scaled back: the hull cooking drops
    features below about 0.7 mesh millimetres (measured on the pump task's shoes), and these parts have many."""
    h = A.hull(path, k * np.asarray(pts, float), mat)
    UsdGeom.XformCommonAPI(UsdGeom.Xformable(h)).SetScale(Gf.Vec3f(1 / k, 1 / k, 1 / k))
    if pm is not None:
        A.make_collider(h, pm, offset)
    if mat is None:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _rise(poly, z0, z1):
    return [[x, y, z] for x, y in poly for z in (z0, z1)]


def _poly(r, n, a0=0.0):
    return [[r * math.cos(2 * math.pi * k / n + a0), r * math.sin(2 * math.pi * k / n + a0)] for k in range(n)]


def _dpoly(r, flat, n):
    """A circle of radius r cut by a flat at x = flat."""
    a = math.acos(flat / r)
    return [[r * math.cos(t), r * math.sin(t)] for t in np.linspace(a, 2 * math.pi - a, n)]


def _turn(poly, deg):
    return [list(_rot(deg, x, y)) for x, y in poly]


def _arc(r0, r1, a0, a1, n=1):
    """The outline of an annulus sector (radians); the inner chord clears r0."""
    ri = r0 / math.cos((a1 - a0) / 2)
    return [[ri * math.cos(a), ri * math.sin(a)] for a in (a0, a1)] + [[r1 * math.cos(a), r1 * math.sin(a)] for a in np.linspace(a0, a1, n + 1)]


def _plate(A, path, hole, rect, z0, z1, mat, pm, n=32):
    """A block rect = (x0, x1, y0, y1), z0..z1, with a round through hole (cx, cy, r): n convex sectors out to its outline."""
    cx, cy, r = hole; x0, x1, y0, y1 = rect

    def out(a):
        c, s = math.cos(a), math.sin(a)
        t = min(((x1 if c > 0 else x0) - cx) / c if abs(c) > 1e-9 else 1e9, ((y1 if s > 0 else y0) - cy) / s if abs(s) > 1e-9 else 1e9)
        return [t * c, t * s]
    corners = [(math.atan2(y - cy, x - cx) % (2 * math.pi), [x - cx, y - cy]) for x in (x0, x1) for y in (y0, y1)]
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n; ri = r / math.cos(math.pi / n)
        poly = [[ri * math.cos(a), ri * math.sin(a)] for a in (a0, a1)] + [out(a0), out(a1)] + [p for a, p in corners if a0 < a < a1]
        _hull(A, path + f"/S{k:02d}", _rise([[cx + x, cy + y] for x, y in poly], z0, z1), mat, pm)


def _frame(A, path, outer, inner, z0, z1, mat, pm, ch=0.0):
    """Four bars round a rectangular opening: outer and inner = (x0, x1, y0, y1); ch: a 45 deg chamfer round the opening's mouth."""
    (a0, a1, b0, b1), (c0, c1, d0, d1) = outer, inner; cols = []
    for n, lo, hi, ax, face, sg in (("Xn", (a0, b0), (c0, b1), 0, c0, -1), ("Xp", (c1, b0), (a1, b1), 0, c1, 1),
                                    ("Yn", (c0, b0), (c1, d0), 1, d0, -1), ("Yp", (c0, d1), (c1, b1), 1, d1, 1)):
        if not ch:
            cols.append(_solid(A, path + n, (*lo, z0), (*hi, z1), mat, pm, .0001)); continue
        pts = []
        for x in (lo[0], hi[0]):
            for y in (lo[1], hi[1]):
                q = [x, y]; at = abs(q[ax] - face) < 1e-9
                pts += [[x, y, z0], [x, y, z1 - ch if at else z1]]
                if at:
                    q[ax] += sg * ch; pts.append([*q, z1])
        cols.append(_hull(A, path + n, pts, mat, pm))
    return cols


def _tube(A, path, r0, r1, z0, z1, mat, n=64):
    """Visual tube with its two annular ends."""
    pts, faces = [], []
    P = lambda r, a, z: [r * math.cos(a), r * math.sin(a), z]   # noqa: E731
    for k in range(n):
        a, b = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for q in ([P(r1, a, z0), P(r1, b, z0), P(r1, b, z1), P(r1, a, z1)], [P(r0, b, z0), P(r0, a, z0), P(r0, a, z1), P(r0, b, z1)],
                  [P(r0, a, z1), P(r1, a, z1), P(r1, b, z1), P(r0, b, z1)], [P(r0, b, z0), P(r1, b, z0), P(r1, a, z0), P(r0, a, z0)]):
            i = len(pts); pts += q; faces.append([i, i + 1, i + 2, i + 3])
    return A.mesh(path, pts, faces, mat)


def _qz(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(float(math.cos(a)), 0.0, 0.0, float(math.sin(a)))


def _quat(q):
    return q if isinstance(q, Gf.Quatf) else Gf.Quatf(*[float(v) for v in q])


def _frames(j, p0, q0=(1, 0, 0, 0), p1=(0, 0, 0), q1=(1, 0, 0, 0)):
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, p0))); j.CreateLocalRot0Attr().Set(_quat(q0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(*map(float, p1))); j.CreateLocalRot1Attr().Set(_quat(q1))


def _inertia(prim, i, com=None):
    m = UsdPhysics.MassAPI(prim); m.CreateDiagonalInertiaAttr(Gf.Vec3f(*(i if isinstance(i, tuple) else (i, i, i))))
    if com is not None:
        m.CreateCenterOfMassAttr(Gf.Vec3f(*com))


def _body(A, path, xyz, yaw, mass, i, com=None):
    p = S.rigid(A, path, xyz, yaw, mass); _inertia(p, i, com)
    PhysxSchema.PhysxRigidBodyAPI(p).CreateEnableSpeculativeCCDAttr(True)
    return p


def _fixed_base(A, path, pos, yaw=0.0):
    """A fixed-base articulation's root and its base link at pos; returns the base's path."""
    root = UsdGeom.Xform.Define(A.stage, path).GetPrim(); UsdPhysics.ArticulationRootAPI.Apply(root)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", pos, yaw).GetPrim(); UsdPhysics.RigidBodyAPI.Apply(base)
    UsdPhysics.MassAPI.Apply(base).CreateMassAttr(0.5); _inertia(base, 1e-4)
    fj = UsdPhysics.FixedJoint.Define(A.stage, path + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([path + "/Base"]); _frames(fj, pos, _qz(yaw))
    return path + "/Base"


def _hinge(A, path, base, link, axis, p0, q0, lo, hi, damping, torque):
    """A revolute joint with Coulomb friction: a velocity-0 drive saturated at the friction torque; hard stops lo, hi (deg)."""
    j = UsdPhysics.RevoluteJoint.Define(A.stage, path); j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link])
    j.CreateAxisAttr(axis); _frames(j, p0, q0); j.CreateCollisionEnabledAttr(False)
    j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular"); d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0)
    d.CreateDampingAttr(float(damping)); d.CreateMaxForceAttr(float(torque)); d.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)


def _d6(stage, path, body, pos, rot, locked=(), limits=None, brk=None, enabled=True):
    """A D6 joint world -> body at the world pose (pos, rot): locked axes, limited axes {axis: (low, high)}, break force."""
    j = UsdPhysics.Joint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)]); p = j.GetPrim()
    for ax, (lo, hi) in {**{a: (1.0, -1.0) for a in locked}, **(limits or {})}.items():          # low > high: locked
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(float(lo)); la.CreateHighAttr(float(hi))
    PhysxSchema.PhysxJointAPI.Apply(p); _frames(j, pos, rot)
    if brk is not None:
        j.CreateBreakForceAttr(float(brk)); j.CreateBreakTorqueAttr(1.0e7)
    j.CreateCollisionEnabledAttr(True); j.CreateJointEnabledAttr(enabled)
    return j


def _fixed(stage, path, body, pos, quat, body0=None):
    """A fixed joint world -> body (or body0 -> body, pos and quat then in body0's frame)."""
    j = UsdPhysics.FixedJoint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)])
    if body0:
        j.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
    _frames(j, pos, quat); j.CreateCollisionEnabledAttr(True); j.CreateExcludeFromArticulationAttr(True); j.CreateJointEnabledAttr(True)
    return j


def _no_collide(prim, targets):
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets([t.GetPath() if hasattr(t, "GetPath") else Sdf.Path(t) for t in targets])


# --------------------------------------------------------------------------------------------- the arm in its fixture
def add_arm(A, spec):
    """The arm (static): its head with the motor's seat (a D-shaped register at the bottom) and the two screw wells, the boom with
    the plug's bay; the fixture under it. The rest of the drone (visual) lies beyond the boom."""
    a = spec["arm"]; P = ROOT + "/Arm"; A.xform(P, (*a["axis_xy"], ZA), a["yaw_deg"]); base = BT - ZA
    carbon = A.mat("ArmCarbon", (.12, .125, .135), .42, .25); alu = A.mat("SeatAlu", (.62, .64, .67), .32, .85); dark = A.mat("BayDark", (.05, .05, .055), .7)
    fix = A.mat("FixtureBlue", (.10, .24, .46), .45, .3); pm = A.pmat("arm", .30, .25); x0, x1, hy = HEAD; b0, b1, by = BOOM
    zw = -WELL_D - HEAD_H - 0.0015; ys = 0.0215; bx0, bx1, bhy, bd = BAY; foot = base + 0.018
    _solid(A, P + "/FixtureHead", (x0 + .004, -hy + .004, base), (x1 - .004, hy - .004, foot), fix, pm, .002)
    _solid(A, P + "/FixtureBoom", (b0 + .055, -by - .008, base), (b1 + .010, by + .008, foot), fix, pm, .002)
    _solid(A, P + "/HeadLow", (x0, -hy, foot), (x1, hy, zw), carbon, pm, .001)
    _solid(A, P + "/HeadMid", (x0, -ys, zw), (x1, ys, -SEAT_D), carbon, pm, .0002)
    _plate(A, P + "/Seat", (0, 0, SEAT_R), (x0, x1, -ys, ys), -SEAT_D, 0.0, carbon, pm, 36)
    for s, n in ((1, "p"), (-1, "n")):
        _plate(A, P + "/Well" + n, (0, s * WELL_Y, WELL_R), (x0, x1, min(s * ys, s * hy), max(s * ys, s * hy)), zw, 0.0, carbon, pm, 20)
        _tube(A, P + "/WellRim" + n, WELL_R, WELL_R + 0.0012, -0.0005, 0.0002, alu); g = P + "/WellRim" + n
        UsdGeom.XformCommonAPI(A.stage.GetPrimAtPath(g)).SetTranslate(Gf.Vec3d(0, s * WELL_Y, 0))
    # the register: a ring that leaves a D-shaped opening, its mouth chamfered
    z0, z1 = -SEAT_D, -SEAT_D + REG_H; n = 30; fa = math.acos(REG_FLAT / REG_R)
    for k in range(n):
        t0, t1 = fa + (2 * math.pi - 2 * fa) * k / n, fa + (2 * math.pi - 2 * fa) * (k + 1) / n
        lo, hi = _arc(REG_R, SEAT_R + .0005, t0, t1), _arc(REG_R + REG_CH, SEAT_R + .0005, t0, t1)
        _hull(A, P + f"/Register{k:02d}", _rise(lo, z0, z1 - REG_CH) + [[x, y, z1] for x, y in hi], alu, pm)
    w = SEAT_R * math.sin(fa) + .0005; xo = SEAT_R + .0005
    _hull(A, P + "/RegisterFlat", [[x, y, z] for y in (-w, w) for x, z in ((REG_FLAT, z0), (REG_FLAT, z1 - REG_CH), (REG_FLAT + REG_CH, z1), (xo, z0), (xo, z1))], alu, pm)
    A.prism(P + "/SeatFloor", (0, 0, -SEAT_D + .00005), REG_R, .0001, alu, 48)
    white = A.mat("PaintWhite", (.93, .93, .90), .6); A.box(P + "/FlatMark", (0.0240, 0, .0001), (0.0100, 0.0020, 0.0002), white, .00005)
    # the boom with the plug's bay and the lid's recess
    cols = [_solid(A, P + "/BoomLow", (b0, -by, foot), (b1, by, -bd), carbon, pm, .0005)]
    cols += _frame(A, P + "/BoomMid", (b0, b1, -by, by), (bx0, bx1, -bhy, bhy), -bd, -LID_T - .0002, carbon, pm)
    g = 0.0004; cols += _frame(A, P + "/BoomTop", (b0, b1, -by, by), (LID_X[0] - g, LID_X[1] + g, -LID_HY - g, LID_HY + g), -LID_T - .0002, 0.0, carbon, pm)
    A.box(P + "/BayFloor", ((bx0 + bx1) / 2, 0, -bd + .0001), (bx1 - bx0, 2 * bhy, .0002), A.mat("PCBGreen", (.06, .30, .16), .5), .00005)
    sx, sy, sh = SOCK; cx, cy, cd = SOCK_CAV; ivory = A.mat("SocketIvory", (.80, .76, .64), .5)
    _solid(A, P + "/SocketBase", (PLUG_X - cx / 2, -cy / 2, -bd), (PLUG_X + cx / 2, cy / 2, -bd + sh - cd), dark, pm, .0001)
    _frame(A, P + "/Socket", (PLUG_X - sx / 2, PLUG_X + sx / 2, -sy / 2, sy / 2), (PLUG_X - cx / 2, PLUG_X + cx / 2, -cy / 2, cy / 2), -bd, -bd + sh, ivory, pm, .0010)
    red = A.mat("CapacitorRed", (.75, .05, .04), .35); pc = A.pmat("capacitor", .3, .25)
    for k, dx in enumerate(CAPS_X):
        _hull(A, P + f"/Capacitor{k}", _rise([[PLUG_X + dx + x, -CAPS_Y + y] for x, y in _poly(CAPS_R, 16)], -bd, -CAPS_TOP), red, pc)
        A.prism(P + f"/CapacitorTop{k}", (PLUG_X + dx, -CAPS_Y, -CAPS_TOP + .0001), CAPS_R - .0005, .0002, alu, 20)
    # the rest of the drone (visual): the boom's tube, the body, a landing leg
    D = ROOT + "/Drone"; A.xform(D, (*a["axis_xy"], ZA), a["yaw_deg"])
    A.prism(D + "/Tube", ((b1 + 0.24) / 2, 0, -0.020), 0.015, 0.24 - b1, carbon, 24, axis="X")
    A.prism(D + "/Clamp", (b1 + 0.004, 0, -0.020), 0.020, 0.012, alu, 24, axis="X")
    body = A.mat("DroneBody", (.78, .79, .80), .35, .1); A.prism(D + "/Body", (0.310, 0, -0.022), 0.082, 0.060, body, 8); A.prism(D + "/Dome", (0.310, 0, 0.018), 0.070, 0.020, dark, 32, r_top=0.045)
    A.prism(D + "/Foot", (0.310, 0, base + .007), 0.050, 0.014, fix, 24)
    A.lidless = cols                                                    # the lid does not collide with the recess it lies in
    return P


def add_screws(A, spec):
    """Two captive socket head screws at the bottom of the wells: each the link of a fixed-base articulation (valve-service's
    screws); the head is a ring of six pieces round a hex socket (flats perpendicular to its local x) on a floor."""
    sc = spec["screws"]; steel = A.mat("ScrewBlack", (.20, .20, .22), .3, .9); pm = A.pmat("screw_steel", .35, .30); zt = sc["head_top_z"]
    for k, (sx, sy) in enumerate(sc["xy"]):
        PM = M + f"/Screw{k}"; PL = PM + "/Head"; hy = sc["hex_yaw_deg"][k]
        base = _fixed_base(A, PM, (sx, sy, zt - HEAD_H - .001))
        _body(A, PL, (sx, sy, zt), hy, SCREW_MASS, SCREW_INERTIA)
        rc = HEX_AF / math.sqrt(3.0); ch = 0.0004
        for i in range(6):
            t0, t1 = math.radians(60 * i - 30), math.radians(60 * i + 30)
            inn = [[rc * math.cos(t), rc * math.sin(t)] for t in (t0, t1)]; out = [[HEAD_R * math.cos(t), HEAD_R * math.sin(t)] for t in np.linspace(t0, t1, 5)]
            up = [[(rc + ch) * math.cos(t), (rc + ch) * math.sin(t)] for t in (t0, t1)]
            _hull(A, PL + f"/Wall{i}", _rise(inn, -HEAD_H, -ch) + [[x, y, 0.0] for x, y in up] + _rise(out, -HEAD_H, 0.0), steel, pm)
        _hull(A, PL + "/Floor", _rise(_poly(HEAD_R - .0002, 24), -HEAD_H, -HEX_D), A.mat("SocketDark", (.03, .03, .03), .7), pm)
        lo, hi = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)          # seated: no turning the tightening way
        _hinge(A, PM + "/Thread", base, PL, "Z", (0, 0, HEAD_H + .001), _qz(hy), lo, hi, 20.0, sc["friction_torque_Nm"])
    return M + "/Screw*"


# ------------------------------------------------------------------------------------------ motors, propeller and nut
def _motor(A, path, xyz, yaw, shaft_flat, ring, worn):
    """A motor as one rigid body (a brake keeps its bell from turning): the base ring with its flat at local +x, the bell, the
    shoulder, the D-shaped shaft and its threaded end. Colliders named Base (firm) or Bell / Shaft (load limited)."""
    _body(A, path, xyz, yaw, MOTOR_MASS, MOTOR_I, (0, 0, 0.013))
    alu = A.mat("MotorWorn" if worn else "MotorNew", (.40, .37, .33) if worn else (.70, .72, .75), .5 if worn else .25, .85); black = A.mat("BellBlack", (.07, .07, .075), .35, .5)
    copper = A.mat("CoilCopper", (.65, .32, .12), .35, .8); steel = A.mat("ShaftGround", (.72, .73, .75), .22, .95); white = A.mat("PaintWhite", (.93, .93, .90), .6)
    pb, pm = A.pmat("motor_base", .50, .45), A.pmat("motor_bell", MU_BELL, MU_BELL - .03, "min")
    c = 0.0006; foot = _dpoly(FOOT_R, FOOT_FLAT, 18); low = [[x * (1 - c / FOOT_R), y * (1 - c / FOOT_R)] for x, y in foot]
    _hull(A, path + "/BaseFoot", [[x, y, 0.0] for x, y in low] + _rise(foot, c, FOOT_H + .0002), alu, pb)
    _hull(A, path + "/BaseRing", _rise(_dpoly(BASE_R, BASE_FLAT, 28), FOOT_H, BASE_H), alu)
    # its collider goes on up inside the bell: with a flat top 3.4 mm above its underside a prong pressed 0.2 mm into its side was often pushed out over
    # that top, and prong and toe then jammed the ring with 800 N (18 of 20 grips; so 0 of 20)
    _hull(A, path + "/BaseRingCol", _rise(_dpoly(BASE_R, BASE_FLAT, 28), FOOT_H, BASE_H) + [[x, y, BELL_Z[1] - .001] for x, y in _poly(.003, 6)], None, pb)
    _hull(A, path + "/BellCol", _rise(_poly(BELL_R, 28), *BELL_Z), None, pm)
    A.prism(path + "/Coils", (0, 0, BASE_H + .0012), BELL_R - .002, .0024, copper, 24); b0 = BASE_H + .0022
    A.prism(path + "/Bell", (0, 0, (b0 + BELL_Z[1]) / 2), BELL_R, BELL_Z[1] - b0, black, 48)
    A.prism(path + "/Ring", (0, 0, 0.0195), BELL_R + .0002, .0050, ring, 48); A.prism(path + "/RingTop", (0, 0, BELL_Z[1] + .0001), BELL_R - .003, .0002, ring, 48)
    A.box(path + "/FlatMark", (0.0105, 0, BELL_Z[1] + .0003), (0.0080, 0.0018, .0002), white, .00005)
    A.box(path + "/FlatMarkBase", (BASE_FLAT + .0001, 0, (FOOT_H + BASE_H) / 2), (.0002, 0.0018, BASE_H - FOOT_H - .0004), white, .00005)
    blue = A.mat("DotBlue", (.05, .20, .85), .5); bx, by = _rot(shaft_flat, .0095, 0.0); A.prism(path + "/ShaftDot", (bx, by, BELL_Z[1] + .0004), .0012, .0003, blue, 16)
    _hull(A, path + "/ShaftCollar", _rise(_poly(COLLAR_R, 24), BELL_Z[1], COLLAR_Z), steel, pm)
    d = _turn(_dpoly(SHAFT_R, SHAFT_FLAT, 16), shaft_flat); top = [[.78 * x, .78 * y] for x, y in d]
    _hull(A, path + "/ShaftD", _rise(d, COLLAR_Z - .001, SHAFT_Z - .0008) + [[x, y, SHAFT_Z] for x, y in top], steel, pm)
    _hull(A, path + "/ShaftEnd", _rise(_poly(THREAD_R, 14), SHAFT_Z - .001, SHAFT_END - .0008) + [[x, y, SHAFT_END] for x, y in _poly(THREAD_R - .0008, 14)], A.mat("ThreadDark", (.35, .35, .37), .4, .9), pm)


def add_motors(A, spec):
    a, s, m = spec["arm"], spec["stand"], spec["motor"]
    _motor(A, PARTS["worn_motor"], (*a["axis_xy"], a["seat_z"] + .0001), a["yaw_deg"], m["worn_shaft_flat_deg"], A.mat("RingRed", (.75, .05, .04), .45), True)
    _motor(A, PARTS["new_motor"], (*s["center_xy"], s["top_z"] + .0001), s["motor_yaw_deg"], m["new_shaft_flat_deg"], A.mat("RingGreen", (.08, .58, .16), .45), False)
    return [PARTS["worn_motor"], PARTS["new_motor"]]


def add_propeller(A, spec):
    """The propeller, one rigid body: a smooth hub with a D-shaped bore, two thin blades (one hull each; their twist is visual)."""
    p = spec["propeller"]; a = spec["arm"]; P = PARTS["propeller"]; z = a["seat_z"] + COLLAR_Z + .0001
    _body(A, P, (*a["axis_xy"], z), p["yaw_deg"], PROP_MASS, PROP_I, (0, 0, BLADE_Z))
    hub, blade = A.mat("HubGrey", (.30, .31, .33), .2, .3), A.mat("BladeWhite", (.85, .86, .86), .35); ph, pb = A.pmat("hub_gloss", MU_HUB, MU_HUB - .02, "min"), A.pmat("blade", .3, .25)
    n = 24
    for k in range(n):
        _hull(A, P + f"/Hub{k:02d}", _rise(_arc(BORE_R, HUB_R, 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n), 0.0, HUB_H), hub, ph, .0001)
    _hull(A, P + "/BoreFlat", _rise(_turn([[BORE_FLAT, -.0022], [BORE_FLAT, .0022], [.0045, -.0022], [.0045, .0022]], p["bore_flat_deg"]), 0.0005, HUB_H - .0005), hub, ph, .0001)
    c0, c1 = BLADE_C; t = BLADE_T / 2
    for s, nm in ((1, "P"), (-1, "N")):
        _hull(A, P + "/Blade" + nm, [[s * x, y, BLADE_Z + dz] for x, c in ((BLADE_X0, c0), (PROP_R, c1)) for y in (-c / 2, c / 2) for dz in (-t, t)], None, pb)
        tw = lambda y, k: s * y * k   # noqa: E731
        _hull(A, P + "/BladeVis" + nm, [[s * x, y, BLADE_Z + tw(y, k) + dz] for x, c, k in ((BLADE_X0, c0, .0), (0.040, c0 - .001, .10), (PROP_R, c1, .05)) for y in (-c / 2, c / 2) for dz in (-t, t)], blade)
        A.box(P + "/Tip" + nm, (s * (PROP_R - .006), 0, BLADE_Z + t + .0004), (.010, c1 - .001, .0004), A.mat("TipOrange", (.95, .40, .05), .5), .0001)
    fx, fy = _rot(p["bore_flat_deg"], .0085, 0.0); A.prism(P + "/BoreMark", (fx, fy, HUB_H + .0001), .0012, .0003, A.mat("DotBlue", (.05, .20, .85), .5), 16)
    return P


def add_nut(A, spec):
    """The propeller nut (a free rigid body) and its thread: the link of a fixed-base articulation without any collider, to which a
    coupling joint holds the nut (uncap-the-sample-tube)."""
    n = spec["nut"]; a = spec["arm"]; P = PARTS["nut"]; z = a["seat_z"] + COLLAR_Z + HUB_H + NUT_GAP; xyz = (*a["axis_xy"], z); yaw = n["yaw_deg"]
    prim = _body(A, P, xyz, yaw, NUT_MASS, NUT_I, (0, 0, NUT_H / 2)); brass = A.mat("NutBrass", (.80, .62, .25), .3, .9); pm = A.pmat("nut", .40, .35)
    rc = NUT_AF / math.sqrt(3.0)
    for i in range(6):                                                  # corners at local 0, 60, ... deg: flats perpendicular to local y
        t0, t1 = math.radians(60 * i), math.radians(60 * (i + 1))
        _hull(A, P + f"/Side{i}", _rise([[r * math.cos(t), r * math.sin(t)] for t in (t0, t1) for r in (NUT_HOLE / math.cos(math.pi / 6), rc)], 0.0, NUT_H), brass, pm)
    base = _fixed_base(A, M + "/Nut", (*a["axis_xy"], z - .005)); link = M + "/Nut/Thread"
    _body(A, link, xyz, yaw, 0.03, NUT_I)
    lo, hi = (-0.3, 7200.0) if n["thread_hand"] == "right" else (-7200.0, 0.3)
    _hinge(A, M + "/Nut/Turn", base, link, "Z", (0, 0, .005), _qz(yaw), lo, hi, 20.0, n["friction_torque_Nm"])
    _no_collide(prim, [link])
    return P


# ------------------------------------------------------------------------------------------------- the lid and the plug
def add_lid(A, spec):
    """The lid over the plug's bay: a flush plate with two slots, the link of a fixed-base articulation hinged about the arm's y
    axis at its far edge (0 = shut); its friction drive is switched by the hook (clipped / on the way / loose)."""
    l = spec["lid"]; yaw = spec["arm"]["yaw_deg"]; PM = M + "/Lid"; L = PM + "/Plate"; pos = (*l["hinge_xy"], l["top_z"])
    base = _fixed_base(A, PM, pos, yaw); prim = _body(A, L, pos, yaw, 0.030, 1e-5, (-.015, 0, -.001))
    look = A.mat("LidGrey", (.50, .53, .56), .45, .2); pm = A.pmat("lid", .30, .25); f = LID_X[0] - HINGE_X; s0, s1 = SLOT_X[0] - HINGE_X, SLOT_X[1] - HINGE_X
    yi, yo = SLOT_Y - SLOT_W / 2, SLOT_Y + SLOT_W / 2
    for n, lo, hi in (("Front", (f, -LID_HY), (s0, LID_HY)), ("Back", (s1, -LID_HY), (0.0, LID_HY)), ("Mid", (s0, -yi), (s1, yi)),
                      ("SideN", (s0, -LID_HY), (s1, -yo)), ("SideP", (s0, yo), (s1, LID_HY))):
        _solid(A, f"{L}/{n}", (*lo, -LID_T), (*hi, 0.0), look, pm, .00005, .0002)
    A.box(L + "/Mark", (-.0075, 0, .00005), (.0060, .0160, .0001), A.mat("LabelBlue", (.05, .15, .70), .5), .00002)
    _hinge(A, PM + "/Hinge", base, L, "Y", (0, 0, 0), (1, 0, 0, 0), 0.0, LID_MAX, 5.0, l["clip_torque_Nm"])
    _no_collide(prim, A.lidless)
    return L


def add_plug(A, spec):
    """The motor's plug, a part of its own (its leads are not modelled): a nose, a wider head with ribs, the latch's tab on its
    local +y side."""
    p = spec["plug"]; P = PARTS["plug"]; _body(A, P, (p["seat_xyz"][0], p["seat_xyz"][1], p["seat_xyz"][2] + .0001), p["yaw_deg"], PLUG_MASS, PLUG_I, (0, 0, .006))
    blue = A.mat("PlugBlue", (.08, .25, .72), .5); pm = A.pmat("plug", MU_PLUG, MU_PLUG - .05); pn = A.pmat("plug_nose", .15, .12, "min")
    x, y, h = NOSE[0] / 2, NOSE[1] / 2, NOSE[2]; c = .0010
    _hull(A, P + "/Nose", [[sx * (x - d), sy * (y - d), z] for sx in (-1, 1) for sy in (-1, 1) for d, z in ((c, 0.0), (0.0, c), (0.0, h + .0002))], A.mat("PlugIvory", (.86, .83, .74), .5), pn)
    X, Y, H = PHEAD[0] / 2, PHEAD[1] / 2, PHEAD[2]; _solid(A, P + "/Head", (-X, -Y, h), (X, Y, h + H), blue, pm, .0003)
    A.box(P + "/Tab", (0, Y - .0008, h + H + .0002), (.0060, .0014, .0004), A.mat("TabWhite", (.93, .93, .90), .5), .0001)
    A.box(P + "/TabSide", (0, Y + .0001, h + H / 2), (.0060, .0002, H - .001), A.mat("TabWhite", (.93, .93, .90), .5), .00005)
    for k in range(4):
        A.prism(P + f"/Lead{k}", (-.0036 + .0024 * k, -.0012, h + H + .0004), .0008, .0008, A.mat(f"Lead{k}", ((.75, .05, .04), (.95, .75, .1), (.05, .05, .05), (.9, .9, .9))[k], .5), 12)
    return P


def add_beside(A, spec):
    """On the bench, all static: the parts dish, the propeller mat, the new motor's stand, the plug's rest, the scrap bin."""
    d = spec["dish"]; P = ROOT + "/Dish"; A.xform(P, (*d["center_xy"], BT)); blue = A.mat("DishBlue", (.10, .30, .62), .45); pm = A.pmat("dish", .5, .4)
    i, w, h = DISH["inner"] / 2, DISH["wall"], DISH["h"]
    _solid(A, P + "/Floor", (-i - w, -i - w, 0), (i + w, i + w, DISH["floor"]), blue, pm); _frame(A, P + "/Wall", (-i - w, i + w, -i - w, i + w), (-i, i, -i, i), DISH["floor"], h, blue, pm)
    m = spec["mat"]; X, Y, T = MAT; P = ROOT + "/PropMat"; A.xform(P, (*m["center_xy"], BT))
    _solid(A, P + "/Rubber", (-X / 2, -Y / 2, 0), (X / 2, Y / 2, T), A.mat("MatGrey", (.40, .41, .42), .9), A.pmat("mat_rubber", .7, .6))
    s = spec["stand"]; X, Y, T = STAND; P = ROOT + "/Stand"; A.xform(P, (*s["center_xy"], BT))
    _solid(A, P + "/Plate", (-X / 2, -Y / 2, 0), (X / 2, Y / 2, T), A.mat("StandWhite", (.86, .87, .88), .5), A.pmat("stand", .5, .4))
    r = spec["rest"]; X, Y, H = REST; cx, cy, cd = REST_CAV; P = ROOT + "/ConnectorRest"; A.xform(P, (*r["center_xy"], BT), r["yaw_deg"]); g = A.mat("RestGreen", (.12, .42, .30), .6); pr = A.pmat("rest", .2, .15)
    _solid(A, P + "/Low", (-X / 2, -Y / 2, 0), (X / 2, Y / 2, H - cd), g, pr, .0001)
    _frame(A, P + "/Top", (-X / 2, X / 2, -Y / 2, Y / 2), (-cx / 2, cx / 2, -cy / 2, cy / 2), H - cd, H, g, pr, .0010)
    b = spec["bin"]; P = ROOT + "/ScrapBin"; A.xform(P, (*b["center_xy"], BT)); ix, iy = BIN["inner"]; t, wh, ft = BIN["wall_t"], BIN["wall_h"], BIN["floor_t"]; red = A.mat("BinRed", (.60, .12, .06), .55, .05); pb = A.pmat("bin_pp", .5, .45)
    _solid(A, P + "/Floor", (-ix / 2 - t, -iy / 2 - t, 0), (ix / 2 + t, iy / 2 + t, ft), red, pb)
    _frame(A, P + "/Wall", (-ix / 2 - t, ix / 2 + t, -iy / 2 - t, iy / 2 + t), (-ix / 2, ix / 2, -iy / 2, iy / 2), ft, ft + wh, red, pb)
    return [ROOT + n for n in ("/Dish", "/PropMat", "/Stand", "/ConnectorRest", "/ScrapBin")]


NUT_J, PROP_J, HOLD_J, FIT_J, CLAMP_J, MAGNET_J = M + "/NutCouple", M + "/PropFit", M + "/PlugHold", M + "/PlugFit", M + "/MotorClamp", M + "/Magnets"


def _plug_hold(stage, path, pos, rot):
    _d6(stage, path, PARTS["plug"], pos, rot, limits={"transZ": (-0.02, 0.0)}, brk=LOCK_N)


def post_build(H, spec):
    """The declared joints that hold the parts at the start (the nut's thread, the screws and the lid are built with them)."""
    st = H["stage"]; a = spec["arm"]; yaw = a["yaw_deg"]; seat = (*a["axis_xy"], a["seat_z"] + .0001); rots = ("rotX", "rotY", "rotZ")
    _fixed(st, NUT_J, PARTS["nut"], (0, 0, 0), (1, 0, 0, 0), M + "/Nut/Thread")
    _d6(st, PROP_J, PARTS["propeller"], (*a["axis_xy"], a["seat_z"] + COLLAR_Z + .0001), _qz(spec["propeller"]["yaw_deg"]), locked=rots, limits={"transZ": (-0.01, 0.0)}, brk=spec["propeller"]["release_N"])
    p = spec["plug"]; q = _qz(p["yaw_deg"]); _plug_hold(st, HOLD_J, (*p["seat_xyz"][:2], p["seat_xyz"][2] + .0001), q)
    d = UsdPhysics.DriveAPI.Apply(_d6(st, FIT_J, PARTS["plug"], p["seat_xyz"], q, enabled=False).GetPrim(), "transZ")      # friction on the way in
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateMaxForceAttr(float(p["push_in_N"])); d.CreateTargetVelocityAttr(0.0)
    _fixed(st, CLAMP_J, PARTS["worn_motor"], seat, _qz(yaw))
    _d6(st, MAGNET_J, PARTS["worn_motor"], seat, _qz(yaw), locked=rots, limits={"transZ": (-0.01, 0.0)}, brk=spec["motor"]["magnet_N"], enabled=False)
    return {"mechanisms": M}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.55, -0.05, 1.50), (0.40, 0.30), 260., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
NAMES = (("/Mech/Screw0", "screw0"), ("/Mech/Screw1", "screw1"), ("/Mech/Lid", "lid"), ("/Arm/Capacitor", "capacitor"), ("/Arm/Fixture", "fixture"), ("/Arm/", "arm"),
         ("/Dish/", "dish"), ("/PropMat/", "mat"), ("/Stand/", "stand"), ("/ConnectorRest/", "rest"), ("/ScrapBin/", "scrap_bin"), ("/Bench/", "bench_mat"))
MOTORS = ("worn_motor", "new_motor")


def name_of(p):
    return next((name for key, name in NAMES if key in p), None)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = [float(v) for v in q]
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _wrap(a, period=360.0):
    return (a + period / 2) % period - period / 2


def geom(st, target, yaw_deg):
    """A part (its state st) against a target pose: height (up), sideways (off), tilt (deg), yaw error (deg), lengths in mm."""
    p, q = np.asarray(st["pos"], float), st["quat_wxyz"]; d = 1000 * (p - np.asarray(target, float))
    return {"up": float(d[2]), "off": math.hypot(d[0], d[1]), "tilt": math.degrees(math.acos(max(-1.0, min(1.0, float(_R(q)[2, 2]))))), "yaw": _wrap(_yaw(q) - yaw_deg)}


def motor_geom(spec, st):
    a = spec["arm"]; return geom(st, (*a["axis_xy"], a["seat_z"]), a["yaw_deg"])


def prop_geom(spec, st, motor):
    """The propeller against the shoulder of the motor in the arm; yaw: its bore's flat from the shaft's flat."""
    a = spec["arm"]; m = spec["motor"]["worn_shaft_flat_deg" if motor == "worn_motor" else "new_shaft_flat_deg"]
    return geom(st, (*a["axis_xy"], a["seat_z"] + COLLAR_Z), a["yaw_deg"] + m - spec["propeller"]["bore_flat_deg"])


def nut_geom(spec, st):
    """The nut's lower face against the hub's top: both faces are alike, so either one may be down."""
    a = spec["arm"]; g = lambda s: geom(s, (*a["axis_xy"], a["seat_z"] + COLLAR_Z + HUB_H), 0.0); d = g(st)   # noqa: E731
    if d["tilt"] > 90.0:
        d = g({**st, "pos": np.asarray(st["pos"], float) + NUT_H * _R(st["quat_wxyz"])[:, 2]}); d["tilt"] = 180.0 - d["tilt"]
    return d


def plug_geom(spec, st):
    return geom(st, spec["plug"]["seat_xyz"], spec["plug"]["yaw_deg"])


def motor_in(g):
    """Down in the register (its flats leave up to 4.4 deg of play): the verifier's limits, so the clamp never holds a motor that fails them."""
    return abs(g["up"]) <= 0.3 and g["off"] <= 0.5 and g["tilt"] < 1.0 and abs(g["yaw"]) <= 5.0


def prop_on(g):
    """No limit on the yaw: only flat on flat (within the bore's play, up to 19 deg) does the hub come down to the shoulder."""
    return abs(g["up"]) <= 0.6 and g["off"] <= 1.0 and g["tilt"] < 2.0


def hand_sign(hand):
    """+1: right-hand thread (loosens counter-clockwise seen from above = + yaw), -1: left-hand."""
    return -1.0 if hand == "left" else 1.0


def _st(env):
    """The mechanisms' runtime state (made at the first call): body views, unwrapped angles, latches."""
    st = getattr(env, "_dm", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim

        def view(path, name):
            v = SingleRigidPrim(prim_path=path, name=name); v.initialize(); return v
        turn = [view(M + "/Screw0/Head", "dm_s0"), view(M + "/Screw1/Head", "dm_s1"), view(M + "/Nut/Thread", "dm_nut")]
        sp = env.spec; signs = [hand_sign(h) for h in (*sp["screws"]["thread_hand"], sp["nut"]["thread_hand"])]
        st = env._dm = {"turn": turn, "sign": signs, "prev": [_yaw(v.get_world_pose()[1]) for v in turn], "acc": [0.0] * 3,
                        "couple": NUT_J, "nut_away": False, "nut_yaw": 0.0, "nut_back": 0.0, "free_at": NUT_FREE_DEG, "n": 0, "plate": view(M + "/Lid/Plate", "dm_lid"), "clip": "shut", "lid_deg": 0.0,
                        "hold": HOLD_J, "tab_on": False, "loose": False, "out": False, "clicked": True, "fit": False,
                        "clamp": CLAMP_J, "clamped": "worn_motor", "worn_free": False, "worn_out": False, "prop_free": False,
                        "imp": {"bell": 0.0, "blade": 0.0}, "lift": 0.0, "lift_step": None, "lift_sum": 0.0, "tab": 0.0, "tab_step": None, "tab_sum": 0.0, "tab_N": 0.0, "pose": {}, "changes": []}
    return st


def on_contact_wants(n0, n1):
    return any(n in ("propeller", "plug", *MOTORS) for n in (n0, n1)) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """What the robot and its tools press (normal impulses): on a motor above its base ring (bell, shaft), on the propeller further out than its
    hub (blades; also from below, N in the largest physics step: a short tug there frees the propeller), and on the tab's side of the plug's head (the same)."""
    st = _st(env); part = n0 if n0 in PARTS else n1; k = int(env.world.current_time_step_index)
    old = st["pose"].get(part, (None,) * 5)
    if old[0] != k:                                                     # the points are those of the step's start: so is the pose (carried at 0.25 m/s a part moves 1.6 mm in a step)
        s = env.part_state(part); p, R = np.asarray(s["pos"], float), _R(s["quat_wxyz"])
        st["pose"][part] = old = (k, p, R, *(old[1:3] if old[0] == k - 1 else (p - np.asarray(s["linvel"], float) / 240.0, R)))
    p, R = old[3:]
    for pos, imp in points:
        d = R.T @ (np.asarray(pos, float) - p); f = R.T @ np.asarray(imp, float); a = math.sqrt(float(f @ f))
        if part == "propeller":
            blade = math.hypot(d[0], d[1]) > BLADE_FROM; st["imp"]["blade"] += a * blade
            if blade and d[2] < BLADE_Z - BLADE_T / 2 + .0005:
                if k != st["lift_step"]:
                    st["lift_sum"] = 0.0; st["lift_step"] = k
                st["lift_sum"] += abs(float(f[2])) * 240.0; st["lift"] = max(st["lift"], st["lift_sum"])
        elif part in MOTORS:
            st["imp"]["bell"] += a * (d[2] > BASE_H + .0011)          # (1 mm: how far a carried part moves in a step)
        elif d[1] > PHEAD[1] / 2 - .0006 and d[2] > NOSE[2] - .0005:
            if k != st["tab_step"]:
                st["tab"] = max(st["tab"], st["tab_sum"]); st["tab_sum"] = 0.0; st["tab_step"] = k
            st["tab_sum"] += abs(float(f[1])) * 240.0


def _change(env, st, path, what):
    st["changes"].append({"joint": path, "change": what, "t": round(float(env.world.current_time), 4)})


def _enable(env, st, path, on, why):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on)); _change(env, st, path, f"jointEnabled -> {bool(on)} ({why})")


def _new(st, path):
    st["n"] += 1; return f"{path}_{st['n']}"


def _update_nut(env, st, sp, loose, seated, hub_up):
    """The nut's thread: lets go at 540 deg; catches again when the nut, on either face, is set down on the hub (hub_up: how high that stands) of a
    propeller that is on, or lies there loose and is turned 30 deg the tightening way."""
    s = env.part_state("nut"); g = nut_geom(sp, s); y = _yaw(s["quat_wxyz"]); d = _wrap(y - st["nut_yaw"]); st["nut_yaw"] = y
    if st["couple"] and loose >= st["free_at"]:
        _enable(env, st, st["couple"], False, "the nut is off its thread"); st["couple"] = None
        env.event("nut_free", turned_deg=round(loose, 1), label="the propeller nut is off its thread")
    elif not st["couple"]:
        st["nut_away"] = st["nut_away"] or g["up"] > 12.0 or g["off"] > 5.0
        on = seated and abs(g["up"] - hub_up) <= 0.3 and g["off"] <= 1.2 and g["tilt"] < 2.5
        st["nut_back"] = max(0.0, st["nut_back"] - st["sign"][2] * d) if on else 0.0
        if on and (st["nut_away"] or st["nut_back"] >= NUT_CATCH_DEG):
            link = st["turn"][2]; lp, lq = link.get_world_pose(); RL = _R(lq); h = math.radians(y - _yaw(lq)) / 2; c, z = math.cos(h), math.sin(h)
            q = (c, 0.0, 0.0, z) if _R(s["quat_wxyz"])[2, 2] > 0 else (0.0, c, z, 0.0)          # turned over: half a turn about its x, then the yaw
            st["couple"] = _new(st, NUT_J); st["nut_away"] = False; st["nut_back"] = 0.0; st["free_at"] = max(NUT_FREE_DEG, loose + 45.0)
            _fixed(env.stage, st["couple"], PARTS["nut"], RL.T @ (np.asarray(s["pos"], float) - np.asarray(lp, float)), q, M + "/Nut/Thread")
            _change(env, st, st["couple"], "made (the nut stands on the hub: its thread catches)")
            env.event("nut_on_thread", to_go_deg=round(loose, 1), label="the nut is on its thread again")
    return g


def _update_lid(env, st, sp):
    """The lid's angle (deg open) and its friction: the clip while shut, the loose hinge, the clip's snap on the way shut."""
    R = _R(st["plate"].get_world_pose()[1]); y = math.radians(sp["arm"]["yaw_deg"])
    a = math.degrees(math.atan2(-R[2, 0], R[0, 0] * math.cos(y) + R[1, 0] * math.sin(y))); st["lid_deg"] = a
    new = "loose" if a > CLIP_FREE_DEG + (0.5 if st["clip"] == "closing" else 0.0) else "shut" if a <= CLIP_SHUT_DEG or st["clip"] == "shut" else "closing"
    if new != st["clip"]:
        nm = {"shut": sp["lid"]["clip_torque_Nm"], "loose": HINGE_NM, "closing": SNAP_NM}[new]; path = M + "/Lid/Hinge"
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path), "angular").GetMaxForceAttr().Set(float(nm)); _change(env, st, path, f"friction -> {new}")
        if new == "shut" or st["clip"] == "shut":
            env.event("lid_clicked_shut" if new == "shut" else "lid_popped", lid_deg=round(a, 2), label="the lid's clip " + ("clicks shut" if new == "shut" else "lets go"))
        st["clip"] = new
    return a


def _update_plug(env, st, sp):
    """The socket's latch: the hidden grip while the tab is pressed, else locked; friction on the way in; the click."""
    s = env.part_state("plug"); g = plug_geom(sp, s); f = max(st["tab"], st["tab_sum"]); st["tab"] = st["tab_sum"] = 0.0; st["tab_step"] = None; st["tab_N"] = f; on = f >= PRESS_N
    if st["clicked"]:
        if on != st["tab_on"]:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(st["hold"])).GetBreakForceAttr().Set(float(sp["plug"]["grip_N"]) if on else LOCK_N)
            _change(env, st, st["hold"], "breakForce -> " + ("the hidden grip (tab pressed)" if on else "1e4 N (tab let go)"))
        if g["up"] > 1000 * PLUG_LOOSE:
            st["clicked"] = False; env.event("plug_loose", tab_N=round(f, 1), label="the plug's latch lets go")
    else:
        st["out"] = st["out"] or g["up"] > 1000 * PLUG_CLEAR; near = g["off"] < 1.5 and g["tilt"] < 6.0
        fit = st["out"] and near and g["up"] < 5.0 + (0.5 if st["fit"] else 0.0)
        if fit != st["fit"]:
            st["fit"] = fit; _enable(env, st, FIT_J, fit, "the plug's nose in the socket" if fit else "the plug's nose out of the socket")
        if near and not on and g["up"] <= 1000 * PLUG_CLICK and g["off"] <= 0.6 and abs(g["yaw"]) < 8.0:      # also a plug that was never quite out
            if st["fit"]:
                _enable(env, st, FIT_J, False, "clicked")
            st["fit"] = False; st["clicked"] = True; st["out"] = False
            st["hold"] = _new(st, HOLD_J); _plug_hold(env.stage, st["hold"], s["pos"], s["quat_wxyz"]); _change(env, st, st["hold"], "made (the plug is home, its tab free)")
            env.event("plug_clicked", up_mm=round(g["up"], 2), label="the plug's latch clicks")
    st["tab_on"] = on
    return g


def _update_motor(env, st, sp, s, plug_away):
    """The arm's split clamp round the motor's base, and the magnets under the worn motor."""
    g = {k: motor_geom(sp, env.part_state(k)) for k in MOTORS}
    if st["clamped"] and all(v >= LOOSE_DEG for v in s) and plug_away:
        if not st["worn_free"]:
            _enable(env, st, MAGNET_J, True, "the clamp opens: only the magnets hold the worn motor"); st["worn_free"] = True
        _enable(env, st, st["clamp"], False, "both screws a full turn loose, the plug out"); env.event("motor_clamp_open", screws_deg=[round(v, 1) for v in s], label="the arm's clamp is open: the motor is free")
        st["clamped"] = None
    elif not st["clamped"] and all(v <= TIGHT_DEG for v in s):
        k = next((k for k in MOTORS if motor_in(g[k])), None)
        if k:
            st["clamp"] = _new(st, CLAMP_J); st["clamped"] = k; c = env.part_state(k); _fixed(env.stage, st["clamp"], PARTS[k], c["pos"], c["quat_wxyz"])
            _change(env, st, st["clamp"], f"made ({k} in the seat, both screws tight)"); env.event("motor_clamped", motor=k, label="both screws are tight: the arm's clamp holds the motor")
    if st["worn_free"] and not st["worn_out"] and g["worn_motor"]["up"] > 2.0:
        st["worn_out"] = True; env.event("magnets_let_go", label="the magnets let go of the worn motor")
    return g


def extra_state(env):
    """30 Hz: how far each thread is loosened (deg, whatever its hand), the lid's angle, the plug's, the motors', the propeller's and the nut's places against
    their seats, the state of each mechanism and the measured loads. The declared mechanisms are switched here."""
    st = _st(env); sp = env.spec
    for i, v in enumerate(st["turn"]):
        y = _yaw(v.get_world_pose()[1]); st["acc"][i] += _wrap(y - st["prev"][i]); st["prev"][i] = y
    s0, s1, nl = [sg * a for sg, a in zip(st["sign"], st["acc"])]
    pg = _update_plug(env, st, sp); mg = _update_motor(env, st, sp, (s0, s1), st["out"]); lid = _update_lid(env, st, sp)
    seat = next((k for k in MOTORS if motor_in(mg[k])), None); rg = prop_geom(sp, env.part_state("propeller"), seat or "worn_motor"); ng = _update_nut(env, st, sp, nl, bool(seat) and prop_on(rg), rg["up"])
    if not st["prop_free"] and rg["up"] > 1.0:
        st["prop_free"] = True; env.event("propeller_free", label="the propeller comes off its shaft")
    imp, st["imp"] = st["imp"], {"bell": 0.0, "blade": 0.0}; lift, st["lift"] = st["lift"], 0.0; r = lambda g: {k: round(v, 3) for k, v in g.items()}   # noqa: E731
    return {"screw_deg": [round(s0, 2), round(s1, 2)], "nut_deg": round(nl, 2), "nut_on_thread": bool(st["couple"]), "lid_deg": round(lid, 2), "lid_shut": st["clip"] == "shut",
            "plug_clicked": bool(st["clicked"]), "tab_N": round(st["tab_N"], 2), "clamped": st["clamped"], "motor_in": seat, "g_plug": r(pg), "g_worn": r(mg["worn_motor"]), "g_new": r(mg["new_motor"]),
            "g_prop": r(rg), "g_nut": r(ng), "bell_impulse_Ns": round(imp["bell"], 5), "blade_impulse_Ns": round(imp["blade"], 5), "blade_lift_N": round(lift, 2)}


def audit_extra(env):
    return {"declared_joint_changes": _st(env)["changes"], "note": "the mechanisms under /World/Cell/Mech (see card.md) are switched by the runtime hook from measured states only. No pose writes."}


def hud(env):
    try:
        st = env._dm; s = [sg * a for sg, a in zip(st["sign"], st["acc"])]
        return f"Measured: nut {s[2]:.0f} deg loose · screws {s[0]:.0f} / {s[1]:.0f} deg · lid {st['lid_deg']:.0f} deg open · plug {'clicked' if st['clicked'] else 'loose'}"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    a = env.spec["arm"]; return np.array([*a["axis_xy"], a["top_z"]])


# ------------------------------------------------------------------------------------------------ observing
def privileged_observation(env):
    sp = env.spec; st = _st(env); a, sc, l = sp["arm"], sp["screws"], sp["lid"]; o = {}
    for k in PARTS:
        s = env.part_state(k); o[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(_yaw(s["quat_wxyz"]), 3)}
    for k, w in (("worn_motor", "worn"), ("new_motor", "new")):
        o[k].update(base_diameter_m=2 * BASE_R, base_height_m=BASE_H, base_flat_m=BASE_FLAT, foot_diameter_m=2 * FOOT_R, foot_height_m=FOOT_H, bell_diameter_m=2 * BELL_R, bell_top_m=BELL_Z[1], collar_top_m=COLLAR_Z, shaft_end_m=SHAFT_END,
                    shaft_flat_yaw_deg=round(_yaw(env.part_state(k)["quat_wxyz"]) + sp["motor"][w + "_shaft_flat_deg"], 3), mass_kg=MOTOR_MASS,
                    note="pos = the middle of its underside; the flat of its base looks along yaw_deg; heights are above pos; how hard the magnets hold is not reported")
    o["propeller"].update(hub_diameter_m=2 * HUB_R, hub_height_m=HUB_H, tip_radius_m=PROP_R, blade_z_m=BLADE_Z, blade_chord_m=BLADE_C[0], mass_kg=PROP_MASS,
                          bore_flat_yaw_deg=round(_yaw(env.part_state("propeller")["quat_wxyz"]) + sp["propeller"]["bore_flat_deg"], 3), gap_under_hub_m=COLLAR_Z - BELL_Z[1],
                          note="pos = the middle of the hub's underside; the blades point along yaw_deg and the other way; the bore's flat looks along bore_flat_yaw_deg")
    o["nut"].update(across_flats_m=NUT_AF, height_m=NUT_H, turned_deg=round(st["acc"][2], 1), on_thread=bool(st["couple"]),
                    note="pos = the middle of the face that is down at the start; a corner points along yaw_deg; turned_deg = the turn on its thread since the start, counter-clockwise seen from above +")
    o["plug"].update(head_m=list(PHEAD), nose_m=list(NOSE), clicked=bool(st["clicked"]), tab_N=round(st["tab_N"], 2), note="pos = the middle of its nose's underside; the tab is on its local +y side")
    scr = []
    for k in range(2):
        p, q = st["turn"][k].get_world_pose()
        scr.append({"well_axis_xy": sc["xy"][k], "head_top_z": sc["head_top_z"], "hex_yaw_deg": round(_yaw(q), 2), "hex_across_flats_m": HEX_AF, "hex_depth_m": HEX_D, "turned_deg": round(st["acc"][k], 1)})
    th = math.radians(st["lid_deg"])
    fx = {"arm": {"motor_axis_xy": a["axis_xy"], "yaw_deg": a["yaw_deg"], "top_z": a["top_z"], "seat_z": a["seat_z"], "seat_diameter_m": 2 * SEAT_R, "register_height_m": REG_H,
                  "well_diameter_m": 2 * WELL_R, "motor_clamp": "closed" if st["clamped"] else "open",
                  "note": "the flat of the seat looks along yaw_deg; the arm runs from the motor's axis along yaw_deg"},
          "screws": scr, "screws_note": "two flats of the hex are perpendicular to hex_yaw_deg (repeats every 60 deg); turned_deg counter-clockwise seen from above +; the thread hands are not reported",
          "lid": {"hinge_xy": l["hinge_xy"], "top_z": l["top_z"], "open_deg": round(st["lid_deg"], 2), "shut": st["clip"] == "shut", "length_m": round(HINGE_X - LID_X[0], 5), "width_m": 2 * LID_HY, "thickness_m": LID_T,
                  "slots_m": {"from_hinge": [round(HINGE_X - SLOT_X[1], 5), round(HINGE_X - SLOT_X[0], 5)], "side": SLOT_Y, "width": SLOT_W}, "free_edge_height_m": round((HINGE_X - LID_X[0]) * math.sin(th), 5)},
          "socket": {"plug_seat_xyz": sp["plug"]["seat_xyz"], "yaw_deg": sp["plug"]["yaw_deg"], "bay_m": list(BAY), "capacitor_gap_m": round(CAPS_Y - CAPS_R - PHEAD[1] / 2, 5), "capacitor_top_z": round(ZA - CAPS_TOP, 5)},
          "plug_rest": sp["rest"], "parts_dish": sp["dish"], "propeller_mat": sp["mat"], "motor_stand": {"center_xy": sp["stand"]["center_xy"], "top_z": sp["stand"]["top_z"]}, "scrap_bin": sp["bin"],
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": o, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)", "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112, "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70, "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ (once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service bench would have them; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "motor_side": ((0.60, -0.22, 0.93), (0.51, 0.02, 0.86), 32.0),      # the gap under the hub, the nut
        "arm_top": ((0.56, 0.00, 1.22), (0.54, 0.02, ZA), 42.0),            # from above: wells, seat, lid, bay
        "plug_bay": ((0.50, -0.13, 1.00), (0.565, 0.02, ZA), 40.0),         # into the open bay
        "parts": ((0.47, -0.52, 1.14), (0.47, -0.25, BT), 26.0),            # dish, new motor, scrap bin, plug's rest
        "mat": ((0.72, 0.36, 1.18), (0.44, 0.32, BT), 28.0),
    }
