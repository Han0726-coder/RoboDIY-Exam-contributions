"""Scene module of the RoboDIY Exam task repair-the-failed-server-node.

Repair the server node: unplug the blue network cable, take the screwed-down cover off, swap the failed memory stick
(red mark) for the new one (green), move the clear-CMOS jumper from pins 1-2 to pins 2-3, put the cover back, screw it
down and plug the cable in again.

An electronics service cell in a warehouse bay (the ESD bench of the cable, memory and jumper tasks). A 2U server node
lies open side up on the bench, closed by a flat cover that lies in a shallow recess of its rim. In its near side wall is a row of
four network ports with patch cables, one of them blue. An interlock behind that port and two slotted captive screws
hold the cover. Inside: four memory slots 10 mm apart, all filled, and a 3-pin header with a jumper cap in a narrow lane
between a heatsink and a row of capacitors. On the bench: a stand with the new memory stick, a red bin, a grey cable
rest, a taped rest area for the cover.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
a part can touch is a real PhysX collider; the cables' bends and the bay around the cell are visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * JackHold*: the jack's hold on the blue plug (unplug-the-network-cable): a D6 joint world -> plug that resists only
    pull-out; its break force is the hidden grip while the latch is pressed (>= 3 N), 1e4 N otherwise. When the plug is
    pushed home again (within 1 mm) with its latch free, the latch clicks: a new such joint;
  * Screw0/1: links of fixed-base articulations, a revolute joint with Coulomb friction (hidden torque, hidden hand) and
    a one-sided stop at the seat (valve-service-with-vent-plug);
  * CoverClamp*: a fixed joint world -> cover, released only while the plug is out and both screws are loosened a full
    turn; made again when the cover is seated and both screws are back within 30 deg of their seat;
  * LeverAHinge/LeverBHinge, StickLock, StickEject: the memory slot (ram-stick-out-of-slot): two sprung end levers; the
    failed stick is let go only while both are open past the hidden angle at once; it then pops up 4 mm and keeps the
    levers open (their springs work over centre);
  * StickInsert, StickLatch*: the slot's contacts push the new stick up with a spring (hidden force) over its last 4.5 mm;
    pressed home, both levers snap shut (spring back over centre) and a fixed joint holds the stick;
  * PinGrip: the jumper cap's grip on the pins (jumper-onto-the-clear-pins): a fixed joint with the hidden break force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "repair-the-failed-server-node"
TITLE = "Server node repair: cable, cover, memory and jumper"
GOAL = ("Repair the server node: unplug its blue network cable, take the cover off, replace the failed memory stick (red mark) "
        "by the new one (green mark) and put the failed one into the red bin, move the jumper from pins 1-2 to pins 2-3, then "
        "put the cover back, screw it down and plug the blue cable in again.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 152000
FOOTER = ("Tool change and 3D print = assumed black-box service (print time charged) · jack hold, cover interlock, screws, memory "
          "latches and jumper grip = declared joints (their forces, angles and thread hands hidden)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: jack grip, each screw's thread hand and torque, label spot, latch angle, insertion force, jumper grip."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.28, -0.86, 1.52), (0.36, 0.02, 0.80), 27.0)
PIP_OFF = (0.03, -0.17, 0.13)
PIP_FOCAL = 45.0
PARTS = {"plug": ROOT + "/Plug", "cover": ROOT + "/Cover", "old_stick": ROOT + "/OldStick", "new_stick": ROOT + "/NewStick",
         "lever_a": ROOT + "/LeverA", "lever_b": ROOT + "/LeverB", "jumper": ROOT + "/JumperCap"}
SEALABLE = {"plug": False, "cover": True, "old_stick": False, "new_stick": False, "lever_a": False, "lever_b": False, "jumper": False}
MECH = ROOT + "/Mech"
DECLARED_JOINTS = [MECH + "/"]
HOLD_J, CLAMP_J, GRIP_J = MECH + "/JackHold", MECH + "/CoverClamp", MECH + "/PinGrip"
LEVER_J = {"a": MECH + "/LeverAHinge", "b": MECH + "/LeverBHinge"}
LOCK_J, EJECT_J, INSERT_J, LATCH_J = MECH + "/StickLock", MECH + "/StickEject", MECH + "/StickInsert", MECH + "/StickLatch"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# ---- the node: an open box, its cover in a shallow recess of the rim; the node's frame = its middle, world axes
NODE = (0.260, 0.360, 0.066)                  # outer x, y, tall
WALL, NFLOOR = 0.004, 0.004
COVER = (0.250, 0.350, 0.003)
# The recess is only RECESS deep and its sides are 45 deg slopes, PLAY from the cover's edges at the bottom: one call of the
# robot moves the hand up to 1 mm sideways, and against an upright wall that broke the vacuum seal in a lift by small steps.
# PLAY x 1.41 < 2 mm < PLAY + RECESS: a cover in the recess is within the closing tolerance, one lying on the rim is not.
RECESS, PLAY = 0.0012, 0.0013
COVER_MASS, COVER_MU = 0.33, 0.35             # aluminium composite sheet (3.8 kg/m2): held off its middle, the far edge must not hang onto the ledge
LEDGE_W, LEDGE_T = 0.006, 0.003
LABEL = (0.060, 0.025)                        # paper label on the cover
SCREW_X = 0.116                               # the captive screws at (+-SCREW_X, 0)
NOTCH_X, NOTCH_Y = 0.107, 0.0085              # the cover's open notches round them: from this |x| out, this half width
HEAD_R, HEAD_H = 0.0050, 0.005                # slotted cheese head
HEAD_TOP = COVER[2] - RECESS - 0.0005         # its top above the rim: 0.5 mm below the cover's top (it also stops the cover from being slid off)
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
LOOSE_DEG, TIGHT_DEG = 360.0, 30.0
SEAT_TOL = {"xy_mm": 2.0, "z_mm": 0.8, "tilt_deg": 1.0, "yaw_deg": 2.0}
# ---- the network ports (unplug-the-network-cable): plug frame = the port's axis at the jack's face, x into the jack
N_PORTS, PITCH = 4, 0.0145
PORT_X, ZP = -0.045, 0.022                    # the row's middle (node frame), the ports' axis above the bench
POCKET = (0.016, 0.00615, 0.0042)             # deep, half wide, half tall
JACK_DEEP, JACK_CH = 0.026, 0.0012            # the jack block behind the wall's face; the pockets' lead-in chamfer
PLUG = (0.015, 0.00585, 0.0040)               # long, half wide, half tall
PLUG_CH = 0.0008
BOOT = (0.0245, (0.0062, -0.0045, 0.0050), (0.0042, -0.0045, 0.0040))   # long; at the jack: half wide, bottom, top; at its tail
LATCH = (-0.0090, -0.0015, 0.0055, 0.0048, 0.0080)    # the latch pad: x from, x to, half wide, bottom, top
CABLE = (-0.0745, -0.0245, 0.00325)           # the cable's straight part: x from, x to, half thick
PLUG_MASS, PLUG_COM = 0.040, (-0.010, 0.0, 0.0)
MU_PLUG, MU_BOOT, MU_JACKET = 0.30, 0.15, 0.70
LATCH_K = (8000.0, 40.0)                      # the latch tab's spring: a compliant contact (N/m, N s/m)
PRESS_N, LOOSE_OUT, CLICK_OUT, CLEAR_OUT = 3.0, 0.0015, 0.0010, 0.016
LOCK_N = 1.0e4
GRIP = (12.0, 22.0)                           # hidden
JACK_LIMIT_N = 50.0
DROOP = [(-0.0745, 0.0), (-0.0900, -0.0050), (-0.1020, -0.0140), (-0.1180, -0.0185), (-0.1700, -0.0187)]
REST = (0.036, 0.030, 0.0175)                 # the cable rest: along the plug, across it, tall (the plug on it lies at the ports' height)
COLOURS = [("CableGrey", (.55, .56, .57)), ("CableYellow", (.85, .70, .12)), ("CableGreen", (.15, .50, .22)), ("CableWhite", (.86, .86, .84))]
# ---- the memory slots (ram-stick-out-of-slot): slot frame = its middle, x along the slot (world +y)
BOARD_TOP = 0.012                             # the main board's top above the bench
N_SLOTS, SLOT_PITCH = 4, 0.010
SLOT_X0, SLOT_Y = -0.040, 0.060               # the bank's middle (node frame)
SLOT = (0.145, 0.0075, 0.0080)                # slot body: long, wide, tall
STICK = (0.13335, 0.0026, 0.03125)            # long, thick, tall
STICK_IN, STICK_MASS = 0.005, 0.03
GROOVE_W, SLOT_LEAD = 0.0032, 0.0012
POP, FREE_AT = 0.004, 0.006
LEV = (0.006, 0.0075, 0.012)                  # lever: along the slot, across, tall
TAB_OUT, TAB_T, TAB_RODS, LEV_GAP = 0.018, 0.003, 4, 0.0005
LEV_MAX, LEV_OPEN = 35.0, 30.0
INSERT_UP = 0.0045                            # the contacts push back over this last stretch
# the new stick snaps in wherever its ends are inside the slot's: the slot is open at its ends, so nothing would tell of a miss
SNAP = {"up_mm": 0.6, "tilt_deg": 2.0, "along_mm": 500 * (SLOT[0] - STICK[0]), "across_mm": 0.8, "yaw_deg": 1.0}
STAND = (0.160, 0.030, 0.014, 0.010)          # the new stick's stand: long, wide, tall, its groove's depth
BIN_IN, BIN_WALL, BIN_H, BIN_FLOOR = (0.100, 0.190), 0.004, 0.030, 0.004
# ---- the jumper (jumper-onto-the-clear-pins)
HDR = (0.055, -0.085)                         # the header's middle (node frame); its pins along y
JPITCH = 0.00254
JBASE, PIN_W, PIN_UP = (0.0025, 0.0075, 0.0025), 0.00064, 0.006
JCAP, JCAP_MASS, JCAP_MU = (0.0025, 0.0050, 0.0060), 0.002, 0.45
LANE, SINK = 0.011, (0.020, 0.060, 0.025)
CAPS_R, CAPS_H, CAPS_N = 0.004, 0.012, 5
JGRIP = (1.0, 2.5)                            # hidden
ON_TOL = {"xy_mm": 0.5, "z_mm": 0.5, "turn_deg": 10.0, "tilt_deg": 5.0, "off_mm": 6.5}
REST_AREA = (0.42, 0.42)                      # the cover's taped place on the bench


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _qz(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = [float(v) for v in q]
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def pivot_x():
    """The levers' pivots along the slot: at each lever's outer foot."""
    return STICK[0] / 2 + LEV_GAP + LEV[0]


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    nx, ny = 0.50 + j(0.012), 0.00 + j(0.012)
    port = int(rng.integers(1, N_PORTS - 1))                     # the blue cable's port, never an end one
    order = [int(v) for v in rng.permutation(len(COLOURS))]
    slot = int(rng.integers(1, N_SLOTS - 1))                     # the failed stick's slot, never an end one
    hx, hy = nx + HDR[0] + j(0.004), ny + HDR[1] + j(0.006)
    rest = [0.55 + j(0.012), -0.365 + j(0.010)]
    stand, stand_yaw = [0.28 + j(0.012), -0.30 + j(0.012)], 90.0 + j(8.0)
    bin_xy = [0.17 + j(0.010), 0.31 + j(0.012)]
    label = [j(0.025), j(0.040)]                                 # hidden
    slot_yaw = [j(90.0), j(90.0)]
    torque = float(rng.uniform(0.35, 0.60))                      # hidden
    hands = ["left" if rng.random() < 0.5 else "right" for _ in range(2)]                # hidden
    grip = float(rng.uniform(*GRIP))                             # hidden
    release, ltorque = float(rng.uniform(12.0, 20.0)), float(rng.uniform(0.010, 0.020))  # hidden
    insert = float(rng.uniform(12.0, 24.0))                      # hidden
    jgrip = float(rng.uniform(*JGRIP))                           # hidden
    rim, zb = BT + NODE[2], BT + BOARD_TOP
    face_y = ny - NODE[1] / 2
    ports_x = [nx + PORT_X + (k - (N_PORTS - 1) / 2) * PITCH for k in range(N_PORTS)]
    slots_x = [nx + SLOT_X0 + (k - (N_SLOTS - 1) / 2) * SLOT_PITCH for k in range(N_SLOTS)]
    zs, zbase = zb + SLOT[2], zb + JBASE[2]
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008], "clear_top_z": BT + 0.10,
        "node": {"center_xy": r5([nx, ny]), "outer": list(NODE), "rim_z": round(rim, 5), "board_top_z": round(zb, 5)},
        "cover": {"size": list(COVER), "mass": COVER_MASS, "seat_xyz": r5([nx, ny, rim - RECESS + COVER[2] / 2]), "rest_xy": list(REST_AREA),
                  "label": {"local_xy": r5(label), "size": list(LABEL)}},
        "screws": {"xy": [r5([nx + s * SCREW_X, ny]) for s in (-1, 1)], "head_top_z": round(rim + HEAD_TOP, 5), "slot_yaw_deg": [round(v, 3) for v in slot_yaw],
                   "friction_torque_Nm": round(torque, 4), "thread_hand": hands, "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "ports": {"face_y": round(face_y, 5), "xs": r5(ports_x), "z": round(BT + ZP, 5), "pitch": PITCH, "blue": port,
                  "others": [k for k in range(N_PORTS) if k != port], "colours": [COLOURS[i][0] for i in order[:N_PORTS - 1]]},
        "plug": {"seat_xyz": r5([ports_x[port], face_y, BT + ZP - (POCKET[2] - PLUG[2])]), "yaw_deg": 90.0, "mass": PLUG_MASS, "grip_N": round(grip, 3)},
        "cable_rest": {"center_xy": r5(rest), "size": list(REST), "top_z": round(BT + REST[2], 5)},
        "slots": {"xs": r5(slots_x), "y": round(ny + SLOT_Y, 5), "top_z": round(zs, 5), "failed": slot, "center_xy": r5([slots_x[slot], ny + SLOT_Y]),
                  "seat_z": round(zs - STICK_IN, 5), "yaw_deg": 90.0},
        "levers": {"pivot_local_x": round(pivot_x(), 5), "pivot_z": round(zs - 0.006, 5), "max_deg": LEV_MAX, "release_deg": round(release, 4),
                   "torque_at_release_Nm": round(ltorque, 5)},
        "insert": {"force_N": round(insert, 3), "over_m": INSERT_UP},
        "stand": {"center_xy": r5(stand), "yaw_deg": round(stand_yaw, 3), "stick_bottom_z": round(BT + STAND[2] - STAND[3], 5)},
        "bin": {"center_xy": r5(bin_xy), "inner": list(BIN_IN), "floor_z": round(BT + BIN_FLOOR, 5), "rim_z": round(BT + BIN_H, 5)},
        "header": {"center_xy": r5([hx, hy]), "base_top_z": round(zbase, 6), "pins_y": r5([hy - JPITCH, hy, hy + JPITCH]), "pin_top_z": round(zbase + PIN_UP, 6),
                   "lane_x": r5([hx - LANE / 2, hx + LANE / 2]), "lane_top_z": round(zb + SINK[2], 5), "target_xy": r5([hx, hy + JPITCH / 2])},
        "jumper": {"pos": r5([hx, hy - JPITCH / 2, zbase]), "grip_N": round(jgrip, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cover.label.local_xy (the paper label's spot; not sealable)", "screws.thread_hand", "screws.friction_torque_Nm",
                   "plug.grip_N (how hard the jack grips the plug once its latch is pressed)", "levers.release_deg (how far both levers must open)",
                   "levers.torque_at_release_Nm", "insert.force_N (how hard the slot pushes back)", "jumper.grip_N"],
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
    UsdGeom.Scope.Define(A.stage, MECH)
    add_node(A, spec); add_ports(A, spec); add_slots(A, spec); add_header(A, spec); add_bench_parts(A, spec)
    add_screws(A, spec); add_cover(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _poly(r, n):
    return [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)] for k in range(n)]


def _solid(A, path, lo, hi, look, pm, bevel=.0005, offset=.0005):
    """A box from lo to hi: a visual (bevelled) and an exact collider named <path>Col."""
    c, s = tuple((a + b) / 2 for a, b in zip(lo, hi)), tuple(b - a for a, b in zip(lo, hi))
    A.box(path, c, s, look, bevel)
    A.collider_box(path + "Col", c, s, pm, offset)
    return path + "Col"


def _hull(A, path, pts, look, pm, offset=.0003):
    """A convex hull that is seen and collides."""
    h = A.hull(path, np.asarray(pts, float), look); A.make_collider(h, pm, offset)
    return path


def _vis(A, path, lo, hi, look, bevel=.0003):
    A.box(path, tuple((a + b) / 2 for a, b in zip(lo, hi)), tuple(b - a for a, b in zip(lo, hi)), look, bevel)


def add_node(A, spec):
    """The node's box (static): floor, walls, the ledge the cover lies on, the rim's sloped lip round it, two screw posts, the
    main board, a processor cooler and a fan wall. The near side wall (-y) leaves room for the jack block."""
    nx, ny = spec["node"]["center_xy"]; X, Y, H = NODE; P = ROOT + "/Node"
    A.xform(P, (nx, ny, BT))
    steel = A.mat("NodeSteel", (.42, .44, .47), .42, .55); dark = A.mat("NodeDark", (.10, .11, .12), .5, .3); pm = A.pmat("node", .35, .30)
    ix, iy = X / 2 - WALL, Y / 2 - WALL
    _solid(A, P + "/Floor", (-X / 2, -Y / 2, 0), (X / 2, Y / 2, NFLOOR), steel, pm)
    jw, jt = N_PORTS * PITCH / 2 + 0.004, ZP + POCKET[2] + 0.008                      # the jack block: half wide, its top
    z1 = H - RECESS; zw = z1 - 0.0001; z0 = z1 - LEDGE_T; nh = 0.008                  # the walls end a hair below the ledge: no seam to catch on
    for n, lo, hi in [("WallXn", (-X / 2, -Y / 2, NFLOOR), (-ix, Y / 2, zw)), ("WallXp", (ix, -Y / 2, NFLOOR), (X / 2, Y / 2, zw)), ("WallYp", (-ix, iy, NFLOOR), (ix, Y / 2, zw)),
                      ("WallYnA", (-ix, -Y / 2, NFLOOR), (PORT_X - jw, -iy, zw)), ("WallYnB", (PORT_X + jw, -Y / 2, NFLOOR), (ix, -iy, zw)),
                      ("WallYnC", (PORT_X - jw, -Y / 2, jt), (PORT_X + jw, -iy, zw))]:
        _solid(A, P + "/" + n, lo, hi, steel, pm, .0002)
    lip = A.pmat("rim_trim", .15, .12, combine="min"); trim = A.mat("RimTrim", (.13, .14, .16), .4, .2)
    for n, ax, half, run in (("LipX", 0, X / 2, Y / 2), ("LipY", 1, Y / 2, COVER[0] / 2 + PLAY + RECESS + 0.001)):      # 45 deg inside, flat on top
        foot = COVER[ax] / 2 + PLAY - 0.0001; sec = ((foot, zw), (foot + H - zw, H), (half, H), (half, zw))
        for s in (-1, 1):
            pts = [[s * u, v, z] if ax == 0 else [v, s * u, z] for u, z in sec for v in (-run, run)]
            _hull(A, P + f"/{n}{'np'[(s + 1) // 2]}", pts, trim, lip)
    # the ledge, open round the screws
    for n, lo, hi in [("LedgeYp", (-ix, iy - LEDGE_W, z0), (ix, iy, z1)), ("LedgeYn", (-ix, -iy, z0), (ix, -iy + LEDGE_W, z1))] + \
            [(f"LedgeX{a}{b}", (min(s * ix, s * (ix - LEDGE_W)), lo_, z0), (max(s * ix, s * (ix - LEDGE_W)), hi_, z1))
             for a, s in (("n", -1), ("p", 1)) for b, lo_, hi_ in (("a", -iy + LEDGE_W, -nh), ("b", nh, iy - LEDGE_W))]:
        _solid(A, P + "/" + n, lo, hi, dark, pm, .0003)
    for k, s in enumerate((-1, 1)):
        _solid(A, P + f"/Post{k}", (s * SCREW_X - 0.007, -0.007, NFLOOR), (s * SCREW_X + 0.007, 0.007, H + HEAD_TOP - HEAD_H - 0.001), dark, pm)
    pcb = A.mat("BoardGreen", (.04, .22, .11), .45, .1); alu = A.mat("CoolerAlu", (.62, .64, .67), .3, .9)
    _solid(A, P + "/Board", (-0.107, -0.150, NFLOOR), (0.107, 0.174, BOARD_TOP), pcb, pm)
    _solid(A, P + "/Cooler", (0.015, 0.050, BOARD_TOP), (0.085, 0.120, BOARD_TOP + 0.026), alu, pm, .001)
    for k in range(11):
        _vis(A, P + f"/CoolerFin{k}", (0.0165 + 0.0064 * k, 0.051, BOARD_TOP + 0.026), (0.0185 + 0.0064 * k, 0.119, BOARD_TOP + 0.0262), dark, .0001)
    for k in range(3):
        x = 0.025 + 0.028 * k - 0.015
        _solid(A, P + f"/Vrm{k}", (x, 0.005, BOARD_TOP), (x + 0.018, 0.023, BOARD_TOP + 0.008), dark, pm)
    for k in range(4):
        x = -0.100 + 0.052 * k
        _solid(A, P + f"/Fan{k}", (x, 0.160, BOARD_TOP), (x + 0.046, 0.172, BOARD_TOP + 0.036), dark, pm, .001)
        A.prism(P + f"/FanHub{k}", (x + 0.023, 0.1597, BOARD_TOP + 0.018), 0.014, 0.0008, steel, 24, axis="Y")


def _boot_points():
    """The boot's convex hull in the plug's frame."""
    L, a, b = BOOT
    return [[x, y, z] for x, (w, lo, hi) in ((-0.0005, a), (-L, b)) for y in (-w, w) for z in (lo, hi)]


def _bar(p0, p1, h):
    """The 8 corners of a square bar (half thickness h) from p0 to p1 in the x-z plane."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float); d = p1 - p0; n = np.array([-d[2], 0.0, d[0]]) / max(1e-9, math.hypot(d[0], d[2]))
    return [[float((p + n * sn)[0]), float(sy), float((p + n * sn)[2])] for p in (p0, p1) for sy in (-h, h) for sn in (-h, h)]


def _cable(A, P, cable, boot, latch, pms):
    """One patch cable outside its jack, in the plug's frame under P: boot, latch pad, straight cable (colliders), the bend
    down to the bench (visual)."""
    pm_boot, pm_jacket, pm_latch = pms
    _hull(A, P + "/Boot", _boot_points(), boot, pm_boot)
    x0, x1, hw, z0, z1 = LATCH
    _solid(A, P + "/Latch", (x0, -hw, z0), (x1, hw, z1), latch, pm_latch, .0006, .0003)
    for k in range(3):
        _vis(A, P + f"/Ridge{k}", (x0 + 0.0011 + 0.0022 * k, -hw + 0.001, z1), (x0 + 0.0019 + 0.0022 * k, hw - 0.001, z1 + 0.0004), latch, .0001)
    c0, c1, ch = CABLE; lc, ls = ((c0 + c1) / 2, 0.0, 0.0), (c1 - c0, 2 * ch, 2 * ch)
    A.prism(P + "/Cable", lc, ch, c1 - c0, cable, 16, axis="X"); A.collider_box(P + "/CableCol", lc, ls, pm_jacket, .0003)
    for k, ((xa, za), (xb, zb)) in enumerate(zip(DROOP[:-1], DROOP[1:])):
        A.hull(P + f"/Bend{k}", _bar((xa, 0.0, za), (xb, 0.0, zb), ch * 0.98), cable)


def add_ports(A, spec):
    """The jack block in the node's near wall (static; its pockets have lead-in chamfers, the floor under them is its own
    collider), three other cables (static) and the blue one (a rigid body)."""
    pt = spec["ports"]; xm = float(np.mean(pt["xs"])); pd, pw, ph = POCKET; c = JACK_CH
    P = ROOT + "/Node/Jack"; O = np.array([xm, pt["face_y"], pt["z"]])
    nx, ny = spec["node"]["center_xy"]
    A.xform(P, (O[0] - nx, O[1] - ny, O[2] - BT), 90.0)                              # x into the node, y along world -x
    pm = A.pmat("jack", .4, .35); body = A.mat("JackBody", (.20, .21, .23), .45, .5); black = A.mat("JackBlack", (.03, .03, .035), .6)
    ys = sorted(-(x - xm) for x in pt["xs"]); hw = N_PORTS * PITCH / 2 + 0.004; zf, zt = NFLOOR - ZP, ph + 0.008
    _hull(A, P + "/JackFloor", [[x, y, z] for y in (-hw, hw) for x, z in ((0, zf), (pd, zf), (pd, -ph), (c, -ph), (0, -ph - c))], body, pm)
    _hull(A, P + "/Top", [[x, y, z] for y in (-hw, hw) for x, z in ((0, zt), (pd, zt), (pd, ph), (c, ph), (0, ph + c))], body, pm)
    edges = [-hw] + sum([[y - pw, y + pw] for y in ys], []) + [hw]
    for k in range(0, len(edges), 2):
        a, b = edges[k], edges[k + 1]; ca = c if k else 0.0; cb = c if k < len(edges) - 2 else 0.0
        _hull(A, P + f"/Sep{k // 2}", [[x, y, z] for z in (-ph - 0.001, ph + 0.001) for x, y in ((0, a + ca), (c, a), (pd, a), (pd, b), (c, b), (0, b - cb))], body, pm)
    _solid(A, P + "/Back", (pd, -hw, zf), (JACK_DEEP, hw, zt), body, pm)
    for k, y in enumerate(ys):
        _vis(A, P + f"/PocketBack{k}", (pd - 0.001, y - pw, -ph), (pd, y + pw, ph), black, .0001)
        for n, dy, col, em in (("G", -0.004, (.1, .6, .2), (.4, 2.4, .6)), ("A", 0.004, (.7, .5, .1), (2.2, 1.4, .2))):
            _vis(A, P + f"/LED{n}{k}", (-0.0004, y + dy - 0.0012, ph + 0.0032), (0.0, y + dy + 0.0012, ph + 0.0050), A.mat("LED" + n, col, .3, 0, emissive=em), .0001)
    clear = A.mat("PlugClear", (.80, .84, .87), .15); gold = A.mat("ContactGold", (.90, .72, .25), .3, .9)
    pm_latch = A.pmat("latch_tab", MU_BOOT, MU_BOOT - 0.03, combine="min"); lx = PhysxSchema.PhysxMaterialAPI(pm_latch.GetPrim())
    lx.CreateCompliantContactStiffnessAttr(LATCH_K[0]); lx.CreateCompliantContactDampingAttr(LATCH_K[1])
    pms = (A.pmat("boot", MU_BOOT, MU_BOOT - 0.03, combine="min"), A.pmat("jacket", MU_JACKET, MU_JACKET - 0.05), pm_latch)
    zs = spec["plug"]["seat_xyz"][2]
    for k, col in zip(pt["others"], pt["colours"]):
        rgb = dict(COLOURS)[col]; C = ROOT + f"/Cables/C{k}"; A.xform(C, (pt["xs"][k], pt["face_y"], zs), 90.0)
        bm = A.mat(col + "Boot", tuple(min(1.0, v * 1.08) for v in rgb), .5)
        _vis(A, C + "/Plug", (0, -PLUG[1], -PLUG[2]), (PLUG[0], PLUG[1], PLUG[2]), clear)
        _cable(A, C, A.mat(col, rgb, .55), bm, bm, pms)
    G = PARTS["plug"]; prim = S.rigid(A, G, tuple(spec["plug"]["seat_xyz"]), 90.0, PLUG_MASS)
    m = UsdPhysics.MassAPI(prim); m.CreateCenterOfMassAttr(Gf.Vec3f(*PLUG_COM)); m.CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6, 3e-5, 3e-5))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(1.0)
    q = PLUG_CH; w, h, L = PLUG[1], PLUG[2], PLUG[0]
    _hull(A, G + "/PlugBody", _box((-0.0005, -w, -h), (L - q, w, h)) + _box((L - q, -w + q, -h + q), (L, w - q, h - q)), clear, A.pmat("rj45", MU_PLUG, MU_PLUG - 0.05))
    for k in range(8):
        _vis(A, G + f"/Pin{k}", (L - 0.008, -0.0048 + 0.0013 * k, h - 0.0008), (L - 0.002, -0.0042 + 0.0013 * k, h + 0.00005), gold, .0001)
    _cable(A, G, A.mat("CableBlue", (.10, .30, .80), .5), A.mat("BootBlue", (.12, .36, .88), .45), A.mat("LatchBlue", (.08, .26, .70), .45), pms)


def _stick_looks(A, P, mark):
    """A memory stick's looks in its own frame (origin = the middle of its lower edge, x along it); mark = its colour mark."""
    L, T, H = STICK
    _vis(A, P + "/PCB", (-L / 2, -0.0006, 0), (L / 2, 0.0006, H), A.mat("StickPCB", (.04, .22, .10), .45, .1))
    for k in range(8):
        for s in (-1, 1):
            A.box(P + f"/Chip{k}{'A' if s > 0 else 'B'}", (-0.056 + 0.016 * k, s * 0.0009, 0.014), (0.011, 0.0007, 0.010), A.mat("StickChip", (.05, .05, .06), .4), .0002)
    _vis(A, P + "/Contacts", (-L / 2 + 0.002, -0.00065, 0.0005), (L / 2 - 0.002, 0.00065, 0.0035), A.mat("StickGold", (.85, .68, .25), .25, .95), .0001)
    _vis(A, P + "/Frame", (-L / 2, -T / 2, H - 0.007), (L / 2, T / 2, H), A.mat("StickFrame", (.16, .17, .19), .45, .4))
    if mark is not None:
        look = A.mat("Mark%d%d%d" % tuple(int(99 * v) for v in mark), mark, .5)
        for s in (-1, 1):
            A.box(P + f"/MarkSide{s + 1}", (0, s * (T / 2 + 0.00005), H - 0.0035), (0.110, 0.0001, 0.005), look, .00002)
        A.box(P + "/MarkTop", (0, 0, H + 0.00005), (0.120, T - 0.0004, 0.0001), look, .00002)


def _rod(A, path, xs, y, zs, pm, offset):
    """An invisible collider: a rod with round ends along x, from xs[0] to xs[1], as thick as zs[0] to zs[1]."""
    L, r = xs[1] - xs[0], (zs[1] - zs[0]) / 2; c = UsdGeom.Capsule.Define(A.stage, path)
    c.CreateAxisAttr("X"); c.CreateRadiusAttr(r); c.CreateHeightAttr(L - 2 * r); c.CreateExtentAttr([(-L / 2, -r, -r), (L / 2, r, r)])
    UsdGeom.XformCommonAPI(c).SetTranslate(Gf.Vec3d(xs[0] + L / 2, y, zs[0] + r)); A.make_collider(c.GetPrim(), pm, offset); UsdGeom.Imageable(c).MakeInvisible()


def _lever_looks(A, P, look):
    """A lever in its own frame: origin at its outer foot, x outward; a body and a tab on top reaching outward. The tab
    collides as TAB_RODS rods side by side: on a box or a hull the solver took a light press of a prong narrower than the
    tab for a deep one from the side, and threw the tool against the next lever."""
    b, t = ((-LEV[0], -LEV[1] / 2, 0), (0, LEV[1] / 2, LEV[2])), ((-LEV[0], -LEV[1] / 2, LEV[2]), (TAB_OUT, LEV[1] / 2, LEV[2] + TAB_T))
    pm = A.pmat("latch_pom", .05, .04)
    _solid(A, P + "/Body", *b, look, pm, .0005, .0002); _vis(A, P + "/Tab", *t, look, .0005)
    (x0, y0, z0), (x1, y1, z1) = t; r = TAB_T / 2
    for k in range(TAB_RODS):
        _rod(A, P + f"/TabCol{k}", (x0, x1), y0 + r + (y1 - y0 - 2 * r) * k / (TAB_RODS - 1), (z0, z1), pm, .0002)


def add_slots(A, spec):
    """Four memory slots (static, lead-in chamfers on their grooves); three hold static neighbours with closed levers; the
    failed stick (red mark) is a rigid body in the fourth, its levers free bodies on sprung hinges."""
    st = A.stage; sl = spec["slots"]; L, W, H = SLOT; g = GROOVE_W; nx, ny = spec["node"]["center_xy"]
    black = A.mat("SlotBlack", (.04, .04, .045), .55); white = A.mat("LatchWhite", (.92, .92, .90), .5); pm = A.pmat("slot_pbt", .20, .15)
    pmst = A.pmat("stick_pcb", .5, .45); cols = []
    for k, x in enumerate(sl["xs"]):
        P = ROOT + f"/Slots/S{k}"; A.xform(P, (x, sl["y"], BT + BOARD_TOP), 90.0)
        for n, lo, hi, sg in (("WallA", (-L / 2, g / 2, 0), (L / 2, W / 2, H), -1), ("WallB", (-L / 2, -W / 2, 0), (L / 2, -g / 2, H), 1)):
            A.make_collider(A.chamfered_bar(P + "/" + n, lo, hi, 1, sg, SLOT_LEAD, True, black), pm, .0003)
        _solid(A, P + "/Floor", (-STICK[0] / 2 - LEV_GAP, -g / 2, 0), (STICK[0] / 2 + LEV_GAP, g / 2, H - STICK_IN), black, pm, .0002, .0003)
        if k == sl["failed"]:
            cols = [P + "/WallA", P + "/WallB", P + "/FloorCol"]
            continue
        N = P + "/Stick"; A.xform(N, (0, 0, H - STICK_IN)); _stick_looks(A, N, None)
        A.collider_box(N + "/Col", (0, 0, STICK[2] / 2), STICK, pmst, .0002)
        for key, side in (("A", 1), ("B", -1)):
            V = P + "/Lever" + key; A.xform(V, (side * pivot_x(), 0, H - 0.006), 0.0 if side > 0 else 180.0); _lever_looks(A, V, white)
    cx, cy = sl["center_xy"]; sd = spec["stand"]
    for part, xyz, yaw, mark in (("old_stick", (cx, cy, sl["seat_z"]), 90.0, (.80, .05, .04)), ("new_stick", (*sd["center_xy"], sd["stick_bottom_z"]), sd["yaw_deg"], (.10, .75, .20))):
        S.rigid(A, PARTS[part], xyz, yaw, STICK_MASS); _stick_looks(A, PARTS[part], mark)
        A.collider_box(PARTS[part] + "/Col", (0, 0, STICK[2] / 2), STICK, pmst, .0002)
    lv = spec["levers"]; k_deg = lv["torque_at_release_Nm"] / lv["release_deg"]                  # N m per deg, from closed
    for key, side in (("a", 1), ("b", -1)):
        PL = PARTS["lever_" + key]; lyaw = 90.0 if side > 0 else -90.0; p = (cx, cy + side * pivot_x(), lv["pivot_z"])
        lp = S.rigid(A, PL, p, lyaw, 0.02); UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(4e-6, 4e-6, 4e-6))
        _lever_looks(A, PL, white)
        UsdPhysics.FilteredPairsAPI.Apply(lp).CreateFilteredPairsRel().SetTargets([Sdf.Path(v) for v in [PARTS["old_stick"], PARTS["new_stick"]] + cols])
        jt = UsdPhysics.RevoluteJoint.Define(st, LEVER_J[key]); jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Y"); jt.CreateCollisionEnabledAttr(False)
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in p])); jt.CreateLocalRot0Attr().Set(_qz(lyaw))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateLowerLimitAttr(0.0); jt.CreateUpperLimitAttr(LEV_MAX)                # + about y = the top turns outward
        dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular"); dr.CreateTypeAttr("force")
        dr.CreateStiffnessAttr(float(k_deg)); dr.CreateDampingAttr(float(k_deg * 0.3)); dr.CreateTargetPositionAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim())


def add_header(A, spec):
    """The clear-CMOS header in its lane between a heatsink and a row of capacitors (static), its pins (visual), the cap."""
    h = spec["header"]; hx, hy = h["center_xy"]; zb = spec["node"]["board_top_z"]; zbase = h["base_top_z"]; P = ROOT + "/Header"
    pm = A.pmat("board_parts", .5, .45); alu = A.mat("SinkAlu", (.30, .32, .36), .35, .8); fin = A.mat("SinkFin", (.42, .44, .48), .3, .85)
    can = A.mat("CapCan", (.10, .12, .30), .35, .6); top = A.mat("CapTop", (.75, .76, .78), .3, .9)
    slo, shi = (hx + LANE / 2, hy - SINK[1] / 2, zb), (hx + LANE / 2 + SINK[0], hy + SINK[1] / 2, zb + SINK[2])
    _solid(A, P + "/Sink", slo, shi, alu, pm, .0003, .0003)
    for k in range(10):
        _vis(A, P + f"/Fin{k}", (slo[0] + 0.001, slo[1] + 0.003 + 0.006 * k, shi[2]), (shi[0] - 0.001, slo[1] + 0.005 + 0.006 * k, shi[2] + 0.0002), fin, .00005)
    for k in range(CAPS_N):
        cy, cx = hy + (k - (CAPS_N - 1) / 2) * 0.010, hx - LANE / 2 - CAPS_R
        _hull(A, P + f"/Can{k}", [[cx + x, cy + y, z] for x, y in _poly(CAPS_R, 20) for z in (zb, zb + CAPS_H)], can, pm)
        A.prism(P + f"/CanTop{k}", (cx, cy, zb + CAPS_H), CAPS_R - 0.0003, 0.0002, top, 24)
    _solid(A, P + "/Base", (hx - JBASE[0] / 2, hy - JBASE[1] / 2, zb), (hx + JBASE[0] / 2, hy + JBASE[1] / 2, zbase), A.mat("HeaderBlack", (.03, .03, .03), .5), A.pmat("header", .4, .35), .0002, .0003)
    for k, py in enumerate(h["pins_y"]):
        _vis(A, P + f"/Pin{k + 1}", (hx - PIN_W / 2, py - PIN_W / 2, zbase), (hx + PIN_W / 2, py + PIN_W / 2, zbase + PIN_UP), A.mat("PinGold", (.85, .68, .25), .25, .9), .0001)
    PC = PARTS["jumper"]; cp = S.rigid(A, PC, tuple(spec["jumper"]["pos"]), 0.0, JCAP_MASS); m = UsdPhysics.MassAPI(cp)
    m.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, JCAP[2] / 2)); m.CreateDiagonalInertiaAttr(Gf.Vec3f(1.1e-8, 7.0e-9, 5.2e-9))
    _hull(A, PC + "/Body", _box((-JCAP[0] / 2, -JCAP[1] / 2, 0.0), (JCAP[0] / 2, JCAP[1] / 2, JCAP[2])), A.mat("JumperYellow", (.95, .70, .05), .45), A.pmat("cap_plastic", JCAP_MU, JCAP_MU - 0.05), .0002)
    rb = PhysxSchema.PhysxRigidBodyAPI(cp); rb.CreateAngularDampingAttr(1.0); rb.CreateLinearDampingAttr(0.5)


def add_bench_parts(A, spec):
    """On the bench (static): the cable rest, the new stick's stand, the red bin; the cover's taped place (visual)."""
    r = spec["cable_rest"]; pm = A.pmat("bench_parts", .6, .5); grey = A.mat("RestGrey", (.45, .47, .50), .7)
    x, y = r["center_xy"]
    _solid(A, ROOT + "/CableRest/Block", (x - REST[1] / 2, y - REST[0] / 2, BT), (x + REST[1] / 2, y + REST[0] / 2, BT + REST[2]), grey, pm)
    sd = spec["stand"]; P = ROOT + "/StickStand"; A.xform(P, (*sd["center_xy"], BT), sd["yaw_deg"]); L, W, H, dp = STAND; g = GROOVE_W
    look = A.mat("StandBlue", (.10, .22, .42), .6)
    _solid(A, P + "/Base", (-L / 2, -W / 2, 0), (L / 2, W / 2, H - dp), look, pm)
    for n, lo, hi, sg in (("A", (-L / 2, g / 2, H - dp), (L / 2, W / 2, H), -1), ("B", (-L / 2, -W / 2, H - dp), (L / 2, -g / 2, H), 1)):
        A.make_collider(A.chamfered_bar(P + "/Wall" + n, lo, hi, 1, sg, 0.0015, True, look), pm, .0003)
    b = spec["bin"]; P = ROOT + "/RedBin"; A.xform(P, (*b["center_xy"], BT)); red = A.mat("BinRed", (.62, .10, .07), .5, .1); ix, iy = BIN_IN[0] / 2, BIN_IN[1] / 2; w = BIN_WALL
    for n, lo, hi in (("Floor", (-ix - w, -iy - w, 0), (ix + w, iy + w, BIN_FLOOR)), ("Xn", (-ix - w, -iy - w, 0), (-ix, iy + w, BIN_H)), ("Xp", (ix, -iy - w, 0), (ix + w, iy + w, BIN_H)),
                      ("Yn", (-ix, -iy - w, 0), (ix, -iy, BIN_H)), ("Yp", (-ix, iy, 0), (ix, iy + w, BIN_H))):
        _solid(A, P + "/" + n, lo, hi, red, pm, .001)
    tape = A.mat("RestTape", (.90, .70, .05), .6); rx, ry = REST_AREA; hx, hy = COVER[0] / 2 + 0.015, COVER[1] / 2 + 0.015
    for n, c, s in (("N", (rx, ry + hy), (2 * hx + 0.012, 0.012)), ("S", (rx, ry - hy), (2 * hx + 0.012, 0.012)), ("E", (rx + hx, ry), (0.012, 2 * hy)), ("W", (rx - hx, ry), (0.012, 2 * hy))):
        A.box(ROOT + "/TapeArea/" + n, (*c, BT + 0.0003), (*s, 0.0006), tape, .0001)


def add_screws(A, spec):
    """Two slotted captive screws, each the link of a fixed-base articulation: a revolute joint (z) whose drive (stiffness 0,
    damping, capped torque) is the thread's Coulomb friction, with a one-sided stop at the seat."""
    st = A.stage; sc = spec["screws"]; steel = A.mat("ScrewBlack", (.62, .60, .55), .35, .8); pm = A.pmat("screw_steel", .35, .30); zt = sc["head_top_z"]
    for k, (sx, sy) in enumerate(sc["xy"]):
        PM = MECH + f"/Screw{k}"; PL = PM + "/Head"; hy = sc["slot_yaw_deg"][k]; bz = zt - HEAD_H - 0.004
        root = UsdGeom.Xform.Define(st, PM); UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
        pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
        pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
        base = A.xform(PM + "/Base", (sx, sy, bz)).GetPrim(); UsdPhysics.RigidBodyAPI.Apply(base)
        mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
        fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([PM + "/Base"])
        fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(sx), float(sy), float(bz))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        hp = S.rigid(A, PL, (sx, sy, zt), hy, SCREW_MASS)                       # the head's yaw = its slot's (slot along local y)
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        w2, wc = SLOT_W / 2, SLOT_W / 2 + SLOT_CH
        for side in (-1, 1):                                                    # two half cheeses beside the slot, chamfered at its mouth
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            lo = [[side * w2, s * math.sqrt(HEAD_R ** 2 - w2 ** 2)] for s in (-1, 1)] + [p for p in arc if abs(p[0]) >= w2]
            hi = [[side * wc, s * math.sqrt(HEAD_R ** 2 - wc ** 2)] for s in (-1, 1)] + [p for p in arc if abs(p[0]) >= wc]
            _hull(A, PL + f"/Half{side + 1}", [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi], steel, pm)
        _hull(A, PL + "/SlotFloor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], A.mat("SlotDark", (.02, .02, .02), .7), pm)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread"); jt.CreateBody0Rel().SetTargets([PM + "/Base"]); jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, HEAD_H + 0.004)); jt.CreateLocalRot0Attr().Set(_qz(hy))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        lo, hi = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)                # seated: no turning the tightening way
        dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular"); dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0)
        dr.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); dr.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)


def add_cover(A, spec):
    """The cover: a flat plate (a rigid body, origin = its middle) with an open notch round each screw and a paper label (a
    collider named Label: the platform's seal check fails on it)."""
    c = spec["cover"]; PC = PARTS["cover"]; hx, hy, hz = (v / 2 for v in COVER)
    prim = S.rigid(A, PC, tuple(c["seat_xyz"]), 0.0, COVER_MASS); PhysxSchema.PhysxRigidBodyAPI(prim).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_steel", COVER_MU, COVER_MU - .05); look = A.mat("CoverSteel", (.66, .68, .71), .32, .85)
    _solid(A, PC + "/Core", (-NOTCH_X, -hy, -hz), (NOTCH_X, hy, hz), look, pm, .0001, .0003)
    for k, (x0, x1) in enumerate(((-hx, -NOTCH_X), (NOTCH_X, hx))):
        for n, y0, y1 in (("a", -hy, -NOTCH_Y), ("b", NOTCH_Y, hy)):
            _solid(A, PC + f"/Side{k}{n}", (x0, y0, -hz), (x1, y1, hz), look, pm, .0001, .0003)
    lx, ly = c["label"]["local_xy"]; w, d = LABEL
    A.make_collider(A.box(PC + "/Label", (lx, ly, hz + 0.0001), (w, d, 0.0002), A.mat("LabelPaper", (.93, .92, .86), .9), .00005), A.pmat("paper", .5, .45), .0002)
    ink = A.mat("LabelInk", (.1, .1, .12), .8)
    for i in range(4):
        A.box(PC + f"/Ink{i}", (lx - 0.004, ly + 0.0075 - 0.005 * i, hz + 0.00022), (w * (0.6 if i else 0.75), 0.0016, 0.00002), ink, .00001)


def _joint(stage, path, body, pos, rot, locked=(), limits=None, enabled=True, collide=True, pos1=(0.0, 0.0, 0.0)):
    """A D6 joint world -> body at the world pose (pos, rot): locked axes, limited axes {axis: (low, high)}."""
    j = UsdPhysics.Joint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)]); p = j.GetPrim()
    for ax in locked:
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    for ax, (lo, hi) in (limits or {}).items():
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(float(lo)); la.CreateHighAttr(float(hi))
    PhysxSchema.PhysxJointAPI.Apply(p)
    j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos])); j.CreateLocalRot0Attr(rot)
    j.CreateLocalPos1Attr(Gf.Vec3f(*pos1)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateCollisionEnabledAttr(collide); j.CreateJointEnabledAttr(enabled)
    return j


def _fixed(stage, path, body, pos, quat):
    j = UsdPhysics.FixedJoint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)])
    q = quat if isinstance(quat, Gf.Quatf) else Gf.Quatf(*[float(v) for v in quat])
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos])); j.CreateLocalRot0Attr().Set(q)
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return j


def _spring(j, k, d, target):
    dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "transZ"); dr.CreateTypeAttr("force")
    dr.CreateStiffnessAttr(float(k)); dr.CreateDampingAttr(float(d)); dr.CreateTargetPositionAttr(float(target))


def _jack_hold(stage, path, pos, rot):
    j = _joint(stage, path, PARTS["plug"], pos, rot, limits={"transX": (0.0, 0.020)}); j.CreateBreakForceAttr(LOCK_N); j.CreateBreakTorqueAttr(LOCK_N)


def post_build(H, spec):
    """The declared joints that hold the parts at the start (the screws and the levers' hinges are built with them)."""
    stage = H["stage"]
    _jack_hold(stage, HOLD_J, spec["plug"]["seat_xyz"], _qz(90.0))
    _fixed(stage, CLAMP_J, PARTS["cover"], spec["cover"]["seat_xyz"], _qz(0.0))
    sl = spec["slots"]; seat = (*sl["center_xy"], sl["seat_z"]); rots = ("rotX", "rotY", "rotZ")
    _joint(stage, LOCK_J, PARTS["old_stick"], seat, _qz(90.0), locked=("transX", "transY", "transZ") + rots, collide=False)
    _spring(_joint(stage, EJECT_J, PARTS["old_stick"], seat, _qz(90.0), locked=("transX", "transY") + rots, enabled=False, collide=False), 400.0, 4.0, POP + 0.0005)
    _spring(_joint(stage, INSERT_J, PARTS["new_stick"], seat, _qz(90.0), enabled=False), spec["insert"]["force_N"] / INSERT_UP, 20.0, INSERT_UP)
    g = _fixed(stage, GRIP_J, PARTS["jumper"], spec["jumper"]["pos"], _qz(0.0)); g.CreateCollisionEnabledAttr(False)
    g.CreateBreakForceAttr(float(spec["jumper"]["grip_N"])); g.CreateBreakTorqueAttr(1.0e6)      # the force alone decides: PhysX takes this torque about the world's origin
    return {"mechanisms": MECH}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
NAMES = [("/Jack/JackFloor", "jack floor"), ("/Node/", "node"), ("/Slots/", "other sticks"), ("/Header/", "header"), ("/Cables/", "other cables"),
         ("/CableRest/", "cable rest"), ("/StickStand/", "stand"), ("/RedBin/", "red bin"), ("/Bench/", "bench")]


def name_of(p):
    if "/Mech/Screw" in p: return "screw" + p.split("/Mech/Screw")[1][0]
    return next((n for key, n in NAMES if key in p), None)


def plug_geom(spec, st):
    """The plug from its seat: how far out of the jack (toward -y), up, sideways, its tilt; its latch pad and its cable."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); s = spec["plug"]["seat_xyz"]
    x0, x1, hw, z0, z1 = LATCH; c0, c1, ch = CABLE
    return {"p": p, "R": R, "out": float(s[1] - p[1]), "up": float(p[2] - s[2]), "side": float(p[0] - s[0]), "tilt": _tilt(R),
            "latch": [p + R @ np.array([x, 0.0, z1]) for x in (x0, x1)], "cable": [p + R @ np.array([x, 0.0, 0.0]) for x in (c0, c1)]}


def stick_geom(spec, st):
    """A memory stick from its seat in the failed stick's slot: up, along, across (m), its tilt and its yaw off the slot (deg,
    either way round), its middle and its lowest corner."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); s = spec["slots"]; cx, cy = s["center_xy"]
    dy = (_yaw(st["quat_wxyz"]) - s["yaw_deg"] + 90.0) % 180.0 - 90.0
    low = min(float((p + R @ np.array([a * STICK[0] / 2, b * STICK[1] / 2, z]))[2]) for a in (-1, 1) for b in (-1, 1) for z in (0.0, STICK[2]))
    return {"up": float(p[2] - s["seat_z"]), "along": float(p[1] - cy), "across": float(p[0] - cx), "tilt": _tilt(R), "yaw": abs(dy),
            "mid": p + R @ np.array([0.0, 0.0, STICK[2] / 2]), "low": low}


def cap_geom(spec, st):
    """The jumper cap: its turn from the header's line, its tilt, its bottom above the header's base, its middle's distance
    from pins 2-3's middle. It looks the same upside down, and counts so."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); h = spec["header"]; t = h["target_xy"]; tilt = _tilt(R)
    return {"c": c, "R": R, "turn": math.degrees(math.atan2(abs(R[0, 1]), abs(R[1, 1]))), "tilt": min(tilt, 180.0 - tilt), "up": float(c[2] + min(0.0, R[2, 2]) * JCAP[2] - h["base_top_z"]),
            "to_target": float(math.hypot(c[0] - t[0], c[1] - t[1]))}


def cover_geom(spec, st):
    """The cover from its seat: mm sideways and up, tilt and yaw (deg, either way round)."""
    p = np.asarray(st["pos"], float); s = spec["cover"]["seat_xyz"]; dy = (_yaw(st["quat_wxyz"]) + 90.0) % 180.0 - 90.0
    return {"xy_mm": 1000 * math.hypot(p[0] - s[0], p[1] - s[1]), "z_mm": 1000 * float(p[2] - s[2]), "tilt_deg": _tilt(_R(st["quat_wxyz"])), "yaw_deg": abs(dy)}


def cover_seated(g):
    return all(abs(g[k]) <= SEAT_TOL[k] for k in SEAT_TOL)


def lever_deg(env, key):
    return _tilt(_R(env.part_state("lever_" + key)["quat_wxyz"]))


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise from above), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _st(env):
    st = getattr(env, "_node", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=MECH + f"/Screw{k}/Head", name=f"node_screw{k}"); h.initialize(); heads.append(h)
        st = env._node = {"heads": heads, "prev": [_yaw(h.get_world_pose()[1]) for h in heads], "acc": [0.0, 0.0], "max": [0.0, 0.0],
                          "pressed": False, "loose": False, "out": False, "latched": True, "hold": HOLD_J, "n_hold": 0, "jack_max": 0.0,
                          "pose": None, "step": None, "sum": 0.0, "tick": 0.0, "f": 0.0, "jf": 0.0,
                          "clamp": CLAMP_J, "clamped": True, "opened": False, "n_clamp": 0,
                          "released": False, "free": False, "old_out": False, "insert": False, "home": False,
                          "cap_free": False, "cap_off": False, "changes": []}
    return st


def _change(env, st, path, what):
    st["changes"].append({"joint": path, "change": what, "t": round(float(env.world.current_time), 4)})


def _enable(env, st, path, on, why):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on)); _change(env, st, path, f"jointEnabled -> {bool(on)} ({why})")


def _levers_to(env, st, deg, why):
    for p in LEVER_J.values():
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(p), "angular").GetTargetPositionAttr().Set(float(deg)); _change(env, st, p, f"spring toward {deg:.0f} deg ({why})")


def on_contact_wants(n0, n1):
    return "plug" in (n0, n1) and any(n.startswith("tool:") or n.startswith("robot:") for n in (n0, n1))


def on_contact(env, n0, n1, pts, friction=None):
    """The robot's and its tools' push on the blue plug's latch pad: the normal impulses of their contact points on the pad's
    top, summed per physics step; the largest step of each 1/30 s."""
    from robodiy_sim.env import DT
    st = _st(env)
    if st["pose"] is None:
        return
    k = int(env.world.current_time_step_index)
    if k != st["step"]:
        st["tick"] = max(st["tick"], st["sum"]); st["sum"] = 0.0; st["step"] = k
    p, R = st["pose"]; x0, x1, hw, z0, z1 = LATCH
    for pos, imp in pts:
        v = R.T @ (np.asarray(pos, float) - p)
        if x0 - 0.001 <= v[0] <= x1 + 0.001 and abs(v[1]) <= hw + 0.001 and v[2] >= z0 + 0.0005:
            st["sum"] += abs(float((R.T @ np.asarray(imp, float))[2])) / DT


def _update_plug(env, st, sp):
    from robodiy_sim.env import LOG_EVERY
    ps = env.part_state("plug"); g = plug_geom(sp, ps); st["pose"] = (g["p"], g["R"])
    f = max(st["tick"], st["sum"]); st["tick"] = st["sum"] = 0.0; st["step"] = None
    v = env.contact_tick.get("jack floor|plug"); jf = float(np.linalg.norm(v["net"])) / LOG_EVERY if v else 0.0      # the push, as `N` in the trace
    st["jack_max"] = max(st["jack_max"], jf); st["f"], st["jf"] = f, jf
    if not st["loose"]:
        want = f >= PRESS_N
        if want != st["pressed"]:
            st["pressed"] = want
            UsdPhysics.Joint(env.stage.GetPrimAtPath(st["hold"])).GetBreakForceAttr().Set(float(sp["plug"]["grip_N"]) if want else LOCK_N)
            _change(env, st, st["hold"], "breakForce -> " + ("the hidden grip (latch pressed)" if want else "1e4 N (latch let go)"))
        if g["out"] > LOOSE_OUT:
            st["loose"] = True; st["latched"] = False
            env.event("plug_loose", label="the plug is loose in its jack")
    else:
        st["pressed"] = f >= PRESS_N
        if not st["pressed"] and g["out"] <= CLICK_OUT and abs(g["side"]) < 0.001 and abs(g["up"]) < 0.0015 and g["tilt"] < 4.0:
            st["n_hold"] += 1; st["hold"] = f"{HOLD_J}_{st['n_hold']}"                    # pushed home with its latch free: it clicks
            _jack_hold(env.stage, st["hold"], g["p"], Gf.Quatf(*[float(v) for v in ps["quat_wxyz"]]))
            _change(env, st, st["hold"], "made (the plug pushed home, its latch free)")
            st["loose"] = False; st["latched"] = True
            env.event("plug_latched", out_mm=round(1000 * g["out"], 2), label="the plug's latch clicks")
    if not st["out"] and g["out"] > CLEAR_OUT:
        st["out"] = True; env.event("plug_out", label="the blue plug is out of its jack")
    return g


def _update_cover(env, st, sp, plug_out):
    for k, h in enumerate(st["heads"]):
        y = _yaw(h.get_world_pose()[1]); st["acc"][k] += (y - st["prev"][k] + 180.0) % 360.0 - 180.0; st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(sp, k) * st["acc"][k])
    a = [hand_sign(sp, k) * st["acc"][k] for k in range(2)]; c = env.part_state("cover"); g = cover_geom(sp, c)
    if st["clamped"] and plug_out > CLEAR_OUT and all(v >= LOOSE_DEG for v in a):
        _enable(env, st, st["clamp"], False, "plug out, both screws loosened a full turn"); st["clamped"] = False; st["opened"] = True
        env.event("cover_released", screws_deg=[round(v, 1) for v in a], label="declared: the plug is out and both screws are loose: the cover is free")
    elif not st["clamped"] and all(v <= TIGHT_DEG for v in a) and cover_seated(g):
        st["n_clamp"] += 1; st["clamp"] = f"{CLAMP_J}_{st['n_clamp']}"; st["clamped"] = True
        _fixed(env.stage, st["clamp"], PARTS["cover"], c["pos"], c["quat_wxyz"]); _change(env, st, st["clamp"], "made (cover seated, both screws tight)")
        env.event("cover_held", label="declared: the cover is seated and both screws are tight")
    return a, g


def _update_memory(env, st, sp):
    a, b = lever_deg(env, "a"), lever_deg(env, "b"); rel = sp["levers"]["release_deg"]
    old, new = (stick_geom(sp, env.part_state(k)) for k in ("old_stick", "new_stick"))
    if not st["released"] and a >= rel and b >= rel:
        st["released"] = True; why = "both levers open"
        _enable(env, st, LOCK_J, False, why); _enable(env, st, EJECT_J, True, why); _levers_to(env, st, LEV_OPEN, why)
        env.event("old_stick_released", levers_deg=[round(a, 1), round(b, 1)], label="both levers open: the failed stick pops up")
    if st["released"] and not st["free"] and old["up"] >= FREE_AT:
        st["free"] = True; _enable(env, st, EJECT_J, False, "the failed stick lifted 6 mm")
    if st["free"] and not st["old_out"] and (old["up"] >= STICK_IN + 0.010 or math.hypot(old["along"], old["across"]) >= 0.030):
        st["old_out"] = True; env.event("old_stick_out", label="the failed stick is out of its slot")
    if st["old_out"] and not st["home"]:
        near = abs(new["along"]) * 1000 <= SNAP["along_mm"] and abs(new["across"]) * 1000 <= SNAP["across_mm"] and new["yaw"] < 3.0
        on = near and new["up"] < INSERT_UP + (0.0002 if st["insert"] else 0.0)      # however it leans: the contacts push back (a leaning stick dropped home by its own weight)
        if on != st["insert"]:
            st["insert"] = on; _enable(env, st, INSERT_J, on, "the new stick on the slot's contacts" if on else "off the slot's contacts")
        if near and new["up"] * 1000 <= SNAP["up_mm"] and new["tilt"] <= SNAP["tilt_deg"] and new["yaw"] <= SNAP["yaw_deg"]:
            st["home"] = True; st["insert"] = False; s = env.part_state("new_stick"); why = "the new stick pressed home"
            _enable(env, st, INSERT_J, False, why); _levers_to(env, st, 0.0, why)
            _fixed(env.stage, LATCH_J, PARTS["new_stick"], s["pos"], s["quat_wxyz"]); _change(env, st, LATCH_J, f"made ({why})")
            env.event("new_stick_latched", up_mm=round(1000 * new["up"], 2), label="the new stick is home: both levers snap shut")
    return a, b, old, new


def extra_state(env):
    """30 Hz. Plug: plug_out_mm (out of its jack, toward -y), latch_N (push on its latch pad), plug_latched, jack_floor_N (its push on the jack's floor).
    Cover: screw_deg (loosened so far, whatever the thread hand), cover_held, cover_opened (it was free once), cover_xy_mm /
    cover_z_mm / cover_tilt_deg / cover_yaw_deg from its seat. Memory: lever_a_deg / lever_b_deg, old_released, old_out,
    old_mid_xyz, old_low_z, new_latched, new_up_mm, new_tilt_deg. Jumper: cap_off_pins (latched: 6.5 mm above the base),
    cap_target_mm, cap_up_mm, cap_turn_deg, cap_tilt_deg. The declared mechanisms are switched here."""
    st = _st(env); sp = env.spec
    p = _update_plug(env, st, sp); sd, c = _update_cover(env, st, sp, p["out"]); a, b, old, new = _update_memory(env, st, sp)
    j = cap_geom(sp, env.part_state("jumper"))
    if not st["cap_off"] and j["up"] * 1000 > ON_TOL["off_mm"]:
        st["cap_off"] = True; env.event("jumper_off_pins", label="the jumper cap is off the pins")
    return {"plug_out_mm": round(1000 * p["out"], 2), "plug_latched": bool(st["latched"]), "latch_N": round(st["f"], 2), "jack_floor_N": round(st["jf"], 2),
            "screw_deg": [round(v, 2) for v in sd], "cover_held": bool(st["clamped"]), "cover_opened": bool(st["opened"]), **{"cover_" + k: round(v, 3) for k, v in c.items()},
            "lever_a_deg": round(a, 2), "lever_b_deg": round(b, 2), "old_released": bool(st["released"]), "old_out": bool(st["old_out"]),
            "old_mid_xyz": np.round(old["mid"], 5).tolist(), "old_low_z": round(old["low"], 5), "new_latched": bool(st["home"]),
            "new_up_mm": round(1000 * new["up"], 3), "new_tilt_deg": round(new["tilt"], 2), "cap_off_pins": bool(st["cap_off"]),
            "cap_target_mm": round(1000 * j["to_target"], 3), "cap_up_mm": round(1000 * j["up"], 3), "cap_turn_deg": round(j["turn"], 2), "cap_tilt_deg": round(j["tilt"], 2)}


def audit_extra(env):
    st = getattr(env, "_node", None) or {}
    return {"declared_joint_changes": st.get("changes", []), "jack_floor_max_N": round(float(st.get("jack_max", 0.0)), 2),
            "note": "the mechanisms under /World/Cell/Mech (see card.md) are switched by the runtime hook from measured states only. No pose writes."}


def hud(env):
    st = getattr(env, "_node", None)
    if st is None:
        return ""
    a = [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]
    return (f"Measured: plug {'latched' if st['latched'] else 'out' if st['out'] else 'loose'} · screws {a[0]:+.0f}° / {a[1]:+.0f}° · cover {'held' if st['clamped'] else 'free'} · "
            f"new stick {'latched' if st['home'] else 'not in'}")


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def privileged_observation(env):
    sp = env.spec; st = _st(env); r = lambda v, n=5: np.round(np.asarray(v, float), n).tolist()   # noqa: E731
    pose = lambda k: {"pos": r(env.part_state(k)["pos"]), "quat_wxyz": r(env.part_state(k)["quat_wxyz"])}   # noqa: E731
    g = plug_geom(sp, env.part_state("plug")); old, new = (stick_geom(sp, env.part_state(k)) for k in ("old_stick", "new_stick")); j = cap_geom(sp, env.part_state("jumper"))
    tabs = {}
    for key, side in (("a", "+y"), ("b", "-y")):
        ls = env.part_state("lever_" + key)
        tabs[key] = {"open_deg": round(lever_deg(env, key), 2), "tab_top_xyz": r(np.asarray(ls["pos"]) + _R(ls["quat_wxyz"]) @ np.array([TAB_OUT - 0.003, 0.0, LEV[2] + TAB_T])), "end": side}
    heads = []
    for k, h in enumerate(st["heads"]):
        p, q = h.get_world_pose()
        heads.append({"head_top_center_xyz": r(p), "slot_yaw_deg": round(_yaw(q), 2), "head_diameter_m": 2 * HEAD_R, "slot_width_m": SLOT_W, "slot_depth_m": SLOT_D,
                      "turned_deg": round(st["acc"][k], 1), "note": "the slot runs along slot_yaw_deg + 90 deg; turned_deg: head rotation since the start, counter-clockwise from above positive; the thread hand is not reported"})
    x0, x1, hw, z0, z1 = LATCH; size = {"size_m": list(STICK), "mass_kg": STICK_MASS}
    objs = {"plug": {**pose("plug"), "yaw_deg": round(_yaw(env.part_state("plug")["quat_wxyz"]), 2), "out_m": round(g["out"], 5), "latched": bool(st["latched"]),
                     "plug_m": [PLUG[0], 2 * PLUG[1], 2 * PLUG[2]], "boot_m": {"long": BOOT[0], "at_jack": BOOT[1], "at_tail": BOOT[2]},
                     "latch": {"ends_xyz": [r(v) for v in g["latch"]], "top_z": round(float(np.mean([v[2] for v in g["latch"]])), 5), "half_width_m": hw, "push_N": round(st["f"], 2), "pressed": bool(st["pressed"])},
                     "cable": {"ends_xyz": [r(v) for v in g["cable"]], "half_thick_m": CABLE[2]},
                     "note": "pos = the port's axis at the jack's face while seated; local x into the jack: the plug 15 mm in it, the boot 24.5 mm outside, then 50 mm of straight cable"},
            "cover": {**pose("cover"), "size_m": list(COVER), "mass_kg": COVER_MASS, "note": "pos = its middle; a 60 x 25 mm paper label (long side along x) on its top, not sealable; its spot is not reported"},
            "old_stick": {**pose("old_stick"), **size, "up_m": round(old["up"], 5), "note": "the failed stick (red mark); pos = the middle of its lower edge, local x along it"},
            "new_stick": {**pose("new_stick"), **size, "yaw_deg": round(_yaw(env.part_state("new_stick")["quat_wxyz"]), 2), "up_m": round(new["up"], 5), "note": "the new stick (green mark)"},
            "levers": tabs,
            "jumper": {**pose("jumper"), "size_m": list(JCAP), "mass_kg": JCAP_MASS, "bottom_above_base_m": round(j["up"], 6), "off_target_m": round(j["to_target"], 6), "note": "pos = its bottom's middle; its long side along y"}}
    n, pt, sl, h = sp["node"], sp["ports"], sp["slots"], sp["header"]
    fx = {"node": {**n, "wall_m": WALL, "cover_seat_xyz": sp["cover"]["seat_xyz"], "cover_play_m": PLAY, "recess_m": RECESS}, "cover_rest_area_xy": sp["cover"]["rest_xy"], "screws": heads,
          "ports": {k: pt[k] for k in ("face_y", "xs", "z", "pitch", "blue")}, "plug_seat_xyz": sp["plug"]["seat_xyz"], "jack_floor_N": round(st["jf"], 2), "jack_floor_limit_N": JACK_LIMIT_N,
          "cable_rest": sp["cable_rest"],
          "slots": {**sl, "size_m": list(SLOT), "pitch_m": SLOT_PITCH, "note": "slots along y, all filled; the failed stick's slot is number 'failed'; seat_z = a seated stick's lower edge"},
          "stand": sp["stand"], "red_bin": sp["bin"], "header": h, "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "state": {"cover_held": bool(st["clamped"]), "old_released": bool(st["released"]), "old_free": bool(st["free"]), "new_latched": bool(st["home"])},
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "further_up": "21 wide, 24 thick", "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "node_top": ((0.52, -0.02, BT + 0.62), (0.50, 0.00, BT + 0.02), 26.0),         # from above, into the node
        "ports": ((0.33, -0.40, BT + 0.16), (0.46, -0.19, BT + 0.02), 32.0),           # the network ports in the near side wall
        "bench": ((0.72, -0.62, BT + 0.45), (0.40, -0.32, BT + 0.01), 26.0),           # the cable rest and the new stick's stand
        "far_bench": ((0.72, 0.85, BT + 0.55), (0.30, 0.36, BT + 0.01), 22.0),         # the red bin and the cover's place
        "header": ((0.47, -0.21, BT + 0.20), (0.555, -0.085, BT + 0.012), 45.0),       # the jumper header, over the near wall
    }
