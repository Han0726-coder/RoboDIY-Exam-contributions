"""Scene module of the RoboDIY Exam task service-the-control-panel (long-running, hard).

A machine's control unit (a low steel enclosure, 260 x 320 x 66 mm, on an ESD bench) has a dead battery, a blown fuse and
a wrong address. Under its flush lid (two slotted screws of hidden thread hands, a paper label with the address on top)
stand five stations: a fuse box with a crowded field of blade fuses, a circuit board with a coin-cell holder and a tray
for the spent cell, a module with four address switches, a narrow slot between two tall blocks with a keyed socket at its
bottom, and a module with three recessed service caps, one of which operates the reset. On the bench: a card with three spare
fuses, the connector, a scrap bin and a marked rest area for the lid.

The mechanisms are those of valve-service-with-vent-plug (screws, clamp), replace-the-blown-blade-fuse, swap-the-coin-cell,
set-the-dip-switches, refit-keyed-control-box (keyed connector) and reset-button-in-a-pinhole.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788; the enclosure stands
square to the world. Everything a tool or a part can touch is a real PhysX collider; the bay around the cell is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * Screw0, Screw1: links of fixed-base articulations, a revolute joint with a Coulomb friction torque and a one-sided stop
    at the seat (hidden: each thread hand, the friction torque). Overload cracks the insert boss;
  * LidClamp: a fixed joint world -> lid, released only while both screws are backed out >= 1 turn; made again when the lid
    lies on its seat and both screws are back within 30 deg of their seat;
  * PinDetent: socket contacts on a short axial slide, snapping home under axial load;
  * FuseGrip: a breakable joint that resists only the blown fuse's pull-out (hidden force);
  * ClipSpring: the coin-cell clip's pad on a prismatic spring (hidden force);
  * Slide1..4: the switch knobs on 4 mm slides with a detent spring (hidden force; their depth is hidden too);
  * ButtonSlide and TestLeaf slides: a deeper reset dome and two spring test contacts (hidden assignment and depths).
The controller logic (extra_state) starts the controller when the button has been held in for 3 s while the right fuse,
the new cell, the switches and the connector are all in place; a green lamp (visual) then lights.
"""
import math
from collections import deque

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "service-the-control-panel"
TITLE = "Control panel service: fuse, battery, switches, plug and reset"
GOAL = ("Service the control unit: open its lid, replace the blown fuse and the dead coin cell, set the address switches to "
        "the lid's label, plug the connector in, restart the controller with its reset button, then close the lid and "
        "screw it down again.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 72000
FOOTER = ("Tool change and 3D print = assumed black-box service · screws, lid clamp, fuse grip, socket detent, cell clip, switch detents, service plungers and reset "
          "button = declared joints (hidden forces and depths)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 7 prints). Hidden: thread hands, forces, depths, the socket's key side and the working service well."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.80, 1.50), (0.40, 0.02, 0.82), 28.0)
PIP_OFF = (0.13, -0.15, 0.16)
PIP_FOCAL = 45.0
M = ROOT + "/Mech"
PARTS = {"lid": ROOT + "/Lid", "blown_fuse": ROOT + "/BlownFuse", "spare_1": ROOT + "/Spare1", "spare_2": ROOT + "/Spare2",
         "spare_3": ROOT + "/Spare3", "old_cell": ROOT + "/OldCell", "new_cell": ROOT + "/NewCell",
         "connector": ROOT + "/Connector", "clip": M + "/ClipPad"}
SEALABLE = {k: k == "lid" for k in PARTS}
DECLARED_JOINTS = [M + "/"]  # includes PinDetent, ButtonSlide and the two TestLeaf slides
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True  # include face friction in the moment about a screw axis
IK_SMOOTH = True

# ---- enclosure, lid, screws
ENC = (0.260, 0.320, 0.066)                   # outer x, y, height
WALL, FLOOR_T = 0.004, 0.004
F = BT + FLOOR_T                              # the enclosure's inner floor
RIM = BT + ENC[2]
LID_GAP, LID_T = 0.0015, 0.004                # side play of the lid in the rim, its thickness (its top is level with the rim)
LID = (ENC[0] - 2 * WALL - 2 * LID_GAP, ENC[1] - 2 * WALL - 2 * LID_GAP)
LEDGE_W = 0.010
SCREW_Y = 0.145                               # the screws, at (0, +-SCREW_Y) in the enclosure
LID_NOTCH = (0.007, 0.138)                    # the lid's open notch round each screw: half width (x), its inner end (y)
HEAD_R, HEAD_H = 0.0050, 0.005                # slotted cheese head
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003
LOOSE_DEG, TIGHT_DEG = 360.0, 30.0
LABEL = (0.070, 0.034)                        # the address label on the lid (paper: not sealable)
REST_XY = (0.42, 0.43)                        # marked lid rest area on the bench
# ---- fuse box (blade fuses: head thickness x, width y, height; blade block)
FUSE_LOCAL = (-0.070, 0.092)
FHEAD, BLADE = (0.0051, 0.0191, 0.0120), (0.0040, 0.0150, 0.0065)
FUSE_MASS, FUSE_I = 0.020, 1e-5
POCKET, CHAMFER = (0.0046, 0.0156, 0.0080), 0.0008
COLS, ROWS, COL_PITCH, ROW_PITCH = 5, 3, FHEAD[0] + 0.0015, FHEAD[1] + 0.0040
RIM_GAP, RIM_T, RIM_H = 0.0040, 0.003, 0.008
FUSE_BOX, DECK_H = (0.030, 0.044), 0.036      # half size; its deck above the enclosure's floor
RATINGS = [5.0, 7.5, 10.0, 15.0, 20.0, 25.0, 30.0]
COLORS = {5.0: (.80, .66, .45), 7.5: (.42, .24, .10), 10.0: (.72, .06, .05), 15.0: (.08, .26, .75),
          20.0: (.92, .76, .08), 25.0: (.86, .86, .84), 30.0: (.12, .55, .18)}
COLOR_NAMES = {5.0: "tan", 7.5: "brown", 10.0: "red", 15.0: "blue", 20.0: "yellow", 25.0: "white", 30.0: "green"}
CARD, CARD_SLOTS = (0.110, 0.034, 0.024), (-0.032, 0.0, 0.032)
BIN = {"inner": (0.090, 0.070), "wall_h": 0.036, "wall_t": 0.003, "floor_t": 0.003}
# ---- coin cell (holder frame: its centre; open at +x)
CELL_LOCAL = (-0.060, -0.030)
BOARD = ((-0.036, 0.050), (-0.046, 0.018), 0.0016)   # the circuit board: x range, y range, thickness
STANDOFF = 0.008
POCKET_R, WALL_R, WALL_H = 0.0103, 0.0120, 0.0050
LIP_R, LIP_Z0, NOTCH_DEG = 0.0088, 0.0037, 12.0
CELL_R, CELL_T, CELL_MASS, CELL_MU = 0.010, 0.0032, 0.010, 0.10
PAD = (-0.0045, 0.0005, 0.0030, 0.0070, 0.0020)       # the clip's pad: x0, x1 (before its chamfer), y0, y1, thickness (clear of the lip)
PAD_CHAMFER, PAD_DROP, PAD_TRAVEL = (0.0030, 0.0015), 0.0004, 0.0035
NEW_OFF = (0.030, -0.025)
COIL = ((-0.0335, -0.0155), 0.012, 0.022)     # a tall coil close behind the holder: x range, half y, height above the board
CELL_TRAY = ((0.0510, 0.0850), 0.022, 0.0015, 0.013)  # spent-cell tray past the board's +x edge: x range, half y, floor, wall top
# ---- address switches
DIP_LOCAL, DIP_BODY = (0.066, -0.020), (0.044, 0.036, 0.030)
N_SW, PITCH, WIN_X = 4, 0.006, 0.0030
KNOB, TRAVEL, GAP = (0.0024, 0.0016, 0.0025), 0.004, 0.0024
WIN_Y, MARGIN, LIFT, KNOB_MASS = KNOB[1] + TRAVEL + 2 * GAP, 0.0025, 0.0002, 0.010
# ---- keyed connector in the slot between two tall blocks
PLUG_LOCAL = (0.055, 0.092)
BLOCK = (0.068, 0.026, 0.052)                 # each block (x, y, height); the slot between them is SLOT_GAP wide (y)
SLOT_GAP = 0.016
SOCK_H, SOCK_CAV = 0.014, (0.0248, 0.0128, 0.010)
PLUG = (0.024, 0.012, 0.022)
PLUG_REST = 0.0003                            # the body's and the ribs' colliders are this much smaller and have this rest offset: faces as drawn, edges round by it;
#                                               a thin tool pressed hard on the light plug sinks in a little, and once it is inside a collider it is pushed out sideways
PLUG_COM, PLUG_I = (0.0, -0.00014, -0.00021), (7.11e-7, 1.273e-6, 9.00e-7)   # of the plug's outer shape at 15 g (its colliders overlap)
KEY = {"rib_w": 0.0020, "rib_protrusion": 0.0016, "rib_top_below_mouth": 0.0020, "groove_w": 0.0044, "groove_depth": 0.0019}
# ---- reset button
RST_LOCAL, RST_BODY = (0.060, -0.095), (0.040, 0.040, 0.050)
HOLE_R, SINK_R, SINK_H = 0.0027, 0.0042, 0.0010
WELL_PITCH = .013
BTN_R, BTN_H, BTN_TRAVEL, BTN_SPRING = 0.0022, 0.0030, 0.0006, 5000.0
HOLD_S, PRESSED_MM = 3.0, 0.45
LAP = 0.0025                                  # flush colliders reach this far into each other (no seam that a thin tool can enter)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: float(rng.uniform(a, b))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    ex, ey = 0.50 + j(.015), 0.00 + j(.012)
    at = lambda loc, s: r5([ex + loc[0] + j(s), ey + loc[1] + j(s)])   # noqa: E731   (a station: its place in the enclosure +- s)
    fxy, cxy, dxy, pxy, rxy = at(FUSE_LOCAL, .003), at(CELL_LOCAL, .003), at(DIP_LOCAL, .003), at(PLUG_LOCAL, .003), at(RST_LOCAL, .003)
    # lid and screws
    label_xy = [j(.045), j(.060)]
    slots, torque = [j(90.), j(90.)], u(.35, .60)
    hands = ["left" if rng.random() < 0.5 else "right" for _ in range(2)]
    # the address: neither all ON nor all OFF; at least 3 switches start at the other setting
    code = [int(b) for b in rng.integers(0, 2, N_SW)]
    while sum(code) in (0, N_SW):
        code = [int(b) for b in rng.integers(0, 2, N_SW)]
    keep = int(rng.integers(0, N_SW + 1))
    start = [c if k == keep else 1 - c for k, c in enumerate(code)]
    # fuses
    fyaw = j(3.0)
    row, col = int(rng.integers(0, ROWS)), int(rng.integers(1, COLS - 1))
    grid = [[float(rng.choice(RATINGS)) for _ in range(COLS)] for _ in range(ROWS)]
    blown = float(rng.choice([7.5, 10.0, 15.0, 20.0])); grid[row][col] = blown
    others = [r for r in RATINGS if r != blown]; rng.shuffle(others)
    spares = [blown, float(others[0]), float(others[1])]; rng.shuffle(spares)
    pull_N = u(15., 35.)
    sockets = []
    for r in range(ROWS):
        for c in range(COLS):
            lx, ly = (c - (COLS - 1) / 2) * COL_PITCH, (r - (ROWS - 1) / 2) * ROW_PITCH
            wx, wy = _rot(fyaw, lx, ly)
            sockets.append({"row": r, "col": c, "local_xy": r5([lx, ly]), "xy": r5([fxy[0] + wx, fxy[1] + wy]), "rating_A": grid[r][c]})
    # on the bench
    card_xy, card_yaw = r5([0.38 + j(.015), -0.31 + j(.015)]), j(5.)
    bin_xy = r5([0.56 + j(.015), -0.31 + j(.015)])
    plug_xy, plug_yaw = r5([0.21 + j(.015), -0.33 + j(.015)]), j(25.)
    cards = []
    for k, sx in enumerate(CARD_SLOTS):
        wx, wy = _rot(card_yaw, sx, 0.0)
        cards.append({"slot": k + 1, "xy": r5([card_xy[0] + wx, card_xy[1] + wy]), "rating_A": spares[k], "part": f"spare_{k + 1}"})
    new_off = [NEW_OFF[0] + j(.003), NEW_OFF[1] + j(.003)]
    clip_N, knob_depth, detent, btn_depth = u(8., 14.), u(.0020, .0030), u(1.5, 3.5), u(.028, .036)
    key_side = "+y" if rng.random() < 0.5 else "-y"
    btop = F + STANDOFF + BOARD[2]; dtop = F + DIP_BODY[2]; rtop = F + RST_BODY[2]
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008], "clear_top_z": RIM + 0.05,
        "enclosure": {"center_xy": r5([ex, ey]), "outer": list(ENC), "rim_z": round(RIM, 5), "floor_z": round(F, 5)},
        "lid": {"size": r5([LID[0], LID[1], LID_T]), "mass": 0.75, "mu": 0.4, "seat_z": round(RIM - LID_T, 5), "rest_xy": list(REST_XY),
                "label": {"local_xy": r5(label_xy), "size": list(LABEL)}},
        "screws": {"xy": [r5([ex, ey + s * SCREW_Y]) for s in (1, -1)], "head_top_z": round(RIM - 0.0005, 5), "slot_yaw_deg": slots,
                   "friction_torque_Nm": round(torque, 4), "thread_hand": hands, "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "fusebox": {"center_xy": fxy, "yaw_deg": round(fyaw, 3), "deck_z": round(F + DECK_H, 5), "sockets": sockets,
                    "target": {"row": row, "col": col, "xy": sockets[row * COLS + col]["xy"], "local_xy": sockets[row * COLS + col]["local_xy"]}},
        "blown": {"rating_A": blown, "color": COLOR_NAMES[blown], "pull_out_force_N": round(pull_N, 3)},
        "card": {"center_xy": card_xy, "yaw_deg": round(card_yaw, 3), "top_z": round(BT + CARD[2], 5), "slots": cards},
        "bin": {"center_xy": bin_xy, "inner": list(BIN["inner"]), "floor_z": round(BT + BIN["floor_t"], 5), "rim_z": round(BT + BIN["floor_t"] + BIN["wall_h"], 5)},
        "cell": {"holder_xy": cxy, "floor_z": round(btop, 5), "new_xy": r5([cxy[0] + new_off[0], cxy[1] + new_off[1]]), "clip_N": round(clip_N, 3),
                 "clip_rest_z": round(btop + CELL_T - PAD_DROP, 5),
                 "tray": {"x": r5([cxy[0] + v for v in CELL_TRAY[0]]), "y": r5([cxy[1] - CELL_TRAY[1], cxy[1] + CELL_TRAY[1]]), "floor_z": round(F + CELL_TRAY[2], 5)}},
        "dip": {"center_xy": dxy, "top_z": round(dtop, 5), "code": code, "start": start, "knob_top_depth_m": round(knob_depth, 5),
                "floor_z": round(dtop - knob_depth - KNOB[2] - LIFT, 5), "detent_N": round(detent, 3), "stiffness_N_per_m": round(2.0 * detent / TRAVEL, 2)},
        "socket": {"center_xy": pxy, "mouth_z": round(F + SOCK_H, 5), "floor_z": round(F + SOCK_H - SOCK_CAV[2], 5), "blocks_top_z": round(F + BLOCK[2], 5), "key_side": key_side},
        "connector": {"size": list(PLUG), "mass": 0.015, "mu": 0.5, "start_xy": plug_xy, "start_yaw_deg": round(plug_yaw, 3)},
        "reset": {"center_xy": rxy, "top_z": round(rtop, 5), "button_depth_m": round(btn_depth, 5), "working_well": int(rng.integers(3)), "hold_s": HOLD_S, "pressed_mm": PRESSED_MM},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["screws.thread_hand", "screws.friction_torque_Nm", "blown.pull_out_force_N", "cell.clip_N", "dip.knob_top_depth_m", "dip.detent_N",
                   "socket.key_side", "reset.button_depth_m", "reset.working_well"],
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
    for f in (add_enclosure, add_screws, add_lid, add_fuses, add_coin_cell, add_switches, add_socket, add_connector, add_reset, add_bin):
        info[f.__name__[4:]] = f(A, spec)
    return info


# ----------------------------------------------------------------------------------------------------- small helpers
def _solid(A, path, c, sz, mat, pm, bevel=.0006, offset=.0005, grow=(0, 0, 0, 0, 0, 0)):
    """A static (or a body's) box: visual + collider. grow: how far the collider reaches beyond the drawn box (at -x, +x, -y,
    +y, -z, +z), into the neighbour it is flush with: a thin tool pressed on a seam where two colliders only meet is pushed
    out of each of them sideways and sinks in. The outside of the whole stays as drawn."""
    A.box(path, c, sz, mat, bevel)
    g = np.array(grow, float); lo, hi = np.array(c, float) - np.array(sz) / 2 - g[::2], np.array(c, float) + np.array(sz) / 2 + g[1::2]
    return A.collider_box(path + "_col", (lo + hi) / 2, hi - lo, pm, offset)


def _lap(A, path, lo, hi, pm):
    """An invisible collider inside a solid of several pieces, across the seams between them."""
    lo, hi = np.array(lo, float), np.array(hi, float)
    return A.collider_box(path, (lo + hi) / 2, hi - lo, pm, .0003)


def _hull(A, path, pts, mat=None, pm=None, offset=.0003):
    """A convex hull: visual (mat), collider (pm) or both."""
    h = A.hull(path, np.asarray(pts, float), mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if mat is None:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _poly(r, n):
    return [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)] for k in range(n)]


def _quat_z(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(float(math.cos(a)), 0.0, 0.0, float(math.sin(a)))


def _frames(j, p0, q0=None, p1=(0, 0, 0)):
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, p0))); j.CreateLocalRot0Attr().Set(q0 if q0 is not None else Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(*map(float, p1))); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))


def _slide_joint(stage, path, body, p0, axis, lo, hi, stiffness, damping, target):
    """A D6 joint world -> body that leaves only `axis` free (hard stops lo, hi) with a linear spring drive."""
    j = UsdPhysics.Joint.Define(stage, path); prim = j.GetPrim()
    j.GetBody1Rel().SetTargets([Sdf.Path(body)])
    for ax in ("transX", "transY", "transZ", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(prim, ax)
        la.CreateLowAttr(float(lo) if ax == axis else 1.0); la.CreateHighAttr(float(hi) if ax == axis else -1.0)   # low > high: locked
    d = UsdPhysics.DriveAPI.Apply(prim, axis)
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(stiffness)); d.CreateDampingAttr(float(damping)); d.CreateTargetPositionAttr(float(target))
    PhysxSchema.PhysxJointAPI.Apply(prim)
    _frames(j, p0)
    j.CreateCollisionEnabledAttr(False); j.CreateJointEnabledAttr(True)
    return path


def _inertia(prim, i):
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(i, i, i))


def _no_collide(body_prim, colliders):
    """A small body on a declared slide moves in its own seat: no contacts with the seat's colliders."""
    UsdPhysics.FilteredPairsAPI.Apply(body_prim).CreateFilteredPairsRel().SetTargets(
        [c.GetPath() if hasattr(c, "GetPath") else c.GetPrim().GetPath() for c in colliders])


# --------------------------------------------------------------------------------------- the enclosure, screws and lid
def add_enclosure(A, spec):
    """Floor, four walls (their inner top edge chamfered) and the ledge the lid lies on; a boss under each screw."""
    ex, ey = spec["enclosure"]["center_xy"]; L, W, H = ENC; P = ROOT + "/Enclosure"
    coat = A.mat("EnclosureCoat", (.62, .64, .61), .48); dark = A.mat("Gasket", (.02, .02, .022), .8)
    zinc = A.mat("ZincSteel", (.62, .63, .65), .35, .9)
    pm = A.pmat("enclosure", .4, .35)
    A.xform(P)
    _solid(A, P + "/Floor", (ex, ey, BT + FLOOR_T / 2), (L, W, FLOOR_T), coat, pm)
    for n, lo, hi, axis, sign in (("Xn", (-L / 2, -W / 2), (-L / 2 + WALL, W / 2), 0, 1), ("Xp", (L / 2 - WALL, -W / 2), (L / 2, W / 2), 0, -1),
                                  ("Yn", (-L / 2 + WALL, -W / 2), (L / 2 - WALL, -W / 2 + WALL), 1, 1), ("Yp", (-L / 2 + WALL, W / 2 - WALL), (L / 2 - WALL, W / 2), 1, -1)):
        A.make_collider(A.chamfered_bar(P + "/Wall" + n, (ex + lo[0], ey + lo[1], F), (ex + hi[0], ey + hi[1], RIM), axis, sign, .0015, True, coat), pm, .0005)
    z0, z1 = RIM - LID_T - 0.004, RIM - LID_T; ix, iy = L / 2 - WALL, W / 2 - WALL; w = LEDGE_W
    for s, t in ((-1, "n"), (1, "p")):                                  # the short walls into the long ones, below the chamfers
        _lap(A, P + f"/LapY{t}", (ex - ix - LAP, ey + min(s * (iy + .0005), s * W / 2), F), (ex + ix + LAP, ey + max(s * (iy + .0005), s * W / 2), RIM - .0015), pm)
    for s, t in ((-1, "n"), (1, "p")):
        _solid(A, P + f"/LedgeX{t}", (ex + s * (ix - w / 2), ey, (z0 + z1) / 2), (w, 2 * iy, z1 - z0), zinc, pm)
        for q, tt in ((-1, "a"), (1, "b")):                             # the short sides' ledges leave the screw free
            _solid(A, P + f"/LedgeY{t}{tt}", (ex + q * (0.016 + ix - w) / 2, ey + s * (iy - w / 2), (z0 + z1) / 2), (ix - w - 0.016, w, z1 - z0), zinc, pm,
                   grow=(LAP * (q < 0), LAP * (q > 0), 0, 0, 0, 0))
        zb = RIM - 0.0005 - HEAD_H - 0.001
        _solid(A, P + f"/Boss{t}", (ex, ey + s * (iy - 0.011), (F + zb) / 2), (0.024, 0.022, zb - F), zinc, pm)
    # wire duct and cable glands (the duct collides, the glands are visual)
    _solid(A, P + "/Duct", (ex - 0.066, ey - 0.122, F + 0.012), (0.080, 0.026, 0.024), A.mat("DuctGrey", (.42, .44, .46), .6), pm)
    for k in range(3):
        A.prism(P + f"/Gland{k}", (ex + L / 2 + 0.006, ey - 0.04 + k * 0.03, BT + 0.03), 0.007, 0.012, dark, 16, axis="X")
    return P


def add_screws(A, spec):
    """Two captive slotted screws, each the link of a fixed-base articulation: revolute joint (z), angular drive with
    stiffness 0 and a capped torque (Coulomb friction), one-sided stop at the seat (the screws of valve-service)."""
    st = A.stage; sc = spec["screws"]; steel = A.mat("ScrewBlack", (.06, .06, .07), .35, .8); pm = A.pmat("screw_steel", .35, .30)
    for k, (sx, sy) in enumerate(sc["xy"]):
        PM = M + f"/Screw{k}"; PL = PM + "/Head"; z_top = sc["head_top_z"]; hy = sc["slot_yaw_deg"][k]; zb = z_top - HEAD_H - 0.004
        root = UsdGeom.Xform.Define(st, PM).GetPrim()
        UsdPhysics.ArticulationRootAPI.Apply(root)
        pa = PhysxSchema.PhysxArticulationAPI.Apply(root); pa.CreateEnabledSelfCollisionsAttr(False)
        pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
        base = A.xform(PM + "/Base", (sx, sy, zb)).GetPrim()
        UsdPhysics.RigidBodyAPI.Apply(base); UsdPhysics.MassAPI.Apply(base).CreateMassAttr(0.5); _inertia(base, 1e-4)
        fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([PM + "/Base"]); _frames(fj, (sx, sy, zb))
        hp = S.rigid(A, PL, (sx, sy, z_top), hy, SCREW_MASS)     # head frame yaw = slot yaw (the slot along local y)
        _inertia(hp, SCREW_INERTIA)
        PhysxSchema.PhysxRigidBodyAPI(hp).CreateEnableSpeculativeCCDAttr(True)
        w2 = SLOT_W / 2; wc = w2 + SLOT_CH; half = lambda w: math.sqrt(HEAD_R ** 2 - w ** 2)   # noqa: E731
        for side in (-1, 1):                                            # a half head either side of the slot, its mouth chamfered
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            lo = [[side * w2, -half(w2)], [side * w2, half(w2)]] + [p for p in arc if abs(p[0]) >= w2]
            hi = [[side * wc, -half(wc)], [side * wc, half(wc)]] + [p for p in arc if abs(p[0]) >= wc]
            _hull(A, PL + f"/Col/Half{'P' if side > 0 else 'M'}", [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi], None, pm)
        _hull(A, PL + "/Col/Floor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], None, pm)
        A.prism(PL + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
        A.box(PL + "/VisSlot", (0, 0, -SLOT_D / 2 + 0.0001), (SLOT_W, 2 * HEAD_R - 0.0002, SLOT_D), A.mat("SlotLight", (.75, .74, .70), .4), .00005)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
        jt.CreateBody0Rel().SetTargets([PM + "/Base"]); jt.CreateBody1Rel().SetTargets([PL]); jt.CreateAxisAttr("Z")
        _frames(jt, (0, 0, HEAD_H + 0.004), _quat_z(hy)); jt.CreateCollisionEnabledAttr(False)
        lo, hi = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)        # at its seat: no turning in the tightening direction
        d = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(20.0)
        d.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); d.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    return M + "/Screw*"


def _address_print(A, P, cx, cy, z, code, pitch, dot, dy):
    """The printed setting: one black square per switch, 1 to 4 along +x, in the upper (+y, red bar) row for ON, in the
    lower row for OFF; a blue triangle-side mark at switch 1."""
    ink = A.mat("LabelInk", (.03, .03, .04), .6); red = A.mat("LabelRed", (.75, .05, .04), .5); blue = A.mat("LabelBlue", (.05, .15, .70), .5)
    n = len(code); w = (n - 1) * pitch
    A.box(P + "/OnBar", (cx, cy + dy + dot * 0.95, z), (w + dot, dot * 0.35, 0.0002), red, .00005)
    A.box(P + "/FirstMark", (cx - w / 2 - dot * 1.25, cy, z), (dot * 0.5, dot * 1.2, 0.0002), blue, .00005)
    for k, on in enumerate(code):
        A.box(P + f"/Cell{k + 1}", (cx - w / 2 + k * pitch, cy + (dy if on else -dy), z), (dot, dot, 0.0002), ink, .00005)


def add_lid(A, spec):
    """The flush lid (origin = the middle of its underside): a plate with an open notch round each screw, its paper label;
    held by the declared clamp at the start."""
    ld = spec["lid"]; P = PARTS["lid"]; ex, ey = spec["enclosure"]["center_xy"]; X, Y = LID[0], LID[1]; hw, yn = LID_NOTCH
    S.rigid(A, P, (ex, ey, ld["seat_z"] + 0.0001), 0.0, ld["mass"])
    pm = A.pmat("lid_coat", ld["mu"], ld["mu"] - .05); alu = A.mat("LidAlu", (.36, .44, .52), .42, .35)
    pieces = [("Main", (-X / 2, -yn), (X / 2, yn))] + [(f"End{t}{q}", (min(a * hw, a * X / 2), min(s * yn, s * Y / 2)), (max(a * hw, a * X / 2), max(s * yn, s * Y / 2)))
                                                       for s, t in ((-1, "n"), (1, "p")) for a, q in ((-1, "a"), (1, "b"))]
    for n, lo, hi in pieces:
        c, sz = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, LID_T / 2), (hi[0] - lo[0], hi[1] - lo[1], LID_T)
        _solid(A, P + "/" + n, c, sz, alu, pm, .0002, .0003, grow=(0, 0, LAP * n.startswith("Endp"), LAP * n.startswith("Endn"), 0, 0))
    (lx, ly), (sx, sy) = ld["label"]["local_xy"], ld["label"]["size"]
    paper = A.box(P + "/Label", (lx, ly, LID_T + 0.0001), (sx, sy, 0.0002), A.mat("LabelPaper", (.93, .92, .88), .85), .00005)
    A.make_collider(paper, A.pmat("paper", .5, .45), .0002)
    _address_print(A, P + "/LabelPrint", lx + 0.003, ly - 0.0015, LID_T + 0.0003, spec["dip"]["code"], 0.013, 0.008, 0.0065)
    j = UsdPhysics.FixedJoint.Define(A.stage, M + "/LidClamp")
    j.CreateBody1Rel().SetTargets([P]); _frames(j, (ex, ey, ld["seat_z"] + 0.0001))
    tape = A.mat("RestTape", (.90, .70, .05), .6); rx, ry = REST_XY; hx, hy = 0.145, 0.175
    for n, c, sz in (("N", (rx, ry + hy), (2 * hx + 0.015, 0.015)), ("S", (rx, ry - hy), (2 * hx + 0.015, 0.015)),
                     ("E", (rx + hx, ry), (0.015, 2 * hy)), ("W", (rx - hx, ry), (0.015, 2 * hy))):
        A.box(ROOT + f"/RestArea/Tape{n}", (*c, BT + 0.0003), (*sz, 0.0006), tape, .0001)
    return P


# ------------------------------------------------------------------------------------------------------------- fuses
def _fuse_mats(A):
    m = {r: A.mat("FuseHead" + str(r).replace(".", "p"), COLORS[r], .32) for r in RATINGS}
    m["metal"] = A.mat("FuseTin", (.78, .78, .74), .25, 1.); m["scorch"] = A.mat("FuseScorch", (.025, .02, .018), .9)
    return m


def _fuse_head(A, path, rating, fm, blown=False):
    """The head of a blade fuse (origin = centre of its bottom face), tin test points on top; a blown one is scorched."""
    hx, hy, hz = FHEAD
    A.box(path + "/Head", (0, 0, hz / 2), FHEAD, fm[rating], .0004)
    for s in (-1, 1):
        A.box(path + f"/TestPoint{'N' if s < 0 else 'P'}", (0, s * 0.0068, hz + 0.0001), (0.0022, 0.0018, 0.0002), fm["metal"], .00005)
        if blown:
            A.box(path + f"/Soot{'N' if s < 0 else 'P'}", (s * (hx / 2 + 0.00006), 0, hz - 0.0028), (0.00012, 0.0075, 0.0050), fm["scorch"], .00003)
    if blown:
        A.box(path + "/Scorch", (0, 0, hz + 0.00012), (hx - 0.0006, 0.0085, 0.00024), fm["scorch"], .00005)


def _free_fuse(A, path, xyz, yaw, rating, fm, pm, blown=False):
    _inertia(S.rigid(A, path, xyz, yaw, FUSE_MASS), FUSE_I)
    _fuse_head(A, path, rating, fm, blown)
    for s in (-1, 1):
        A.box(path + f"/Blade{'N' if s < 0 else 'P'}", (0, s * 0.0052, -BLADE[2] / 2), (0.0006, 0.0046, BLADE[2]), fm["metal"], .0001)
    A.collider_box(path + "/HeadCol", (0, 0, FHEAD[2] / 2), FHEAD, pm, .0003)
    A.collider_box(path + "/BladeCol", (0, 0, -BLADE[2] / 2), BLADE, pm, .0003)
    if blown:
        half = A.collider_box(path + "/SingleBladeCol", (0, -.0052, -BLADE[2]/2),
                              (.0006, .0046, BLADE[2]), pm, .0003)
        UsdPhysics.CollisionAPI(half).GetCollisionEnabledAttr().Set(False)
    else:
        mark = A.box(path + "/Crack", (0, .002, FHEAD[2] + .00006), (.0048, .00025, .00012), fm["scorch"], .00004)
        UsdGeom.Imageable(mark).MakeInvisible()


def _deck(A, P, x0, x1, y0, y1, pockets, mat, pm, chamfer=0.0):
    """The top layer (z -POCKET depth..0) of a block, with rectangular pockets for blades, in a row along x."""
    px, py, dz = POCKET[0] / 2, POCKET[1] / 2, POCKET[2]; pieces = []
    if len(pockets) == 1:
        cx, cy = pockets[0]
        pieces = [("YS", (x0, y0), (x1, cy - py), 1, 1), ("YN", (x0, cy + py), (x1, y1), 1, -1),
                  ("XW", (x0, cy - py), (cx - px, cy + py), 0, 1), ("XE", (cx + px, cy - py), (x1, cy + py), 0, -1)]
    else:
        cur = x0
        for cx, cy in sorted(pockets):
            pieces += [("X", (cur, y0), (cx - px, y1), 0, 0), ("YS", (cx - px, y0), (cx + px, cy - py), 0, 0), ("YN", (cx - px, cy + py), (cx + px, y1), 0, 0)]
            cur = cx + px
        pieces.append(("X", (cur, y0), (x1, y1), 0, 0))
    for k, (n, lo, hi, axis, sign) in enumerate(pieces):
        lo, hi = np.array([*lo, -dz]), np.array([*hi, 0.0]); path = P + f"/Deck{k}_{n}"
        if chamfer > 0 and sign:
            A.make_collider(A.chamfered_bar(path, lo, hi, axis, sign, chamfer, True, mat), pm, .0003)
        else:
            g = LAP * n.startswith("Y"); _solid(A, path, (lo + hi) / 2, hi - lo, mat, pm, .0003, .0003, grow=(g, g, 0, 0, LAP, 0))
    if chamfer > 0:                                                     # one pocket: inside the solid, below the chamfers, 0.5 mm behind the pocket's walls
        cx, cy = pockets[0]; ax, ay, zl, zh = px + .0005, py + .0005, -dz - LAP, -chamfer
        for n, lo, hi in (("W", (x0, cy - py - LAP), (cx - ax, cy + py + LAP)), ("E", (cx + ax, cy - py - LAP), (x1, cy + py + LAP)),
                          ("S", (x0, y0), (x1, cy - ay)), ("N", (x0, cy + ay), (x1, y1))):
            _lap(A, P + f"/DeckLap{n}", (*lo, zl), (*hi, zh), pm)


def add_fuses(A, spec):
    """The fuse box (static; its 14 good fuses are fixed to it), the blown fuse in its socket (held by the declared grip:
    a breakable joint that resists only pull-out) and the spare-fuse card with three loose spares."""
    fm = _fuse_mats(A); fb = spec["fusebox"]; bx, by = fb["center_xy"]; yaw = fb["yaw_deg"]; deck = fb["deck_z"]; tl = tuple(fb["target"]["local_xy"])
    pa66 = A.mat("FuseBoxPA66", (.035, .035, .04), .55); pm = A.pmat("fusebox_pa66", .45, .40); pf = A.pmat("fuse_head", .55, .50)
    P = ROOT + "/FuseBox"; hx, hy = FUSE_BOX; dz = POCKET[2]
    A.xform(P, (bx, by, deck), yaw)
    _solid(A, P + "/Body", (0, 0, -(DECK_H + dz) / 2), (2 * hx, 2 * hy, DECK_H - dz), pa66, pm, .002)
    _deck(A, P, -hx, hx, -hy, hy, [tl], pa66, pm, CHAMFER)
    for s in (-1, 1):
        A.box(P + f"/Contact{'N' if s < 0 else 'P'}", (tl[0], tl[1] + s * 0.0052, -dz + 0.0025), (0.0012, 0.003, 0.004), fm["metal"], .0001)
    rx = (COLS - 1) / 2 * COL_PITCH + FHEAD[0] / 2 + RIM_GAP; ry = (ROWS - 1) / 2 * ROW_PITCH + FHEAD[1] / 2 + RIM_GAP
    for n, c, sz in (("Xn", (-rx - RIM_T / 2, 0), (RIM_T, 2 * (ry + RIM_T))), ("Xp", (rx + RIM_T / 2, 0), (RIM_T, 2 * (ry + RIM_T))),
                     ("Yn", (0, -ry - RIM_T / 2), (2 * rx, RIM_T)), ("Yp", (0, ry + RIM_T / 2), (2 * rx, RIM_T))):
        g = LAP * n.startswith("Y"); _solid(A, P + "/Rim" + n, (*c, RIM_H / 2), (*sz, RIM_H), pa66, pm, .0006, .0003, grow=(g, g, 0, 0, 0, 0))
    for so in fb["sockets"]:
        if (so["row"], so["col"]) != (fb["target"]["row"], fb["target"]["col"]):
            Q = P + f"/Fuses/F{so['row']}_{so['col']}"
            A.xform(Q, (*so["local_xy"], 0.0)); _fuse_head(A, Q, so["rating_A"], fm)
            A.collider_box(Q + "/HeadCol", (0, 0, FHEAD[2] / 2), FHEAD, pf, .0003)
    # After a ceramic fracture the detached blade stays down in its clip.
    remnant_path = P + "/RetainedBlade"
    remnant = _solid(A, remnant_path, (tl[0] + .00205, tl[1] + .0052, -BLADE[2] / 2),
                     (.0006, .0046, BLADE[2]), fm["metal"], pm, .0001, .00015)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(remnant_path)).MakeInvisible()
    UsdPhysics.CollisionAPI(remnant).GetCollisionEnabledAttr().Set(False)
    tx, ty = fb["target"]["xy"]
    _free_fuse(A, PARTS["blown_fuse"], (tx, ty, deck), yaw, spec["blown"]["rating_A"], fm, pf, blown=True)
    cd = spec["card"]; L, W, H = CARD; PH = ROOT + "/SpareCard"; grey = A.mat("HolderGrey", (.55, .57, .58), .6)
    A.xform(PH, (*cd["center_xy"], BT + H), cd["yaw_deg"])
    _solid(A, PH + "/Base", (0, 0, -(H + dz) / 2), (L, W, H - dz), grey, pm)
    _deck(A, PH, -L / 2, L / 2, -W / 2, W / 2, [(sx, 0.0) for sx in CARD_SLOTS], grey, pm)
    for sl in cd["slots"]:
        _free_fuse(A, PARTS[sl["part"]], (*sl["xy"], BT + H), cd["yaw_deg"], sl["rating_A"], fm, pf)
    # the declared grip
    j = UsdPhysics.Joint.Define(A.stage, M + "/FuseGrip"); prim = j.GetPrim()
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["blown_fuse"])])
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.02); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(prim); _frames(j, (tx, ty, deck), _quat_z(yaw))
    j.CreateBreakForceAttr(float(spec["blown"]["pull_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return P


def add_bin(A, spec):
    b = spec["bin"]; cx, cy = b["center_xy"]; ix, iy = b["inner"]; wt, wh, ft = BIN["wall_t"], BIN["wall_h"], BIN["floor_t"]
    P = ROOT + "/ScrapBin"; red = A.mat("BinRed", (.60, .12, .06), .55, .05); pm = A.pmat("bin_pp", .5, .45)
    _solid(A, P + "/Floor", (cx, cy, BT + ft / 2), (ix + 2 * wt, iy + 2 * wt, ft), red, pm)
    for n, c, sz in (("Xn", (cx - ix / 2 - wt / 2, cy), (wt, iy + 2 * wt)), ("Xp", (cx + ix / 2 + wt / 2, cy), (wt, iy + 2 * wt)),
                     ("Yn", (cx, cy - iy / 2 - wt / 2), (ix, wt)), ("Yp", (cx, cy + iy / 2 + wt / 2), (ix, wt))):
        g = LAP * n.startswith("Y"); _solid(A, P + "/Wall" + n, (*c, BT + ft + wh / 2), (*sz, wh), red, pm, grow=(g, g, 0, 0, LAP, 0))
    return P


# ------------------------------------------------------------------------------------------------- the coin cell board
def _sector(cx, cy, r_in, r_out, a0, a1, z0, z1):
    return [[cx + r * math.cos(a), cy + r * math.sin(a), z] for a in (a0, a1) for r in (r_in, r_out) for z in (z0, z1)]


def _cell(A, path, xy, z0, color):
    p = S.rigid(A, path, (float(xy[0]), float(xy[1]), float(z0)), 0.0, CELL_MASS)
    _hull(A, path + "/Col", [[x, y, z] for x, y in _poly(CELL_R, 24) for z in (0.0, CELL_T)], None, A.pmat("cell_nickel", CELL_MU, CELL_MU, "min"))
    A.prism(path + "/Can", (0, 0, CELL_T / 2), CELL_R, CELL_T, A.mat("CellNickel", (.78, .79, .80), .22, .95), 48)
    A.prism(path + "/Top", (0, 0, CELL_T + 0.00005), CELL_R - 0.0012, 0.0001, A.mat("CellTop", (.84, .85, .86), .18, .95), 48)
    A.box(path + "/Mark", (0.0, 0.0, CELL_T + 0.00012), (0.008, 0.0035, 0.00005), A.mat("CellMark" + path[-7:-4], color, .5), .00002)
    return p


def add_coin_cell(A, spec):
    """The circuit board with the cell holder of swap-the-coin-cell (a wall with an inward lip round its back half, a notch
    at the back, the clip's pad on its declared spring), a tall coil 3.5 mm behind the holder, the two cells, and the
    spent-cell tray past the board's +x edge."""
    c = spec["cell"]; bx, by = c["holder_xy"]; btop = c["floor_z"]; (x0, x1), (y0, y1), bt = BOARD
    green = A.mat("PCBGreen", (.06, .30, .16), .5); gold = A.mat("PadGold", (.80, .62, .25), .3, .9)
    black = A.mat("HolderBlack", (.05, .05, .06), .55); steel = A.mat("ClipSteel", (.72, .73, .75), .25, .95)
    pm = A.pmat("pcb", .4, .35); P = ROOT + "/Board"; H = ROOT + "/Holder"
    _solid(A, P + "/PCB", (bx + (x0 + x1) / 2, by + (y0 + y1) / 2, btop - bt / 2), (x1 - x0, y1 - y0, bt), green, pm, .0003, .0003)
    for k, (dx, dy) in enumerate([(x0 + .004, y0 + .004), (x1 - .004, y0 + .004), (x0 + .004, y1 - .004), (x1 - .004, y1 - .004)]):
        _solid(A, P + f"/Standoff{k}", (bx + dx, by + dy, F + STANDOFF / 2), (0.005, 0.005, STANDOFF), gold, pm)
    (cx0, cx1), chy, ch = COIL
    _solid(A, P + "/Coil", (bx + (cx0 + cx1) / 2, by, btop + ch / 2), (cx1 - cx0, 2 * chy, ch), A.mat("CoilBrown", (.30, .16, .08), .5), pm)
    for k in range(5):
        A.box(P + f"/Trace{k}", (bx + 0.012, by - 0.030 + 0.004 * k, btop + 0.00004), (0.050, 0.0006, 0.00005), gold, .00002)
    A.prism(H + "/Contact", (bx, by, btop + 0.00005), POCKET_R + 0.0005, 0.0001, gold, 48)
    nd = math.radians(NOTCH_DEG); n = 0
    for lo, hi in ((math.pi / 2, math.pi - nd), (math.pi + nd, 1.5 * math.pi)):
        e = np.linspace(lo, hi, 7)
        for a0, a1 in zip(e[:-1], e[1:]):
            _hull(A, H + f"/Wall{n:02d}", _sector(bx, by, POCKET_R, WALL_R, a0, a1, btop, btop + WALL_H), black, pm)
            _hull(A, H + f"/Lip{n:02d}", _sector(bx, by, LIP_R, POCKET_R + 0.0002, a0, a1, btop + LIP_Z0, btop + WALL_H), black, pm)
            n += 1
        for k, a in enumerate(e[1:-1]):                                 # across the seams between the hulls, just inside their faces
            d = math.radians(11.0); r1 = WALL_R * .995
            for q, r0, z0 in (("Wall", POCKET_R, 0.0), ("Lip", LIP_R, LIP_Z0)):
                _hull(A, H + f"/Lap{q}{n + k:02d}", _sector(bx, by, r0 / math.cos(d) + .0001, r1, a - d, a + d, btop + z0, btop + WALL_H), None, pm)
    px0, px1, py0, py1, t = PAD; zr = c["clip_rest_z"] + PAD_DROP
    A.box(H + "/ClipArm", (bx + (px0 - WALL_R) / 2, by + (py0 + py1) / 2, zr + t + 0.0004), (WALL_R + px0 + 0.004, 0.004, 0.0004), steel, .0001)
    pp = S.rigid(A, PARTS["clip"], (bx, by, zr), 0.0, 0.004); _inertia(pp, 2e-7)
    pts = [[px0, y, z] for y in (py0, py1) for z in (0.0, t)] + [[px1, y, 0.0] for y in (py0, py1)] + \
          [[px1 + PAD_CHAMFER[0], y, z] for y in (py0, py1) for z in (PAD_CHAMFER[1], t)]
    _hull(A, PARTS["clip"] + "/Pad", pts, steel, A.pmat("clip_steel", .1, .1, "min"))
    jt = UsdPhysics.PrismaticJoint.Define(A.stage, M + "/ClipSpring")
    jt.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["clip"])]); jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False); _frames(jt, (bx, by, zr))
    jt.CreateLowerLimitAttr(-PAD_DROP); jt.CreateUpperLimitAttr(PAD_TRAVEL - PAD_DROP)
    d = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(c["clip_N"]) / PAD_DROP); d.CreateDampingAttr(40.0)
    d.CreateTargetPositionAttr(-PAD_DROP); d.CreateMaxForceAttr(200.0); PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim())
    _cell(A, PARTS["old_cell"], c["holder_xy"], btop, (.55, .12, .10))
    _cell(A, PARTS["new_cell"], c["new_xy"], btop, (.10, .45, .20))
    (tx0, tx1), hy, tf, th = CELL_TRAY; T = ROOT + "/CellTray"; red = A.mat("BinRed", (.60, .12, .06), .55, .05); w = 0.002
    _solid(A, T + "/Floor", (bx + (tx0 + tx1) / 2, by, F + tf / 2), (tx1 - tx0, 2 * hy, tf), red, pm, .0002)
    _solid(A, T + "/WallXp", (bx + tx1 + w / 2, by, F + th / 2), (w, 2 * hy + 2 * w, th), red, pm, .0002)
    for s, q in ((-1, "n"), (1, "p")):
        _solid(A, T + "/WallY" + q, (bx + (tx0 + tx1) / 2, by + s * (hy + w / 2), F + th / 2), (tx1 - tx0, w, th), red, pm, .0002, grow=(0, w, 0, 0, 0, 0))
    return P


# ------------------------------------------------------------------------------------------------ the address switches
def sw_x(k):
    """Switch k (1..4): its window's centre along x, from the module's centre."""
    return (k - (N_SW + 1) / 2) * PITCH


def add_switches(A, spec):
    """The switch bank of set-the-dip-switches in a static module: windows between ribs, a knob in each on its declared slide."""
    d = spec["dip"]; cx, cy = d["center_xy"]; zt, zf = d["top_z"], d["floor_z"]; X, Y, _ = DIP_BODY; P = ROOT + "/DipModule"
    black = A.mat("ModuleBlack", (.05, .05, .055), .5); red = A.mat("DipHousing", (.55, .06, .05), .45); white = A.mat("DipKnob", (.92, .92, .90), .45)
    pm = A.pmat("dip_housing", .4, .35); cols = []
    bx, wy = sw_x(N_SW) + WIN_X / 2 + MARGIN, WIN_Y / 2; by = wy + MARGIN

    def piece(n, lo, hi, z0, z1, mat, grow=(0, 0, 0, 0)):
        cols.append(_solid(A, P + "/" + n, (cx + (lo[0] + hi[0]) / 2, cy + (lo[1] + hi[1]) / 2, (z0 + z1) / 2), (hi[0] - lo[0], hi[1] - lo[1], z1 - z0), mat, pm, .0001, .0003, grow=(*grow, 0, 0)))
    piece("BodyS", (-X / 2, -Y / 2), (X / 2, -by), F, zt, black); piece("BodyN", (-X / 2, by), (X / 2, Y / 2), F, zt, black)
    piece("BodyW", (-X / 2, -by), (-bx, by), F, zt, black, (0, 0, LAP, LAP)); piece("BodyE", (bx, -by), (X / 2, by), F, zt, black, (0, 0, LAP, LAP))
    piece("Base", (-bx, -by), (bx, by), F, zf, A.mat("WinFloor", (.02, .02, .02), .7))
    piece("Front", (-bx, -by), (bx, -wy), zf, zt, red, (LAP, LAP, LAP, 0)); piece("Back", (-bx, wy), (bx, by), zf, zt, red, (LAP, LAP, 0, LAP))
    edges = [-bx] + [v for k in range(1, N_SW + 1) for v in (sw_x(k) - WIN_X / 2, sw_x(k) + WIN_X / 2)] + [bx]
    for k in range(N_SW + 1):
        piece(f"Rib{k}", (edges[2 * k], -wy), (edges[2 * k + 1], wy), zf, zt, red, (LAP * (k == 0), LAP * (k == N_SW), LAP, LAP))
    A.box(P + "/OnBar", (cx, cy + by + 0.0022, zt + 0.0001), (2 * bx, 0.0025, 0.0002), A.mat("LabelRed", (.75, .05, .04), .5), .00005)
    A.box(P + "/FirstMark", (cx - bx - 0.0030, cy, zt + 0.0001), (0.0030, 0.0080, 0.0002), A.mat("LabelBlue", (.05, .15, .70), .5), .00005)
    zk = zf + LIFT + KNOB[2] / 2
    for k in range(1, N_SW + 1):
        KP = ROOT + f"/Knob{k}"; on = d["start"][k - 1]; off = (cx + sw_x(k), cy - TRAVEL / 2, zk)
        bp = S.rigid(A, KP, (off[0], off[1] + TRAVEL * on, zk), 0.0, KNOB_MASS); _inertia(bp, 1e-6)
        A.collider_box(KP + "/Col", (0, 0, 0), KNOB, A.pmat("dip_knob", .4, .35), .0003); A.box(KP + "/Vis", (0, 0, 0), KNOB, white, .0002)
        _no_collide(bp, cols)
        _slide_joint(A.stage, M + f"/Slide{k}", KP, off, "transY", 0.0, TRAVEL, d["stiffness_N_per_m"], 6.0, TRAVEL * on)
    return P


# ------------------------------------------------------------------------------------ the keyed socket and its connector
def add_socket(A, spec):
    """Two tall blocks (power supply, contactor) with a narrow slot between them, the keyed socket at its bottom."""
    s = spec["socket"]; sx, sy = s["center_xy"]; P = ROOT + "/Socket"; bz = SOCK_H; cx, cy, cz = SOCK_CAV; by = SLOT_GAP; bx = 0.040
    pm = A.pmat("socket_pa", .4, .35); green = A.mat("TerminalGreen", (.08, .38, .16), .45); label = A.mat("LabelWhite", (.85, .85, .82), .6)
    for q, n, m in ((-1, "PSU", A.mat("PSUAlu", (.55, .57, .60), .35, .85)), (1, "Contactor", A.mat("ContactorGray", (.30, .31, .33), .55))):
        c = (sx, sy + q * (SLOT_GAP + BLOCK[1]) / 2, F + BLOCK[2] / 2)
        _solid(A, ROOT + f"/{n}/Body", c, BLOCK, m, pm, .0015)
        A.box(ROOT + f"/{n}/Plate", (c[0], c[1], F + BLOCK[2] + 0.0001), (0.040, 0.014, 0.0002), label, .0001)
    base = _solid(A, P + "/Base", (sx, sy, F + (bz - cz) / 2), (bx, by, bz - cz), green, pm, .0003)
    tx, ty = (bx - cx) / 2, (by - cy) / 2; z0, z1 = F + bz - cz, F + bz
    for n, lo, hi, axis, sign in (("Xn", (-bx / 2, -by / 2), (-cx / 2, by / 2), 0, 1), ("Xp", (cx / 2, -by / 2), (bx / 2, by / 2), 0, -1),
                                  ("Yn", (-cx / 2, -by / 2), (cx / 2, -by / 2 + ty), 1, 1), ("Yp", (-cx / 2, by / 2 - ty), (cx / 2, by / 2), 1, -1)):
        A.make_collider(A.chamfered_bar(P + "/Wall" + n, (sx + lo[0], sy + lo[1], z0), (sx + hi[0], sy + hi[1], z1), axis, sign, .0012, True, green), pm, .0005)
    for q, n in ((-1, "Yn"), (1, "Yp")):                                # through the end walls and the base, below the chamfers, 0.5 mm behind the cavity's wall
        y = sorted((sy + q * (cy / 2 + .0005), sy + q * by / 2)); _lap(A, P + "/Lap" + n, (sx - bx / 2, y[0], z0 - LAP), (sx + bx / 2, y[1], z1 - .0012), pm)
    sg = 1.0 if s["key_side"] == "+y" else -1.0; zr = z1 - KEY["rib_top_below_mouth"]
    # Identical dark flexible liners cover both walls. Only the backed side stops the plug.
    for side in (-1, 1):
        A.box(P + ("/LinerN" if side < 0 else "/LinerP"),
              (sx, sy + side * (cy - KEY["rib_protrusion"]) / 2, (z0 + zr) / 2),
              (KEY["rib_w"], KEY["rib_protrusion"], zr - z0), green, .0002)
    A.collider_box(P + "/KeyRib", (sx, sy + sg * (cy - KEY["rib_protrusion"]) / 2, (z0 + zr) / 2),
                   (KEY["rib_w"], KEY["rib_protrusion"], zr - z0), pm, .0003)
    carrier = M + "/PinCarrier"
    origin = (sx, sy, z0 + .003)
    body = S.rigid(A, carrier, origin, 0., .025)
    _solid(A, carrier + "/Contacts", (0., 0., -.0005), (.018, .007, .001), A.mat("ContactTin", (.58,.57,.54), .3, .8), pm, .00015, .0002)
    _no_collide(body, [base])
    _slide_joint(A.stage, M + "/PinDetent", carrier, origin, "transZ", -.0001, 0., 1000., 10., 0.)
    return P


def add_connector(A, spec):
    """The terminal plug of refit-keyed-control-box: a key groove down its local +y face, a ribbed grip top."""
    cn = spec["connector"]; X, Y, Z = PLUG; P = PARTS["connector"]; green = A.mat("TerminalGreen", (.08, .38, .16), .45)
    ma = UsdPhysics.MassAPI(S.rigid(A, P, (*cn["start_xy"], BT + Z / 2), cn["start_yaw_deg"], cn["mass"]))
    ma.CreateCenterOfMassAttr(Gf.Vec3f(*PLUG_COM)); ma.CreateDiagonalInertiaAttr(Gf.Vec3f(*PLUG_I))
    pm = A.pmat("connector_pa", cn["mu"], cn["mu"] - .05); rib, lead = 0.0012, 0.002; gw, gd = KEY["groove_w"], KEY["groove_depth"]

    def col(n, lo, hi, e=PLUG_REST):                                    # a collider felt at lo..hi: e smaller, with the rest offset e
        lo, hi = np.array(lo) + e, np.array(hi) - e
        c = A.collider_box(P + f"/{n}_col", (lo + hi) / 2, hi - lo, pm, e + .0005)
        PhysxSchema.PhysxCollisionAPI(c).CreateRestOffsetAttr(float(e))
    for inset, z0, z1, n in ((0.0, -Z / 2 + lead, Z / 2 - rib, "Body"), (0.001, -Z / 2, -Z / 2 + lead, "Nose")):   # the nose is 1 mm slimmer all round
        x2, y2, g2 = X / 2 - inset, Y / 2 - inset, Y / 2 - gd
        for q, lo, hi in (("L", (-x2, -y2), (-gw / 2, y2)), ("R", (gw / 2, -y2), (x2, y2)), ("M", (-gw / 2, -y2), (gw / 2, g2))):
            A.box(P + f"/{n}{q}", ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2), (hi[0] - lo[0], hi[1] - lo[1], z1 - z0), green, 0.0)
        # the colliders: one box behind the groove over the full width, a strip on each side of the groove let into it; the nose let into the body
        zh = z1 + LAP * (n == "Nose")
        for q, lo, hi in (("M", (-x2, -y2), (x2, g2)), ("L", (-x2, g2 - LAP), (-gw / 2, y2)), ("R", (gw / 2, g2 - LAP), (x2, y2))):
            col(n + q, (*lo, z0), (*hi, zh), PLUG_REST * (n == "Body"))     # the nose keeps sharp edges: it stands on the key rib by 0.2 mm only
    for r in range(6):
        c, sz = (-X / 2 + 0.002 + r * (X - 0.004) / 5, 0, Z / 2 - rib / 2), (0.0012, Y - 0.001, rib)
        A.box(P + f"/Rib{r}", c, sz, green, .0003); col(f"Rib{r}", np.subtract(c, np.array(sz) / 2), np.add(c, np.array(sz) / 2))
    for r in range(3):
        A.prism(P + f"/Screw{r}", (-0.008 + r * 0.008, -Y / 2 - 0.0003, 0.004), 0.0018, 0.0008, A.mat("ZincSteel", (.62, .63, .65), .35, .9), 12, axis="Y")
    return P


# --------------------------------------------------------------------------------------------------- the reset module
def well_centres(r):
    cx, cy = r["center_xy"]
    return [(cx + i * WELL_PITCH, cy) for i in (-1, 0, 1)]


def add_reset(A, spec):
    """Three booted service plungers. The switch sits deeper than the two test contacts."""
    r = spec["reset"]
    cx, cy = r["center_xy"]
    zt = r["top_z"]
    P = ROOT + "/ResetModule"
    grey = A.mat("ModuleGrey", (.20, .24, .30), .5)
    pm = A.pmat("reset_abs", .4, .35)
    cap_mat = A.mat("ServiceBoot", (.35, .12, .10), .55)
    cap_pm = A.pmat("service_boot", .4, .35)
    btn_z = zt - r["button_depth_m"] - BTN_H
    zb = btn_z - BTN_TRAVEL - .0004
    X, Y, _ = RST_BODY
    base = _solid(A, P + "/Base", (cx, cy, (F+zb)/2), (X, Y, zb-F), grey, pm)
    edge = WELL_PITCH / 2
    for side in (-1, 1):
        yc = cy + side * (Y/2 + edge)/2
        _solid(A, P + ("/Front" if side < 0 else "/Back"), (cx, yc, (zb+zt)/2),
               (X, Y/2-edge, zt-zb), grey, pm, .0001)
    for k, (wx, wy) in enumerate(well_centres(r)):
        hole = P + f"/Well{k}"
        cols = [base]
        cols += S.ring_colliders(A, hole + "/Bore", (wx, wy), HOLE_R, edge*1.42, zb, zt-SINK_H,
                                 pm, n=16, visual_mat=grey)
        cols += S.cone_ring_colliders(A, hole + "/Mouth", (wx, wy), HOLE_R, SINK_R, edge*1.42,
                                      zt-SINK_H, zt, pm, n=16, visual_mat=grey)
        working = k == r["working_well"]
        body_path = M + f"/ServicePlunger{k}"
        z = btn_z if working else btn_z + .005
        bp = S.rigid(A, body_path, (wx, wy, z), 0., .010)
        _inertia(bp, 1e-6)
        _hull(A, body_path + "/Cap", [[x,y,h] for x,y in _poly(BTN_R, 16) for h in (0., BTN_H)],
              cap_mat, cap_pm, .0002)
        _no_collide(bp, cols)
        _slide_joint(A.stage, M + ("/ButtonSlide" if working else f"/TestLeaf{k}"), body_path, (wx,wy,z),
                     "transZ", -BTN_TRAVEL if working else -.0016, 0., BTN_SPRING if working else 1100., 10., 0.)
    white = A.mat("LabelWhite", (.85, .85, .82), .6)
    A.box(P + "/ResetMark", (cx + 0.0125, cy - .013, zt + 0.0001), (0.004, 0.008, 0.0002), white, .00005)
    A.prism(P + "/Lamp/Off", (cx - 0.013, cy + 0.013, zt + 0.0006), 0.0025, 0.0012, A.mat("LampOff", (.10, .16, .10), .3), 20)
    on = A.prism(P + "/Lamp/On", (cx - 0.013, cy + 0.013, zt + 0.0009), 0.0027, 0.0016, A.mat("LampOn", (.1, .9, .2), .3, 0, emissive=(.3, 6.0, .6)), 20)
    UsdGeom.Imageable(on).MakeInvisible()
    return P


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.55, -0.05, 1.50), (0.40, 0.30), 260., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
NAMES = (("/Mech/PinCarrier", "socket_pins"), ("/Mech/Screw0", "screw0"), ("/Mech/Screw1", "screw1"), ("/Knob", None), ("/ResetModule", "reset_module"),
         ("/DipModule", "switch_module"), ("/PSU", "block_psu"), ("/Contactor", "block_contactor"), ("/Socket", "socket"), ("/Holder", "holder"),
         ("/Board", "board"), ("/CellTray", "tray"), ("/FuseBox", "fuse_box"), ("/SpareCard", "card"), ("/ScrapBin", "scrap_bin"),
         ("/Enclosure", "enclosure"), ("/Bench/", "bench_mat"))


def name_of(p):
    if "/Mech/ServicePlunger" in p:
        return "service_plunger" + p.split("/Mech/ServicePlunger")[1][:1]
    for key, name in NAMES:
        if key in p:
            return name or "switch" + p.split("/Knob")[1][:1]
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _wrap(a, period=360.0):
    return (a + period / 2) % period - period / 2


def _tilt(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def lid_pose_err(spec, st):
    """The lid against its seat: sideways (mm), height (mm), tilt (deg), yaw off (deg, mod 180: it is symmetric)."""
    p, q = st["pos"], st["quat_wxyz"]; ex, ey = spec["enclosure"]["center_xy"]
    return {"lat_mm": 1000 * math.hypot(p[0] - ex, p[1] - ey), "dz_mm": 1000 * (p[2] - spec["lid"]["seat_z"]), "tilt_deg": _tilt(q), "yaw_deg": abs(_wrap(_yaw(q), 180.0))}


def lid_seated(spec, st):
    e = lid_pose_err(spec, st)
    return e["lat_mm"] <= 2.5 and abs(e["dz_mm"]) <= 0.5 and e["tilt_deg"] < 1.0 and e["yaw_deg"] <= 2.0


def fuse_seated(spec, st):
    fb = spec["fusebox"]; p, q = st["pos"], st["quat_wxyz"]; tx, ty = fb["target"]["xy"]
    return (math.hypot(p[0] - tx, p[1] - ty) <= 0.0010 and abs(p[2] - fb["deck_z"]) <= 0.0008 and _tilt(q) < 3.0
            and abs(_wrap(_yaw(q) - fb["yaw_deg"], 180.0)) < 5.0)


def cell_geom(spec, st):
    """A cell: its centre from the holder's centre (mm, in the plane), its tilt (deg), its underside above the board (mm)."""
    p, (w, x, y, z) = st["pos"], st["quat_wxyz"]; hx, hy = spec["cell"]["holder_xy"]; h = CELL_T / 2
    cx, cy = p[0] + 2 * (x * z + w * y) * h, p[1] + 2 * (y * z - w * x) * h
    return 1000 * math.hypot(cx - hx, cy - hy), _tilt((w, x, y, z)), 1000 * (p[2] - spec["cell"]["floor_z"])


def cell_seated(spec, st, pad_mm):
    r, tl, up = cell_geom(spec, st)
    return r <= 1.0 and tl <= 5.0 and -0.3 <= up <= 0.5 and pad_mm >= 0.1


def plug_geom(spec, st):
    """The connector: its lowest corner below the socket's mouth (mm), its centre from the socket's axis (mm), tilt (deg)."""
    s = spec["socket"]; p, q = np.asarray(st["pos"], float), st["quat_wxyz"]; w, x, y, z = q
    r2 = np.array([2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)])      # the rotation's third row
    low = p[2] - 0.5 * float(np.abs(r2) @ np.asarray(PLUG))
    return 1000 * (s["mouth_z"] - low), 1000 * math.hypot(p[0] - s["center_xy"][0], p[1] - s["center_xy"][1]), _tilt(q)


def plug_seated(spec, st):
    d, lat, tl = plug_geom(spec, st)
    return d >= 8.0 and lat <= 1.0 and tl < 3.0


def _state(env):
    """The mechanisms' runtime state (made at the first call): body views, unwrapped screw angles, latches."""
    st = getattr(env, "_cp", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim

        def view(path, name):
            v = SingleRigidPrim(prim_path=path, name=name); v.initialize(); return v
        heads = [view(M + f"/Screw{k}/Head", f"cp_screw{k}") for k in range(2)]
        st = env._cp = {"heads": heads, "prev": [_yaw(h.get_world_pose()[1]) for h in heads], "acc": [0.0, 0.0], "max": [0.0, 0.0],
                        "clamp": True, "clamp_path": M + "/LidClamp", "n_clamp": 0, "opened": False,
                        "knobs": [view(ROOT + f"/Knob{k}", f"cp_knob{k}") for k in range(1, N_SW + 1)], "sw": list(env.spec["dip"]["start"]),
                        "plungers": [view(M + f"/ServicePlunger{k}", f"cp_plunger{k}") for k in range(3)], "since": None, "ready_all": False, "counted": False, "started": False,
                        "torsion": [0., 0.], "damage": set(), "cleared": False, "mated": False,
                        "loads": {k: deque(maxlen=3) for k in ("pin", "spare", "seat", "insert0", "insert1", "leaf0", "leaf1", "leaf2", "button")},
                        "spare": next(slot["part"] for slot in env.spec["card"]["slots"]
                                      if slot["rating_A"] == env.spec["blown"]["rating_A"]),
                        "pulled": False, "old_out": False}
    return st


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise seen from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _screws(env, st):
    """Screw angles (deg, hand-aware: 0 = at the seat, >= 360 = backed out) and the declared lid clamp's switch."""
    for k, h in enumerate(st["heads"]):
        y = _yaw(h.get_world_pose()[1]); st["acc"][k] += _wrap(y - st["prev"][k]); st["prev"][k] = y
    acc = [hand_sign(env.spec, k) * a for k, a in enumerate(st["acc"])]
    st["max"] = [max(m, a) for m, a in zip(st["max"], acc)]
    if st["clamp"] and all(a >= LOOSE_DEG for a in acc):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["clamp_path"])).CreateJointEnabledAttr().Set(False)
        st["clamp"] = False; st["opened"] = True
        env.event("lid_clamp_released", screws_deg=[round(a, 1) for a in acc], label="declared: both screws backed out (>= 1 turn)")
    elif not st["clamp"] and all(a <= TIGHT_DEG for a in acc):
        c = env.part_state("lid")
        if lid_seated(env.spec, c):
            st["n_clamp"] += 1; path = M + f"/LidClamp_{st['n_clamp']}"; q = [float(v) for v in c["quat_wxyz"]]
            j = UsdPhysics.FixedJoint.Define(env.stage, path); j.CreateBody1Rel().SetTargets([PARTS["lid"]]); _frames(j, c["pos"], Gf.Quatf(*q))
            st["clamp"] = True; st["clamp_path"] = path
            env.event("lid_clamp_engaged", screws_deg=[round(a, 1) for a in acc], label="declared: lid on its seat and both screws tight")
    return acc


def _knobs(env, st):
    """Each knob's travel from its OFF end (mm); one pushed past the middle re-latches to the other end (its drive's
    target moves there: it snaps over)."""
    off = env.spec["dip"]["center_xy"][1] - TRAVEL / 2
    mm = [1000.0 * (float(k.get_world_pose()[0][1]) - off) for k in st["knobs"]]
    for i, v in enumerate(mm):
        new = int(v > 500.0 * TRAVEL)
        if new != st["sw"][i]:
            path = M + f"/Slide{i + 1}"
            UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(path), "transY").GetTargetPositionAttr().Set(float(TRAVEL * new))
            st["sw"][i] = new
            env.event("switch_flipped", switch=i + 1, state="ON" if new else "OFF", label=f"switch {i + 1} snapped {'ON' if new else 'OFF'}")
    return mm


def well_travel_mm(env, k):
    r = env.spec["reset"]
    rest = r["top_z"] - r["button_depth_m"] - BTN_H + (.005 if k != r["working_well"] else 0.)
    return 1000. * (rest - float(_state(env)["plungers"][k].get_world_pose()[0][2]))


def contacted_travel_mm(env):
    # Privileged measurement of the plunger being touched, independent of its function.
    for key in env.contact_tick_prev:
        a, b = key.split("|")
        if a.startswith(("robot:", "tool:")):
            a, b = b, a
        if a.startswith("service_plunger") and b.startswith(("robot:", "tool:")):
            return well_travel_mm(env, int(a[-1]))
    return 0.


def ready_state(env, st, pad_mm):
    """What the controller checks when its button is held: the right fuse, the new cell, the address, the connector."""
    sp = env.spec; spare = next(s["part"] for s in sp["card"]["slots"] if s["rating_A"] == sp["blown"]["rating_A"])
    return {"fuse": bool(fuse_seated(sp, env.part_state(spare))), "cell": bool(cell_seated(sp, env.part_state("new_cell"), pad_mm)),
            "address": st["sw"] == sp["dip"]["code"], "connector": st["mated"] and bool(plug_seated(sp, env.part_state("connector")))}


def _tilt_in_clips(env, st):
    if st["cleared"]:
        return 0.
    fuse = env.part_state("blown_fuse")
    q = fuse["quat_wxyz"]
    w, x, y, z = q
    low = (fuse["pos"][2] - BLADE[2] * (1 - 2 * (x*x + y*y))
           - abs(x*z - w*y) * BLADE[0] - abs(y*z + w*x) * BLADE[1])
    if low > env.spec["fusebox"]["deck_z"]:
        st["cleared"] = True
        return 0.
    return _tilt(q)


def on_contact_wants(n0, n1):
    return (any(n.startswith(("spare_", "old_cell", "new_cell", "blown_fuse", "screw0", "screw1", "service_plunger")) for n in (n0, n1))
            and any(n.startswith(("tool:", "robot:")) for n in (n0, n1)))


def on_contact(env, n0, n1, points, friction=()):
    if "blown_fuse" in (n0, n1):
        st = _state(env)
        st["clip_angle"] = max(st.get("clip_angle", 0.), _tilt_in_clips(env, st))
        return
    # The record combines both finger links under a single tool name. For the
    # fragile parts, retain the original contacting link and head collider.
    step = env.world.current_time_step_index
    if getattr(env, "_panel_step", None) == step:
        return
    env._panel_step = step
    if not hasattr(env, "_panel_shapes"):
        env._panel_shapes = {}
        env._panel_impulses = {}

    def shape(cid):
        from pxr import PhysicsSchemaTools
        if cid not in env._panel_shapes:
            path = str(PhysicsSchemaTools.intToSdfPath(cid))
            name = env.name_of(path)
            if name.startswith("spare_") and not path.endswith("/HeadCol"):
                name = ""
            link = path.split("/Franka/")[-1].split("/")[0] if "/Franka/" in path else ""
            env._panel_shapes[cid] = name, link
        return env._panel_shapes[cid]

    headers, data, anchors = env.sim_if.get_full_contact_report()
    for h in headers:
        if not h.num_contact_data:
            continue
        (a, link_a), (b, link_b) = shape(h.collider0), shape(h.collider1)
        if "blown_fuse" in (a, b) or not on_contact_wants(a, b):
            continue
        part, link, sign = (b, link_a, -1.) if link_a else (a, link_b, 1.)
        if part in ("screw0", "screw1"):
            k = int(part[-1])
            cx, cy = env.spec["screws"]["xy"][k]
            # Normal forces on the slot flanks and tangential friction on the face
            # both transmit torque. The reported impulses act on collider zero.
            for contacts, offset, count in ((data, h.contact_data_offset, h.num_contact_data),
                                            (anchors, h.friction_anchors_offset, h.num_friction_anchors_data)):
                for i in range(offset, min(offset + count, len(contacts))):
                    point = contacts[i]
                    arm_x, arm_y = point.position[0] - cx, point.position[1] - cy
                    env._cp["torsion"][k] += sign * (arm_x * point.impulse[1] - arm_y * point.impulse[0])
            continue
        vec = env._panel_impulses.setdefault((part, link), np.zeros(3))
        for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
            v = data[i].impulse
            vec += (sign * v[0], sign * v[1], sign * v[2])


def _damage_service_part(env, name):
    """Residual set in a leaf/dome, or lost insert retention in the moulded boss."""
    if name.startswith("insert"):
        joint = env.stage.GetPrimAtPath(M + f"/Screw{name[-1]}/Thread")
        UsdPhysics.DriveAPI(joint, "angular").GetMaxForceAttr().Set(.06)
    else:
        leaf = name.startswith("leaf")
        joint = env.stage.GetPrimAtPath(M + (f"/TestLeaf{name[-1]}" if leaf else "/ButtonSlide"))
        drive = UsdPhysics.DriveAPI(joint, "transZ")
        drive.GetTargetPositionAttr().Set(-.0008 if leaf else -.0003)


def _service_limits(env, st, angles, loads_by_part):
    """Signed moment into the seated thread and the net loads on each service plunger."""
    torque = [max(0., -hand_sign(env.spec, k) * moment * 30.) if angles[k] <= 1. else 0.
              for k, moment in enumerate(st["torsion"])]
    st["torsion"] = [0., 0.]
    loads = [loads_by_part.get(f"service_plunger{k}", 0.) for k in range(3)]
    working = env.spec["reset"]["working_well"]
    values = [(f"insert{k}", value, 1.2) for k, value in enumerate(torque)]
    values += [(f"leaf{k}", loads[k], 2.) for k in range(3) if k != working]
    values.append(("button", loads[working], 5.))
    for name, value, limit in values:
        window = st["loads"][name]
        window.append(value)
        if len(window) == 3 and sorted(window)[1] > limit and name not in st["damage"]:
            st["damage"].add(name)
            _damage_service_part(env, name)
            env.event("service_part_damaged", part=name, peak_median=round(sorted(window)[1], 4))
    return {"seat_torque_Nm": torque, "test_leaf_N": [v if k != working else 0. for k, v in enumerate(loads)],
            "reset_cap_N": loads[working]}


def _service_contacts(env, st, plug, angles):
    """One 30 Hz sample. Latch damage independently of the controller and stages."""
    spec = env.spec
    old_angle = max(st.pop("clip_angle", 0.), _tilt_in_clips(env, st))
    if old_angle > 5. and "old_fuse" not in st["damage"]:
        st["damage"].add("old_fuse")
        UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["blown_fuse"] + "/BladeP")).MakeInvisible()
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/FuseBox/RetainedBlade")).MakeVisible()
        for path, enabled in ((PARTS["blown_fuse"] + "/BladeCol", False),
                              (PARTS["blown_fuse"] + "/SingleBladeCol", True),
                              (ROOT + "/FuseBox/RetainedBlade_col", True)):
            UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(path)).GetCollisionEnabledAttr().Set(enabled)
        env.event("old_fuse_fractured", tilt_deg=round(old_angle, 3))

    # Sum vectors within each physical link before adding the magnitudes for a part.
    loads_by_part = {}
    for (part, link), impulse in getattr(env, "_panel_impulses", {}).items():
        loads_by_part[part] = loads_by_part.get(part, 0.) + 30. * float(np.linalg.norm(impulse))
    env._panel_impulses = {}
    pc = env.part_state("connector")
    # Force on the connector from the socket in +z. Opposed lateral jaw loads
    # are immaterial to the downward push on the pins.
    support = {}
    for body in ("socket", "socket_pins"):
        pair = env.contact_tick.get("connector|" + body, {})
        support[body] = max(0., pair.get("net", (0,0,0))[2] / 8.)
    yaw = _yaw(pc["quat_wxyz"])
    keyed_yaw = 0. if spec["socket"]["key_side"] == "+y" else 180.
    square = plug[2] <= 3. and abs(_wrap(yaw - keyed_yaw)) <= 3.
    bad_load = sum(support.values()) if not square else 0.
    seat_load = support["socket_pins"] if square else 0.
    for key, val in (("pin", bad_load), ("seat", seat_load), ("spare", loads_by_part.get(st["spare"], 0.))):
        st["loads"][key].append(val)
    def median(key):
        window = st["loads"][key]
        return sorted(window)[1] if len(window) == 3 else 0.
    for key, limit, part in (("pin", 12., "pins"), ("spare", 45., "new_fuse")):
        if median(key) > limit and part not in st["damage"]:
            st["damage"].add(part)
            if part == "new_fuse":
                UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS[st["spare"]] + "/Crack")).MakeVisible()
            env.event(part + "_damaged", median_N=round(median(key), 3))
    seat = median("seat")
    if (not st["mated"] and 15. <= seat <= 25.) or (st["mated"] and plug[0] <= 0.0):
        st["mated"] = not st["mated"]
        j = env.stage.GetPrimAtPath(M + "/PinDetent")
        low = -.0032 if st["mated"] else -.0001
        UsdPhysics.LimitAPI(j, "transZ").GetLowAttr().Set(low)
        UsdPhysics.DriveAPI(j, "transZ").GetTargetPositionAttr().Set(low if st["mated"] else 0.)
        if st["mated"]:
            env.event("socket_detent_passed", median_N=round(seat, 3))
    return {**_service_limits(env, st, angles, loads_by_part), "old_fuse_clip_tilt_deg": old_angle, "unsafe_pin_N": bad_load, "spare_head_N": loads_by_part.get(st["spare"], 0.),
            "cell_load_N": [loads_by_part.get(k, 0.) for k in ("old_cell", "new_cell")],
            "damage": sorted(st["damage"]), "mated": st["mated"]}


def extra_state(env):
    """30 Hz: the mechanisms' switches (above) and what verify.py reads: screw_deg, clamp, lid_opened, switches, knob_mm,
    old_r_mm, new_cell (r, tilt, height), pad_lift_mm, plug (depth, offset, tilt), ready, button_in_mm, hold_s, started."""
    st = _state(env); sp = env.spec; t = float(env.world.current_time)
    acc = _screws(env, st); mm = _knobs(env, st)
    pad = 1000.0 * (float(env.part_state("clip")["pos"][2]) - sp["cell"]["clip_rest_z"])
    old, new, plug = cell_geom(sp, env.part_state("old_cell")), cell_geom(sp, env.part_state("new_cell")), plug_geom(sp, env.part_state("connector"))
    service = _service_contacts(env, st, plug, acc)
    if not st["pulled"] and env.part_state("blown_fuse")["pos"][2] - sp["fusebox"]["deck_z"] > 0.001:
        st["pulled"] = True; env.event("fuse_pulled", label="declared: the blown fuse's grip in its socket let go")
    if not st["old_out"] and old[0] >= 22.0:
        st["old_out"] = True; env.event("old_cell_out", label="the old cell is out of the holder")
    ready = ready_state(env, st, pad); b = well_travel_mm(env, sp["reset"]["working_well"])
    if b >= PRESSED_MM:
        if st["since"] is None:
            st["since"], st["ready_all"], st["counted"] = t, True, False
        st["ready_all"] = st["ready_all"] and all(ready.values())
    else:
        st["since"] = None
    held = 0.0 if st["since"] is None else t - st["since"]
    if held >= HOLD_S and not st["counted"]:
        st["counted"] = True
        if st["ready_all"] and not st["started"]:
            st["started"] = True
            UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/ResetModule/Lamp/On")).MakeVisible()
            env.event("controller_started", held_s=round(held, 2), label="fuse, cell, address and connector right: the controller starts (green lamp)")
        elif not st["ready_all"]:
            env.event("reset_ignored", ready=ready, label="reset held for 3 s, but the controller does not start")
    return {**service, "screw_deg": [round(a, 2) for a in acc], "screw_max_deg": [round(a, 2) for a in st["max"]], "clamp": bool(st["clamp"]), "lid_opened": bool(st["opened"]),
            "switches": list(st["sw"]), "knob_mm": [round(v, 3) for v in mm], "old_r_mm": round(old[0], 2),
            "new_cell": [round(v, 3) for v in new], "pad_lift_mm": round(pad, 3), "plug": [round(v, 3) for v in plug], "ready": ready,
            "button_in_mm": round(b, 3), "hold_s": round(held, 3), "started": bool(st["started"])}


def hud(env):
    st = getattr(env, "_cp", None)
    if st is None:
        return ""
    a = [hand_sign(env.spec, k) * v for k, v in enumerate(st["acc"])]
    return (f"Measured: screws {a[0]:+.0f}° / {a[1]:+.0f}° · lid {'held' if st['clamp'] else 'free'} · switches {''.join(map(str, st['sw']))} "
            f"(label {''.join(map(str, env.spec['dip']['code']))}) · controller {'STARTED' if st['started'] else 'off'}")


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


# ------------------------------------------------------------------------------------------------ observing
def privileged_observation(env):
    sp = env.spec; st = _state(env); fb, cd, c, d, so, r = sp["fusebox"], sp["card"], sp["cell"], sp["dip"], sp["socket"], sp["reset"]
    o = {k: {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()} for k, s in ((k, env.part_state(k)) for k in PARTS if k != "clip")}
    o["lid"].update(size_m=sp["lid"]["size"], mass_kg=sp["lid"]["mass"], note="pos = the middle of the plate's underside; its top is flush with the rim when seated; an open notch round "
                    "each screw at the middle of its two short sides; a paper label (70 x 34 mm, not sealable) on top, its place not reported")
    fuse = ("blade fuse; pos = centre of the head's bottom face (on the deck when seated); local x = head thickness 5.1 mm, local y = head width 19.1 mm, the head is 12 mm tall; "
            "the blades (a 15.0 x 4.0 x 6.5 mm block) go into the socket below it")
    o["blown_fuse"].update(rating_A=sp["blown"]["rating_A"], color=sp["blown"]["color"], note=fuse)
    for s in cd["slots"]:
        o[s["part"]].update(rating_A=s["rating_A"], color=COLOR_NAMES[s["rating_A"]], start_slot=s["slot"], note=fuse)
    for k in ("old_cell", "new_cell"):
        o[k].update(r_m=CELL_R, thickness_m=CELL_T, mass_kg=CELL_MASS, note="pos = the middle of the cell's underside; smooth nickel (mu 0.1)")
    o["connector"].update(bbox_m=list(PLUG), key_groove="4.4 mm wide, 1.9 mm deep groove down the full height of the connector's local +y face")
    heads = []
    for k, h in enumerate(st["heads"]):
        p, q = h.get_world_pose()
        heads.append({"head_top_center_xyz": np.round(np.asarray(p, float), 5).tolist(), "slot_yaw_deg": round(_yaw(q), 2), "head_diameter_m": 2 * HEAD_R, "slot_width_m": SLOT_W,
                      "slot_depth_m": SLOT_D, "turned_deg": round(st["acc"][k], 1)})
    fx = {"enclosure": {"center_xy": sp["enclosure"]["center_xy"], "outer_m": list(ENC), "rim_z": sp["enclosure"]["rim_z"], "floor_z": sp["enclosure"]["floor_z"],
                        "lid_seat_z": sp["lid"]["seat_z"], "lid_side_play_m": LID_GAP, "yaw_deg": 0.0},
          "screws": heads, "screws_note": "the slot runs along slot_yaw_deg + 90 deg; turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hands are not reported",
          "lid_clamp": "holds the lid" if st["clamp"] else "released", "lid_rest_area_xy": list(REST_XY),
          "fuse_box": {"center_xy": fb["center_xy"], "yaw_deg": fb["yaw_deg"], "deck_z": fb["deck_z"], "col_pitch_m": round(COL_PITCH, 5), "row_pitch_m": round(ROW_PITCH, 5),
                       "sockets": [{k: s[k] for k in ("row", "col", "xy", "rating_A")} for s in fb["sockets"]],
                       "note": "rows run along the box's x (1.5 mm gaps between broad faces), 4.0 mm gaps between the head ends of the rows; a rim 8 mm high 4 mm outside the outer heads"},
          "blown_socket": {"row": fb["target"]["row"], "col": fb["target"]["col"], "xy": fb["target"]["xy"], "pocket_m": list(POCKET), "mouth_chamfer_m": CHAMFER},
          "spare_card": {"center_xy": cd["center_xy"], "yaw_deg": cd["yaw_deg"], "top_z": cd["top_z"], "slots": [{"slot": s["slot"], "xy": s["xy"]} for s in cd["slots"]]},
          "scrap_bin": {"center_xy": sp["bin"]["center_xy"], "inner_size_m": sp["bin"]["inner"], "floor_top_z": sp["bin"]["floor_z"], "rim_z": sp["bin"]["rim_z"]},
          "board": {"x": [round(c["holder_xy"][0] + v, 5) for v in BOARD[0]], "y": [round(c["holder_xy"][1] + v, 5) for v in BOARD[1]], "top_z": c["floor_z"]},
          "cell_holder": {"center_xy": c["holder_xy"], "floor_z": c["floor_z"], "pocket_r_m": POCKET_R, "wall_r_m": WALL_R, "wall_height_m": WALL_H, "open_side": "+x (the front half has no wall)",
                          "lip": {"inner_r_m": LIP_R, "underside_above_floor_m": LIP_Z0}, "notch": {"center_deg": 180.0, "half_width_deg": NOTCH_DEG},
                          "coil_behind": {"x": [round(c["holder_xy"][0] + v, 5) for v in COIL[0]], "height_above_board_m": COIL[2]},
                          "clip_pad_local_m": {"x": [PAD[0], PAD[1] + PAD_CHAMFER[0]], "y": [PAD[2], PAD[3]]}},
          "spent_cell_tray": {**c["tray"], "wall_top_z": round(F + CELL_TRAY[3], 5)},
          "switches": {"module_top_z": d["top_z"], "label_setting": ["ON" if v else "OFF" for v in d["code"]], "on_dir": "+y", "window_m": [WIN_X, round(WIN_Y, 5)], "knob_m": list(KNOB),
                       "travel_m": TRAVEL, "gap_m": GAP, "switch": [{"n": k, "window_top_center_xyz": [round(d["center_xy"][0] + sw_x(k), 5), d["center_xy"][1], d["top_z"]],
                                                                    "state": "ON" if st["sw"][k - 1] else "OFF"} for k in range(1, N_SW + 1)],
                       "note": "how deep the knobs sit and how hard they snap over are not reported"},
          "socket": {"center_xy": so["center_xy"], "mouth_z": so["mouth_z"], "floor_z": so["floor_z"], "blocks_top_z": so["blocks_top_z"], "slot_width_m": SLOT_GAP, "slot_direction": "world x",
                     "note": "keyed: a rib on ONE of the two long cavity walls (+y or -y; which one is not reported) fits the connector's groove"},
          "reset": {"hole_top_center_xyz": [*r["center_xy"], r["top_z"]], "well_top_centres_xyz": [[*xy,r["top_z"]] for xy in well_centres(r)], "hole_diameter_m": 2 * HOLE_R, "button_in_mm": round(contacted_travel_mm(env), 3), "controller_started": bool(st["started"]),
                    "note": "button_in_mm measures the cap currently in tool contact, zero when clear. The working well is the deepest of the three; the other two carry delicate test contacts. The button travels 0.6 mm against a spring (3 N at the stop)"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": o, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)", "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70, "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 7 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service bench would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "enclosure": ((0.56, 0.0, 1.42), (0.50, 0.0, 0.82), 32.0),            # from above: the lid and its label, later the stations
        "fuses_and_slot": ((0.66, -0.06, 1.08), (0.49, 0.09, 0.83), 32.0),    # down onto the fuse box and the slot between the blocks
        "battery_board": ((0.52, -0.20, 1.02), (0.45, -0.03, 0.80), 34.0),    # onto the cell holder and its board
        "switches": ((0.64, -0.12, 1.02), (0.565, -0.04, 0.82), 42.0),        # onto the switch bank and the reset hole
        "bench_right": ((0.70, -0.62, 1.22), (0.38, -0.32, 0.79), 24.0),      # spare-fuse card, connector, scrap bin
        "bench_left": ((0.78, 0.60, 1.30), (0.42, 0.43, 0.78), 24.0),         # the lid rest area
    }
