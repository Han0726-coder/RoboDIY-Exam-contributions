"""Scene module of the RoboDIY Exam task replace-the-phone-battery (long-running, hard).

A rugged outdoor phone (165 x 82 x 16 mm) lies face down in a repair cradle on an ESD bench; its battery is worn. The back
cover lies flush in the phone's side wall, held by two small captive slotted screws in two opposite corners and by snap
clips along both long sides, reached through narrow pry windows. Under it: the battery (90 x 54 x 7 mm) glued into a
tight pocket, and its connector, a low press-stud plug on a short flex, between fragile parts. On the bench: the new battery
in its tray, a red bin, a grey foam rest beside the phone and a taped area beyond the cover ribbon’s reach.

The mechanisms are those of phone-back-cover-off (clips, pry windows), service-the-control-panel (screws, clamp, label that
does not seal), repair-the-failed-server-node (spring of a contact pushed home, latch made at the end) and
ribbon-cable-out-of-connector (small connector among fragile parts).

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or a
part can touch is a real PhysX collider; the bay around the cell is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * Screw0, Screw1: links of fixed-base articulations, a revolute joint with Coulomb friction (hidden torque and thread hand)
    and a one-sided stop at the seat;
  * CoverClamp*: a fixed joint world -> cover, released while both screws are backed out >= 1 turn; made again when the cover
    is seated, every clip has clicked and both screws are back within 30 deg of their seat, in any order;
  * Clip*: each snap clip, a breakable D6 joint world -> cover that resists only pull-off (hidden places and break forces);
    ClipSpring*: once the cover has been off, an open clip pushes its edge up with a spring over the last 1.2 mm (hidden
    force); held home there for 0.1 s, the clip clicks: a new such breakable joint;
  * FlexOld, FlexNew: each battery's flex tail, a D6 joint battery -> plug (soft springs, +-1.5 mm sideways, 6 mm up,
    1.5 mm down; the old one 2.5 mm down: more than the 1.8 mm at which it tears);
  * PlugHold: the old plug's snap on its socket, a breakable D6 joint that resists only pull-off (hidden force);
  * CableGuide, CableHold*, CableStud0/1, CableFlex_*: the rotated cover plug, its studs and its free tail attached to the cover;
  * Strip_tab_a/b: outward sliding adhesive ends, with hidden steady resistance, velocity drag and hidden release travel.
  * Glue0, Glue1: vertical load-sensing springs holding the battery until both strips have been extracted;
  * StudSpring0, 1: the socket's two press studs push the new plug up over its last 1 mm (hidden force); with both ends of
    the plug home at once for 0.1 s it clicks: PlugHoldNew*, a breakable joint like PlugHold.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "replace-the-phone-battery"
TITLE = "Phone battery change: back cover, connector and battery"
GOAL = ("Replace the phone's worn battery: undo the two screws, open the cover onto the foam rest, unplug its ribbon, then unplug, draw out both strips and remove the old battery and put "
        "it into the red bin, lay the new one in and reconnect both plugs, then press the cover on again and tighten the screws.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
M = ROOT + "/Mech"
SEED_BASE = 187000
FOOTER = ("Tool change and 3D print = assumed black-box service · screws, cover clips, flex tails, connector snap and glue = declared "
          "joints (hidden places, thread hands and forces)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 6 prints). Hidden: thread hands, clips, strip resistance and travel, connector forces, label side."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.72, 1.36), (0.42, 0.01, 0.80), 33.0)
PIP_OFF = (0.09, -0.13, 0.11)
PIP_FOCAL = 48.0
PARTS = {"cover": ROOT + "/Cover", "old_battery": ROOT + "/OldBattery", "old_plug": ROOT + "/OldPlug",
         "new_battery": ROOT + "/NewBattery", "new_plug": ROOT + "/NewPlug", "cable_plug": ROOT + "/CablePlug"}
SEALABLE = {"cover": True, "old_battery": True, "new_battery": True, "old_plug": False, "new_plug": False, "cable_plug": False}
TABS = ("tab_a", "tab_b")
for key in TABS:
    PARTS[key] = ROOT + "/" + key
    SEALABLE[key] = False
DECLARED_JOINTS = [M + "/"]
FRICTION_ANCHORS = True
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# ---- heights
PHONE_Z0 = BT + 0.008                         # the phone's (face-down) underside, on the cradle's pad
ZT = PHONE_Z0 + 0.016                         # the frame's top = the seated cover's top
COVER_T = 0.0025
ZS = ZT - COVER_T                             # the cover's seat: the top of the rim
ZSLOT = ZS - 0.004                            # floor of the slot under the cover's edge
ZI = ZS - 0.0080                              # floor of the battery pocket
ZP = ZI + 0.0030                              # top of the circuit board
# ---- cover and frame (phone frame: x along its length, y across)
HL, HW = 0.080, 0.0385                        # the cover: half length, half width
SEAM, WALL_W, RC = 0.0006, 0.0019, 0.005      # seam round the cover, the side wall's thickness, the frame's inner corner radius
NOTCH = 0.015                                 # the cover's square cut-outs round the two screws (corners +x+y and -x-y)
SCREW_LOCAL = ((HL - 0.0075, HW - 0.0075), (-HL + 0.0075, -HW + 0.0075))
RIM_IN, RIM_W = 0.0030, 0.0030                # the rim under the cover: inset from its edge, wall
WIN_U, WIN_W, WIN_SILL, WIN_TOP = (-0.050, -0.025, 0.0, 0.025, 0.050), 0.016, 0.0002, 0.0015   # pry windows
CLIP_Y = HW - RIM_IN - RIM_W / 2
COVER_MASS, COVER_MU, COVER_CH = 0.050, 0.15, 0.0005
PAD_X, PAD_T = (0.032, 0.063), 0.0003         # the ribbed rubber pads on the cover: |x| range, height
PROUD, CLIP_CLICK = 0.0012, 0.00025           # an open clip holds the cover's edge up this much; held below this it clicks
# ---- screws (service-the-control-panel)
HEAD_R, HEAD_H = 0.0050, 0.005
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003
HEAD_BELOW_TOP = 0.0010
LOOSE_DEG, TIGHT_DEG = 360.0, 30.0
OFF_UP, OFF_ASIDE = 15.0, 10.0                # mm: the cover is off the phone (inside the frame it can move less than 1 mm sideways)
# ---- battery and its pocket
BATT, BATT_MASS, PLAY = (0.090, 0.054, 0.007), 0.070, 0.0015
POCKET_X0 = -0.065                            # the pocket's end at -x; its walls: +-(width + play) / 2
BX = POCKET_X0 + (BATT[0] + PLAY) / 2         # the seated battery's centre
LABEL = (0.026, BATT[1] - 0.002)              # the warning label across its face (paper: not sealable)
GLUE_X, GLUE_K = 0.030, 1.0e4
TAB_X, TAB_Y = -.066, (-.011, .011)
TAB_SIZE = (.0009, .0064, .0068)
TAB_Z = ZI + .00035 + TAB_SIZE[2] / 2
STRIP_DRAG = 180.0                 # N per m/s of outward travel
STRIP_LIMIT, ANGLE_LIMIT, GRIP_LIMIT, CELL_LIMIT = 18., 25., 48., 16.
# ---- connector: press-stud plug (its frame: the middle of its shell's underside; long side along y) and socket
PX = 0.037                                    # its place along the phone
PLUG, CAV, ROOF = (0.0060, 0.0120, 0.0030), (0.0040, 0.0090), 0.0012
LUG = (0.0025, 0.0080, 0.0021, 0.0028)        # the lug on its +x side: out, width, its underside and top above the shell's underside
CHIP = (0.0044, 0.0060, 0.0008)               # the fuse chip on the middle of its top (must not be pressed)
STUD, STUD_CH = (0.0030, 0.0080, 0.0020), 0.0005
PLUG_Z = ZP + 0.0002                          # seated: the shell's underside
PLUG_MASS, PLUG_I = 0.030, 1e-5
FLEX_UP, FLEX_SIDE = 0.0030, 0.0015           # the free plug floats this much above its seat; its play sideways
FLEX_DOWN = {"old": 0.0025, "new": 0.0015}    # the flex goes taut when the battery is this much higher against its plug
FLEX_TEAR, LIFTED = 1.8, 0.2                  # mm: the old battery's highest corner this much up with its plug on; no longer lying when the plug comes off
STUD_UP, PLUG_CLICK, STUD_Y, CLICK_ROWS = 0.0010, 0.0003, 0.0045, 3    # held home for 0.1 s (rows at 30 Hz), a plug or a clip clicks: neither does when dropped
# fragile parts round the connector (red outline): x0, x1, y0, y1 from the socket's centre, height above the board
FRAGILE = {"CoilA": (-0.004, 0.009, 0.0082, 0.0132, 0.004), "CoilB": (-0.004, 0.009, -0.0132, -0.0082, 0.004), "Row": (0.0115, 0.0165, -0.0132, 0.0132, 0.004)}
# ---- on the bench
BIN = {"inner": (0.130, 0.100), "wall_h": 0.030, "wall_t": 0.003, "floor_t": 0.003}
TRAY = {"inner": (0.126, 0.126), "wall_h": 0.008, "wall_t": 0.003, "floor_t": 0.003}
REST = (0.185, 0.100)
FOAM = {"inner": (0.172, 0.087), "wall_h": 0.002, "wall_t": 0.002, "floor_t": 0.003}
CABLE_X, CABLE_Y = 0.057, 0.0205
CABLE_BOARD = ZP + 0.00035
CABLE_SEAT = CABLE_BOARD + 0.0002
CABLE_REACH = 0.084
CABLE_YAW = -90.0
RIBBON = ROOT + "/CoverRibbon"


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: float(rng.uniform(a, b))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    px, py, yaw = 0.47 + j(.015), 0.00 + j(.015), j(8.0)
    W = lambda x, y: r5([px + _rot(yaw, x, y)[0], py + _rot(yaw, x, y)[1]])   # noqa: E731
    oy = j(.007)                              # the connector's place across the phone
    slots, torque = [j(90.), j(90.)], u(.30, .50)
    hands = ["left" if rng.random() < 0.5 else "right" for _ in range(2)]
    m, span = int(rng.integers(3, 5)), 0.110  # hidden: 3 or 4 pairs of clips
    us = [round(-span / 2 + span * k / (m - 1) + j(.007), 4) for k in range(m)]
    clips = [{"u": x, "side": s, "break_N": round(u(24., 32.), 2), "press_N": round(u(5., 9.), 2)} for x in us for s in (-1, 1)]
    label = [float(rng.choice([-1, 1])) * u(.010, .013) for _ in range(2)]
    plug_pull, plug_press = u(4., 10.), u(8., 14.)
    rng.random()                              # retain the original tray and connector draws
    turned = float(rng.choice([90., -90., 180.]))
    bin_xy, tray_xy, rest_xy = r5([0.44 + j(.015), -0.24 + j(.015)]), r5([0.33 + j(.012), 0.26 + j(.012)]), r5([0.55, 0.25])
    nyaw = yaw + turned + j(4.0)
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008], "clear_top_z": ZT + 0.05,
        "phone": {"center_xy": r5([px, py]), "yaw_deg": round(yaw, 3), "top_z": round(ZT, 5), "cover_seat_z": round(ZS, 5), "slot_floor_z": round(ZSLOT, 5),
                  "pocket_floor_z": round(ZI, 5), "board_top_z": round(ZP, 5)},
        "screws": {"xy": [W(*p) for p in SCREW_LOCAL], "head_top_z": round(ZT - HEAD_BELOW_TOP, 5), "slot_yaw_deg": [round(s, 3) for s in slots],
                   "friction_torque_Nm": round(torque, 4), "thread_hand": hands},
        "clips": clips,
        "battery": {"seat_xy": W(BX, 0.0), "seat_z": round(ZI, 5), "label_x": {"old": round(label[0], 5), "new": round(label[1], 5)}},
        "connector": {"offset_y": round(oy, 5), "xy": W(PX, oy), "seat_z": round(PLUG_Z, 5), "pull_N": round(plug_pull, 3), "press_N": round(plug_press, 3)},
        "bin": {"center_xy": bin_xy, "inner": list(BIN["inner"]), "floor_z": round(BT + BIN["floor_t"], 5), "rim_z": round(BT + BIN["floor_t"] + BIN["wall_h"], 5)},
        "tray": {"center_xy": tray_xy, "yaw_deg": round((nyaw + 45.0) % 90.0 - 45.0, 3), "inner": list(TRAY["inner"]), "floor_z": round(BT + TRAY["floor_t"], 5)},
        "new_battery": {"yaw_deg": round((nyaw + 180.0) % 360.0 - 180.0, 3), "turned_deg": turned},
        "rest_xy": rest_xy, "foam_xy": W(0, 0.100),
        "cable": {"xy": W(CABLE_X, CABLE_Y), "seat_z": CABLE_SEAT, "yaw_deg": round(yaw + CABLE_YAW, 3),
                  "pull_N": round(u(4., 10.), 3), "press_N": round(u(8., 14.), 3)},
        "strips": [{"xy": W(TAB_X, y + j(.0007)), "resistance_N": round(u(5., 9.), 3),
                    "travel_m": round(u(.045, .070), 4)} for y in TAB_Y],
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["screws.thread_hand", "screws.friction_torque_Nm", "clips", "battery.label_x", "strips.resistance_N", "strips.travel_m", "connector.pull_N", "connector.press_N", "cable.pull_N", "cable.press_N"],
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
    for f in (add_phone, add_board, add_screws, add_cover, add_batteries, add_cover_cable, add_strips, add_bench_items):
        info[f.__name__[4:]] = f(A, spec)
    return info


# ----------------------------------------------------------------------------------------------------- small helpers
def _solid(A, path, c, sz, mat, pm, bevel=.0006, offset=.0005):
    """A static (or a body's) box: visual + collider."""
    A.box(path, c, sz, mat, bevel)
    return A.collider_box(path + "_col", c, sz, pm, offset)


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


def _inertia(prim, i):
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(i, i, i))


def _part(A, path, xyz, yaw, mass, recovery):
    """A battery or its plug. A small penetration is resolved gently, at `recovery` m/s: at the library's 0.5 a thin part jumps 2 mm
    in one step; at 0.05 a foot sinks into the plug while the studs push it up, and a level press tips it (0.08 to 0.2 press well)."""
    p = S.rigid(A, path, xyz, yaw, mass); PhysxSchema.PhysxRigidBodyAPI(p).CreateMaxDepenetrationVelocityAttr(recovery)
    return p


def _joint(stage, path, body, p0, yaw=0.0, p1=(0, 0, 0), body0=None, limits=None, enabled=True):
    """A D6 joint (world or body0) -> body; `limits`: {axis: (low, high)}, low > high locks an axis; the others are free."""
    j = UsdPhysics.Joint.Define(stage, path); prim = j.GetPrim()
    if body0:
        j.CreateBody0Rel().SetTargets([Sdf.Path(body0)])
    j.CreateBody1Rel().SetTargets([Sdf.Path(body)])
    for ax, (lo, hi) in (limits or {}).items():
        la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(float(lo)); la.CreateHighAttr(float(hi))
    PhysxSchema.PhysxJointAPI.Apply(prim); _frames(j, p0, _quat_z(yaw), p1)
    j.CreateCollisionEnabledAttr(body0 is None); j.CreateJointEnabledAttr(bool(enabled))
    return j


def _spring(j, axis, k, d, target=0.0):
    dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis); dr.CreateTypeAttr("force")
    dr.CreateStiffnessAttr(float(k)); dr.CreateDampingAttr(float(d)); dr.CreateTargetPositionAttr(float(target))


def _fixed(stage, path, body, pos, quat):
    j = UsdPhysics.FixedJoint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)])
    _frames(j, pos, Gf.Quatf(*[float(v) for v in quat]))


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _frustum(hx, hy, z0, z1, ch):
    """A block about the z axis whose top edges are chamfered by ch."""
    return _box((-hx, -hy, z0), (hx, hy, z1 - ch)) + _box((-hx + ch, -hy + ch, z1 - ch), (hx - ch, hy - ch, z1))


def _w(spec, lx, ly, z):
    """A point of the phone's frame in the world."""
    p = spec["phone"]; x, y = _rot(p["yaw_deg"], lx, ly)
    return (p["center_xy"][0] + x, p["center_xy"][1] + y, z)


# ------------------------------------------------------------------------------------------------- the phone (static)
def end_rails(side, low, high):
    """Leave a narrow lane through the short frame end in front of each pull tab."""
    if side > 0:
        return [(low, high)]
    return [(a, b) for a, b in ((low, -.0195), (-.0025, .0025), (.0195, high)) if b > a]


def frame_walls():
    """Convex pieces of the side wall round the cover (inner outline: the cover + the seam), from the slot's floor to the top,
    with the pry windows in both long sides (phone-back-cover-off); its corners are filled with 45 deg wedges."""
    hx, hy, w = HL + SEAM, HW + SEAM, WALL_W; out = []
    for s in (-1, 1):
        x0, x1 = sorted((s * hx, s * (hx + w)))
        for lo, hi in end_rails(s, -hy-w, hy+w):
            out.append(_box((x0, lo, ZSLOT), (x1, hi, ZT)))
        y0, y1 = sorted((s * hy, s * (hy + w))); x = -hx
        for u in WIN_U:
            a, b = u - WIN_W / 2, u + WIN_W / 2
            out += [_box((x, y0, ZSLOT), (a, y1, ZT)), _box((a, y0, ZSLOT), (b, y1, ZSLOT + WIN_SILL)), _box((a, y0, ZS + WIN_TOP), (b, y1, ZT))]
            x = b
        out.append(_box((x, y0, ZSLOT), (hx, y1, ZT)))
    for sx, sy in ((1, -1), (-1, 1)):         # the two corners without a screw
        out.append([[sx * (hx - a), sy * (hy - b), z] for a, b in ((0, 0), (RC * .55, 0), (0, RC * .55)) for z in (ZSLOT, ZT)])
    return out


def add_phone(A, spec):
    """The cradle (pad, four side stops, two hold-down feet), the phone's body with its pocket, rim and side wall."""
    p = spec["phone"]; P = ROOT + "/Phone"; C = ROOT + "/Cradle"
    orange = A.mat("CradleOrange", (.90, .36, .06), .7); black = A.mat("RuggedFrame", (.10, .11, .12), .65); accent = A.mat("FrameAccent", (.80, .55, .05), .5)
    inner = A.mat("PhoneInside", (.17, .18, .20), .5, .5); pm = A.pmat("phone_frame", .3, .25); pc = A.pmat("cradle", .6, .5)
    hx, hy = HL + SEAM + WALL_W, HW + SEAM + WALL_W
    A.xform(C, (*p["center_xy"], 0.0), p["yaw_deg"]); A.xform(P, (*p["center_xy"], 0.0), p["yaw_deg"])
    _solid(A, C + "/Pad", (0, 0, BT + 0.004), (2 * hx + 0.030, 2 * hy + 0.024, 0.008), orange, pc, .002)
    zc = PHONE_Z0 + 0.005
    for s in (-1, 1):
        _solid(A, C + f"/StopX{'p' if s > 0 else 'n'}", (s * (hx + 0.0035), 0, (PHONE_Z0 + zc) / 2), (0.007, 0.050, zc - PHONE_Z0), orange, pc, .001)
        for q in (-1, 1):
            _solid(A, C + f"/StopY{(s + 1) // 2}{(q + 1) // 2}", (q * 0.070, s * (hy + 0.0035), (PHONE_Z0 + zc) / 2), (0.012, 0.007, zc - PHONE_Z0), orange, pc, .001)
            A.prism(C + f"/Bolt{(s + 1) // 2}{(q + 1) // 2}", (q * (hx + 0.010), s * (hy + 0.006), BT + 0.0095), 0.003, 0.003, A.mat("ZincSteel", (.62, .63, .65), .35, .9), 6)
    _solid(A, P + "/Back", (0, 0, (PHONE_Z0 + ZI) / 2), (2 * hx, 2 * hy, ZI - PHONE_Z0), black, pm, .001)
    ix, iy = HL - RIM_IN - RIM_W, HW - RIM_IN - RIM_W                      # the interior, inside the rim
    for s in (-1, 1):                                                       # the slot's floor, all round
        q = "p" if s > 0 else "n"
        for k, (lo, hi) in enumerate(end_rails(s, -hy, hy)):
            _solid(A, P + f"/BaseX{q}{k}", (s*(ix+hx)/2, (lo+hi)/2, (ZI+ZSLOT)/2),
                   (hx-ix, hi-lo, ZSLOT-ZI), black, pm, .0003)
        _solid(A, P + f"/BaseY{q}", (0, s * (iy + hy) / 2, (ZI + ZSLOT) / 2), (2 * ix, hy - iy, ZSLOT - ZI), black, pm, .0003)
        # the rim that carries the cover: it leaves the two screw corners free
        a, b = sorted((s * (HL - NOTCH - 0.001), -s * (HL - RIM_IN)))
        _solid(A, P + f"/RimY{q}", ((a + b) / 2, s * (iy + RIM_W / 2), (ZSLOT + ZS) / 2), (b - a, RIM_W, ZS - ZSLOT), inner, pm, .0002)
        a, b = sorted((s * (HW - NOTCH - 0.001), -s * iy))
        for k, (lo, hi) in enumerate(end_rails(s, a, b)):
            _solid(A, P + f"/RimX{q}{k}", (s*(ix+RIM_W/2), (lo+hi)/2, (ZSLOT+ZS)/2),
                   (RIM_W, hi-lo, ZS-ZSLOT), inner, pm, .0002)
        x, y = SCREW_LOCAL[(1 - s) // 2]; zb = ZT - HEAD_BELOW_TOP - HEAD_H - 0.001
        _solid(A, P + f"/Boss{q}", (x, y, (ZI + zb) / 2), (0.011, 0.011, zb - ZI), inner, pm, .0003)
    for k, pts in enumerate(frame_walls()):
        _hull(A, P + f"/Wall{k:02d}", pts, black, pm, .0003)
    # the battery pocket: chamfered ribs along both sides, a stop at each end
    x0, x1, h = POCKET_X0, POCKET_X0 + BATT[0] + PLAY, (BATT[1] + PLAY) / 2
    for s in (-1, 1):
        lo, hi = sorted((s * h, s * iy)); A.make_collider(A.chamfered_bar(P + f"/PocketY{'p' if s > 0 else 'n'}", (x0, lo, ZI), (x1, hi, ZI + 0.005), 1, -s, .0012, True, inner), pm, .0003)
    for k, (lo, hi) in enumerate(end_rails(-1, -iy+.0072, iy)):
        A.make_collider(A.chamfered_bar(P + f"/PocketXn{k}", (-ix, lo, ZI), (x0, hi, ZI+.003),
                                        0, 1, .0012, True, inner), pm, .0003)
    A.make_collider(A.chamfered_bar(P + "/PocketXp", (x1, -iy, ZI), (x1 + 0.002, iy, ZI + 0.0024), 0, -1, .0009, True, inner), pm, .0003)
    for s in (-1, 1):
        A.box(P + f"/Grip{'p' if s > 0 else 'n'}", (0, s * hy, PHONE_Z0 + 0.0035), (0.060, 0.0008, 0.003), accent, .0003)
    return P


def add_board(A, spec):
    """The circuit board beside the battery with the connector's socket and the fragile parts round it (a red outline)."""
    c = spec["connector"]; oy = c["offset_y"]; P = ROOT + "/Phone"; pm = A.pmat("pcb", .35, .30); ix, iy = HL - RIM_IN - RIM_W, HW - RIM_IN - RIM_W
    green = A.mat("PCBGreen", (.05, .28, .15), .5); gold = A.mat("PadGold", (.80, .62, .25), .3, .9); black = A.mat("ChipBlack", (.05, .05, .06), .55)
    red = A.mat("OutlineRed", (.80, .05, .04), .5); brown = A.mat("CoilBrown", (.36, .20, .10), .45); tan = A.mat("CapTan", (.66, .50, .30), .5)
    x0, x1 = POCKET_X0 + BATT[0] + PLAY + 0.002, ix - 0.010
    _solid(A, P + "/Board", ((x0 + x1) / 2, 0, (ZI + ZP) / 2), (x1 - x0, 2 * iy, ZP - ZI), green, pm, .0002, .0003)
    stud = np.array(_frustum(STUD[0] / 2, STUD[1] / 2, ZP, ZP + STUD[2], STUD_CH)) + np.array([PX, oy, 0.0])
    _hull(A, P + "/Socket", stud, gold, pm, .0002)
    for n, (a, b, y0, y1, h) in FRAGILE.items():
        _solid(A, P + "/Fragile" + n, (PX + (a + b) / 2, oy + (y0 + y1) / 2, ZP + h / 2), (b - a, y1 - y0, h), brown if "Coil" in n else tan, pm, .0003, .0003)
    a, b, h, w = -0.0050, 0.0175, 0.0142, 0.0006
    for n, cc, sz in (("Yp", ((a + b) / 2, h), (b - a, w)), ("Yn", ((a + b) / 2, -h), (b - a, w)), ("Xp", (b, 0), (w, 2 * h))):
        A.box(P + "/Outline" + n, (PX + cc[0], oy + cc[1], ZP + 0.0001), (*sz, 0.0002), red, .00005)
    # The sideways socket sits on a raised board pad. Its lug faces the phone centre.
    C = P + "/CableBoard"
    A.xform(C, (CABLE_X, CABLE_Y, CABLE_BOARD), CABLE_YAW)
    _solid(A, C + "/Pad", (0, 0, (ZP - CABLE_BOARD) / 2), (.022, .017, CABLE_BOARD - ZP), green, pm, .0001)
    _hull(A, C + "/Socket", _frustum(STUD[0]/2, STUD[1]/2, 0, STUD[2], STUD_CH), gold, pm, .0002)
    for name, center, size, material in [
        ("Coil", (.001, .0105), (.012, .004), brown), ("Row", (.014, .001), (.005, .009), tan)]:
        _solid(A, C + "/Fragile" + name, (*center, .002), (*size, .004), material, pm, .0003, .0003)
        A.box(C + "/Outline" + name, (*center, .00005), (size[0]+.001, size[1]+.001, .0001), red, .00005)
    for k in range(2):                                                      # chips further along the board (visual)
        A.box(P + f"/Chip{k}", (0.0620, -0.021 + 0.018 * k, ZP + 0.0006), (0.008, 0.012, 0.0012), black, .0002)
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


# --------------------------------------------------------------------------------------------- the cover (a free part)
def add_cover(A, spec):
    """The back cover (origin = the middle of its underside): a plate with a square cut-out round each screw, its lower
    edges chamfered, a ribbed rubber pad at each end where no cup seals; flat camera glass (visual)."""
    p = spec["phone"]; P = PARTS["cover"]; S.rigid(A, P, (*p["center_xy"], ZS), p["yaw_deg"], COVER_MASS)
    olive = A.mat("CoverOlive", (.20, .26, .20), .35, .1); rub = A.mat("CoverRubber", (.05, .055, .05), .9); glass = A.mat("CameraGlass", (.01, .01, .015), .08, .4)
    pm = A.pmat("cover_pc", COVER_MU, COVER_MU, "min"); c, T = COVER_CH, COVER_T; n = NOTCH; k = 0.0035
    # exact boxes collide (cooked hulls of so thin a plate are up to 0.6 mm off); the visual pieces have cut corners
    full = [(-HL + n, -HW), (HL - n, -HW), (HL - n, HW), (-HL + n, HW)]
    right = [(HL - n - .0001, -HW), (HL - k, -HW), (HL, -HW + k), (HL, HW - n), (HL - n - .0001, HW - n)]
    left = [(-x, -y) for x, y in right]
    for name, poly in (("Main", full), ("EndP", right), ("EndN", left)):
        inset = [(math.copysign(min(abs(x), HL - c), x), math.copysign(min(abs(y), HW - c), y)) for x, y in poly]
        _hull(A, P + "/" + name, [[x, y, 0.0] for x, y in inset] + [[x, y, z] for x, y in poly for z in (c, T)], olive)
    for name, (x0, x1, y0, y1) in (("Main", (-HL + n, HL - n, -HW, HW)), ("EndP", (HL - n, HL - k, -HW, HW - n)), ("EndN", (-HL + k, -HL + n, -HW + n, HW)),
                                   ("TipP", (HL - k, HL, -HW + k, HW - n)), ("TipN", (-HL, -HL + k, -HW + n, HW - k))):
        A.collider_box(P + f"/{name}_col", ((x0 + x1) / 2, (y0 + y1) / 2, T / 2), (x1 - x0, y1 - y0, T), pm, .0003)
    for s, q in ((-1, "N"), (1, "P")):
        sz = (PAD_X[1] - PAD_X[0], 2 * HW - 0.008, PAD_T); x = s * (PAD_X[0] + PAD_X[1]) / 2
        A.make_collider(A.box(P + f"/RibLabel{q}", (x, 0, T + PAD_T / 2), sz, rub, .0001), A.pmat("cover_rubber", .6, .5), .0003)
        for i in range(8):
            A.box(P + f"/Rib{q}{i}", (x + (i - 3.5) * 0.0037, 0, T + PAD_T + 0.00005), (0.0012, 2 * HW - 0.010, 0.0001), olive, .00003)
    for i, y in enumerate((-0.020, -0.006, 0.008)):
        A.prism(P + f"/Lens{i}", (HL - 0.0080, y, T + 0.00005), 0.0045, 0.0001, glass, 28)
    A.box(P + "/Brand", (0.0, 0.0, T + 0.00003), (0.004, 0.022, 0.00006), A.mat("BrandGrey", (.45, .48, .45), .4), .00002)
    return P


# ------------------------------------------------------------------------------------------- the batteries, their plugs
def _battery(A, key, xyz, yaw, label_x, colour, tag):
    """A battery (origin = the middle of its underside) with its warning label, and its plug on the flex tail at its +x end."""
    B, Q = PARTS[key + "_battery"], PARTS[key + "_plug"]; X, Y, Z = BATT; oy = tag["oy"]
    _part(A, B, xyz, yaw, BATT_MASS, 0.05)
    body = A.mat(f"Pouch{key}", colour, .35, .3); pm = A.pmat("battery_pouch", .35, .30, "min")
    _hull(A, B + "/Pouch", (np.array(_frustum(X / 2, Y / 2, 0.0, Z, .0006)) * np.array([1, 1, -1]) + np.array([0, 0, Z])).tolist(), body)
    A.collider_box(B + "/Pouch_col", (0, 0, Z / 2), (X, Y, Z), pm, .0002)
    A.make_collider(A.box(B + "/Label", (label_x, 0, Z + 0.00005), (*LABEL, 0.0001), A.mat("LabelYellow", (.90, .74, .10), .8), .00003), A.pmat("paper", .5, .45), .0003)
    ink = A.mat("LabelInk", (.03, .03, .04), .6)
    A.box(B + "/LabelBar", (label_x - 0.009, 0, Z + 0.00012), (0.004, 0.044, 0.00004), ink, .00001)
    for k in range(3):
        A.box(B + f"/LabelText{k}", (label_x - 0.001 + 0.0045 * k, 0.004 * (k % 2), Z + 0.00012), (0.0015, 0.034 - 0.006 * k, 0.00004), ink, .00001)
    A.box(B + "/State", (X / 2 - 0.004, -Y / 2 + 0.008, Z + 0.00004), (0.005, 0.010, 0.00008), A.mat("State" + key, tag["mark"], .5), .00002)
    amber = A.mat("FlexAmber", (.75, .45, .08), .5); dx, dz = PX - BX, PLUG_Z - ZI + tag["up"]
    r = _rot(yaw, dx, oy); _part(A, Q, (xyz[0] + r[0], xyz[1] + r[1], xyz[2] + dz), yaw, PLUG_MASS, 0.10); _inertia(A.stage.GetPrimAtPath(Q), PLUG_I)
    _plug_shell(A, Q, amber)
    j = _joint(A.stage, M + "/Flex" + key.capitalize(), Q, (dx, oy, PLUG_Z - ZI), body0=B, limits={"transX": (-FLEX_SIDE, FLEX_SIDE), "transY": (-FLEX_SIDE, FLEX_SIDE),
               "transZ": (-FLEX_DOWN[key], .006), "rotX": (-8, 8), "rotY": (1, -1), "rotZ": (1, -1)})
    _spring(j, "transX", 250, 4); _spring(j, "transY", 250, 4); _spring(j, "transZ", 400, 5, FLEX_UP); _spring(j, "rotX", 1e-3, 1e-5)
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(Q)).CreateFilteredPairsRel().SetTargets([Sdf.Path(B)])


def _plug_shell(A, Q, amber):
    blk = A.mat("PlugBlack", (.04, .04, .045), .5); pq = A.pmat("plug_lcp", .35, .30); X, Y, Z = PLUG; cx, cy = CAV
    for n, lo, hi in (("Roof", (-X / 2, -Y / 2, Z - ROOF), (X / 2, Y / 2, Z)), ("Lug", (X / 2 - .0002, -LUG[1] / 2, LUG[2]), (X / 2 + LUG[0], LUG[1] / 2, LUG[3]))):
        _hull(A, Q + "/" + n, _box(lo, hi), blk, pq, .0003)
    for s, q in ((-1, "n"), (1, "p")):                                      # the shell's walls: exact boxes (the socket has the chamfer)
        _solid(A, Q + f"/SideX{q}", (s * (X + cx) / 4, 0, (Z - ROOF) / 2), ((X - cx) / 2, Y, Z - ROOF), blk, pq, .0001, .0002)
        _solid(A, Q + f"/SideY{q}", (0, s * (Y + cy) / 4, (Z - ROOF) / 2), (cx, (Y - cy) / 2, Z - ROOF), blk, pq, .0001, .0002)
    _hull(A, Q + "/Chip", _box((-CHIP[0] / 2, -CHIP[1] / 2, Z), (CHIP[0] / 2, CHIP[1] / 2, Z + CHIP[2])), A.mat("ChipRed", (.75, .08, .05), .45), pq, .0003)
    A.box(Q + "/Flex", (-(X / 2 + 0.0032), 0, Z - 0.0006), (0.0068, 0.0070, 0.0002), amber, .00005)


def add_cover_cable(A, spec):
    c = spec["cable"]
    Q = PARTS["cable_plug"]
    _part(A, Q, (*c["xy"], CABLE_SEAT), c["yaw_deg"], PLUG_MASS, .10)
    _inertia(A.stage.GetPrimAtPath(Q), PLUG_I)
    amber = A.mat("FlexAmber", (.75, .45, .08), .5)
    _plug_shell(A, Q, amber)
    yaw = spec["phone"]["yaw_deg"]
    cover_rotation = _R([math.cos(math.radians(yaw)/2), 0, 0, math.sin(math.radians(yaw)/2)])
    pts = _ribbon_points(spec, (*spec["phone"]["center_xy"], ZS), cover_rotation, (*c["xy"], CABLE_SEAT), True)
    A.mesh(RIBBON, pts, [[0, 1, 2, 3], [3, 2, 4, 5]], amber, double=True)
    return Q


def _ribbon_points(sp, cover, rotation, plug, attached):
    end = np.asarray(cover) + rotation @ np.array([.008, .010, -.00015])
    tip = np.asarray(plug) + np.array([0, 0, .0025])
    # The fold crosses the corner of the battery until the tail is unplugged.
    fold = np.array(_w(sp, .017, .020, ZI + BATT[2] + .0004)) if attached else (tip + end) / 2
    width = np.array([*_rot(sp["phone"]["yaw_deg"], .0018, .0014), 0])
    return [tip-width, tip+width, fold+width, fold-width, end+width, end-width]


def add_strips(A, spec):
    rubber = A.pmat("release_tab", 1.4, 1.2, "max")
    film = A.mat("StretchFilm", (.15, .50, .54), .76)
    for i, key in enumerate(TABS):
        d = spec["strips"][i]
        p = PARTS[key]
        # The embedded peel front slides axially; the exposed fold can flex vertically.
        slider = M + "/Peel_" + key
        carriage = _part(A, slider, (*d["xy"], TAB_Z), spec["phone"]["yaw_deg"], .012, .10)
        _inertia(carriage, 1e-6)
        body = _part(A, p, (*d["xy"], TAB_Z), spec["phone"]["yaw_deg"], .012, .10)
        _inertia(body, 1.0e-6)
        _solid(A, p + "/FoldedEnd", (0, 0, 0), TAB_SIZE, film, rubber, .00012, .0001)
        # Only the folded end is rigid. The exposed film is redrawn as it peels.
        xyz = (*d["xy"], TAB_Z)
        verts = strip_points(spec, i, xyz)
        A.mesh(ROOT + "/Film_" + key, verts, [[0, 1, 2, 3]], film, double=True)
    return list(TABS)


def strip_points(sp, i, pos):
    yaw = sp["phone"]["yaw_deg"]
    width = np.array([*_rot(yaw, 0, TAB_SIZE[1]*.45), 0])
    start = np.array([*sp["strips"][i]["xy"], ZI+.00030])
    end = start + np.array([*_rot(yaw, .004, 0), 0])
    fold = np.asarray(pos) - [0, 0, TAB_SIZE[2]/2]
    return [end-width, end+width, fold+width, fold-width]


def add_batteries(A, spec):
    b, c, t, n = spec["battery"], spec["connector"], spec["tray"], spec["new_battery"]
    _battery(A, "old", (*b["seat_xy"], ZI), spec["phone"]["yaw_deg"], b["label_x"]["old"], (.17, .18, .20), {"oy": c["offset_y"], "up": 0.0, "mark": (.75, .08, .05)})
    r = _rot(n["yaw_deg"], -0.012, 0.0)                                     # battery and plug together about the tray's middle
    _battery(A, "new", (t["center_xy"][0] + r[0], t["center_xy"][1] + r[1], t["floor_z"]), n["yaw_deg"], b["label_x"]["new"], (.30, .33, .37), {"oy": c["offset_y"], "up": FLEX_UP, "mark": (.10, .60, .20)})
    return [PARTS[k] for k in ("old_battery", "new_battery")]


def _open_box(A, P, cxy, yaw, d, mat, pm):
    ix, iy = d["inner"]; wt, wh, ft = d["wall_t"], d["wall_h"], d["floor_t"]
    A.xform(P, (*cxy, BT), yaw)
    _solid(A, P + "/Floor", (0, 0, ft / 2), (ix + 2 * wt, iy + 2 * wt, ft), mat, pm)
    for n, c, sz in (("Xn", (-ix / 2 - wt / 2, 0), (wt, iy + 2 * wt)), ("Xp", (ix / 2 + wt / 2, 0), (wt, iy + 2 * wt)), ("Yn", (0, -iy / 2 - wt / 2), (ix, wt)), ("Yp", (0, iy / 2 + wt / 2), (ix, wt))):
        _solid(A, P + "/Wall" + n, (*c, ft + wh / 2), (*sz, wh), mat, pm)


def add_bench_items(A, spec):
    """The red bin, the new battery's tray, the taped rest area for the cover."""
    _open_box(A, ROOT + "/RedBin", spec["bin"]["center_xy"], 0.0, BIN, A.mat("BinRed", (.62, .06, .04), .55, .05), A.pmat("bin_pp", .5, .45))
    _open_box(A, ROOT + "/BatteryTray", spec["tray"]["center_xy"], spec["tray"]["yaw_deg"], TRAY, A.mat("TrayBlue", (.10, .24, .46), .6), A.pmat("tray_ps", .5, .45))
    _open_box(A, ROOT + "/FoamRest", spec["foam_xy"], spec["phone"]["yaw_deg"], FOAM,
              A.mat("RestFoam", (.35, .36, .36), .94), A.pmat("foam", .8, .7))
    tape = A.mat("RestTape", (.90, .70, .05), .6); rx, ry = spec["rest_xy"]; hx, hy = REST[0] / 2, REST[1] / 2
    for n, c, sz in (("N", (rx, ry + hy), (2 * hx, .006)), ("S", (rx, ry - hy), (2 * hx, .006)), ("E", (rx + hx, ry), (.006, 2 * hy)), ("W", (rx - hx, ry), (.006, 2 * hy))):
        A.box(ROOT + f"/RestArea/Tape{n}", (*c, BT + 0.0001), (*sz, 0.0002), tape, .00005)
    return ROOT + "/RedBin"


# ---------------------------------------------------------------------------------------- the declared joints (at the start)
def _clip(stage, path, spec, k, h=0.0, enabled=True):
    """Snap clip k: resists only pull-off of the cover at its point (h: how far above the seat it holds)."""
    c = spec["clips"][k]; x, y = c["u"], c["side"] * CLIP_Y
    j = _joint(stage, path, PARTS["cover"], _w(spec, x, y, ZS + h), spec["phone"]["yaw_deg"], (x, y, 0.0), limits={"transZ": (-0.02, 0.0)}, enabled=enabled)
    j.CreateBreakForceAttr(float(c["break_N"])); j.CreateBreakTorqueAttr(1.0e7)


def _plug_hold(stage, path, spec, key, up=0.0, enabled=True):
    c = spec["cable" if key == "cable_plug" else "connector"]
    j = _joint(stage, path, PARTS[key], (*c["xy"], c["seat_z"] + up), c.get("yaw_deg", spec["phone"]["yaw_deg"]), limits={"transZ": (-0.02, 0.0)}, enabled=enabled)
    j.CreateBreakForceAttr(float(c["pull_N"])); j.CreateBreakTorqueAttr(1.0e7)


def post_build(H, spec):
    stage = H["stage"]; yaw = spec["phone"]["yaw_deg"]; b = spec["battery"]; c = spec["connector"]
    for k, cl in enumerate(spec["clips"]):
        _clip(stage, M + f"/Clip{k}", spec, k)
        _clip(stage, M + f"/Clip{k}_1", spec, k, CLIP_CLICK, enabled=False)              # the clip once it has clicked again
        x, y = cl["u"], cl["side"] * CLIP_Y
        _spring(_joint(stage, M + f"/ClipSpring{k}", PARTS["cover"], _w(spec, x, y, ZS), yaw, (x, y, 0.0), enabled=False), "transZ", cl["press_N"] / PROUD, 20.0, PROUD)
    q = _quat_z(yaw); _fixed(stage, M + "/CoverClamp", PARTS["cover"], (*spec["phone"]["center_xy"], ZS), (q.GetReal(), *q.GetImaginary()))
    _plug_hold(stage, M + "/PlugHold", spec, "old_plug")
    _plug_hold(stage, M + "/PlugHoldNew_1", spec, "new_plug", PLUG_CLICK, enabled=False)
    for k, s in enumerate((-1, 1)):
        _spring(_joint(stage, M + f"/Glue{k}", PARTS["old_battery"], _w(spec, BX + s * GLUE_X, 0.0, ZI), yaw, (s * GLUE_X, 0.0, 0.0)), "transZ", GLUE_K, 40.0)
        _spring(_joint(stage, M + f"/StudSpring{k}", PARTS["new_plug"], _w(spec, PX, c["offset_y"] + s * STUD_Y, PLUG_Z), yaw, (0.0, s * STUD_Y, 0.0), enabled=False),
                "transZ", c["press_N"] / 2 / STUD_UP, 40.0, STUD_UP)
    for i, key in enumerate(TABS):
        d = spec["strips"][i]
        j = UsdPhysics.PrismaticJoint.Define(stage, M + "/Strip_" + key)
        carriage = M + "/Peel_" + key
        j.CreateBody1Rel().SetTargets([Sdf.Path(carriage)])
        _frames(j, (*d["xy"], TAB_Z), _quat_z(yaw))
        j.CreateAxisAttr("X")
        j.CreateLowerLimitAttr(0.)  # the connected flexes retain the tabs
        j.CreateUpperLimitAttr(0.)
        j.CreateJointEnabledAttr(True)
        PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
        drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(0.)
        drive.CreateDampingAttr(STRIP_DRAG)
        drive.CreateTargetVelocityAttr(d["resistance_N"] / STRIP_DRAG)
        drive.CreateMaxForceAttr(45.)
        lock = (1., -1.)
        bend = _joint(stage, M + "/Fold_" + key, PARTS[key], (0,0,0), body0=carriage,
                      limits={"transX": lock, "transY": lock, "transZ": (-.006, .006),
                              "rotX": lock, "rotY": lock, "rotZ": lock})
        _spring(bend, "transZ", 750., 1.5)
    cable = spec["cable"]
    plug = PARTS["cable_plug"]
    guide = _joint(stage, M + "/CableGuide", plug, (*cable["xy"], CABLE_SEAT), cable["yaw_deg"],
                   limits={"transX": (-.0003, .0003), "transY": (-.0003, .0003), "rotX": (-8, 8), "rotY": (1, -1), "rotZ": (1, -1)})
    _spring(guide, "transZ", 400, 5, FLEX_UP)
    _plug_hold(stage, M + "/CableHold", spec, "cable_plug")
    _plug_hold(stage, M + "/CableHold_1", spec, "cable_plug", PLUG_CLICK, enabled=False)
    for k, sign in enumerate((-1, 1)):
        off = _rot(cable["yaw_deg"], 0, sign * STUD_Y)
        anchor = (cable["xy"][0] + off[0], cable["xy"][1] + off[1], CABLE_SEAT)
        j = _joint(stage, M + f"/CableStud{k}", plug, anchor, cable["yaw_deg"], (0, sign * STUD_Y, 0), enabled=False)
        _spring(j, "transZ", cable["press_N"] / 2 / STUD_UP, 40, STUD_UP)
    return {"mechanisms": M}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
NAMES = (("/Mech/Screw0", "screw0"), ("/Mech/Screw1", "screw1"), ("/CableBoard/Fragile", "fragile"), ("/Phone/Fragile", "fragile"), ("/Phone/", "phone"), ("/Cradle", "cradle"),
         ("/RedBin", "red_bin"), ("/BatteryTray", "battery_tray"), ("/FoamRest/", "foam_rest"), ("/Bench/", "bench_mat"))


def name_of(p):
    return next((name for key, name in NAMES if key in p), None)


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _wrap(a, period=360.0):
    return (a + period / 2) % period - period / 2


def _R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def geom(spec, st, seat):
    """A part against its seat (phone frame): mm along and across the phone, mm up, tilt (deg), yaw off (deg, full turn)."""
    p = spec["phone"]; q = st["quat_wxyz"]; x, y = _rot(-p["yaw_deg"], st["pos"][0] - seat[0], st["pos"][1] - seat[1])
    return {"along_mm": 1000 * x, "across_mm": 1000 * y, "up_mm": 1000 * (st["pos"][2] - seat[2]),
            "tilt_deg": math.degrees(math.acos(max(-1.0, min(1.0, float(_R(q)[2, 2]))))), "yaw_off_deg": _wrap(_yaw(q) - p["yaw_deg"])}


def point_up(st, x, y, z0):
    """How far the part's local point (x, y, 0) is above z0 (m)."""
    return float((np.asarray(st["pos"]) + _R(st["quat_wxyz"]) @ np.array([x, y, 0.0]))[2]) - z0


def seats(spec):
    return {"cover": (*spec["phone"]["center_xy"], ZS), "battery": (*spec["battery"]["seat_xy"], ZI), "plug": (*spec["connector"]["xy"], PLUG_Z)}


def _st(env):
    """The mechanisms' runtime state (made at the first call)."""
    st = getattr(env, "_pb", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=M + f"/Screw{k}/Head", name=f"pb_screw{k}"); h.initialize(); heads.append(h)
        n = len(env.spec["clips"])
        st = env._pb = {"heads": heads, "prev": [_yaw(h.get_world_pose()[1]) for h in heads], "acc": [0.0, 0.0], "clamp": M + "/CoverClamp", "clamped": True, "opened": False,
                        "closed": [True] * n, "spring": [False] * n, "clip_h": [0.0] * n, "n_clip": [0] * n, "clip_home": [0] * n, "n_plug": 0, "home": 0, "count": 0, "off": False, "plug_on": True, "torn": False, "glued": True, "pull": 0.0,
                        "stud": False, "clicked": False, "click_h": 0.0, "strips": [{"out": False, "torn": False, "history": [], "last_draw": None} for _ in TABS],
                        "strip_net": {}, "tabs_open": False, "cell_bent": False, "cell_loads": [],
                        "jaws": {}, "chip": {}, "cable_on": True, "cable_off": False, "cable_torn": False,
                        "cable_n": 0, "cable_home": 0, "cable_studs": False, "old_lifted": False, "changes": []}
    return st


def _change(env, st, path, what):
    st["changes"].append({"joint": path, "change": what, "t": round(float(env.world.current_time), 4)})


def _enable(env, st, path, on, why):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on)); _change(env, st, path, f"jointEnabled -> {bool(on)} ({why})")


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise seen from above), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


SENSITIVE = {"old_plug", "new_plug", "cable_plug", "fragile", *TABS}


def on_contact_wants(n0, n1):
    return (n0 in SENSITIVE or n1 in SENSITIVE) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, pts, friction=None):
    """Resolve actual chip colliders and individual jaw links. Both jaws share a public tool name."""
    from pxr import PhysicsSchemaTools
    st = _st(env)
    tick = env.world.current_time_step_index
    if st.get("contact_tick") == tick:
        return
    st["contact_tick"] = tick
    headers, data, anchors = env.sim_if.get_full_contact_report()
    for h in headers:
        if not h.num_contact_data:
            continue
        paths = [str(PhysicsSchemaTools.intToSdfPath(v)) for v in (h.collider0, h.collider1)]
        names = [env.name_of(p) for p in paths]
        if not on_contact_wants(*names):
            continue
        i = 0 if names[0] in SENSITIVE else 1
        jaw = next((link for link in ("panda_leftfinger", "panda_rightfinger") if link in paths[1-i]), None)
        chip = names[i].endswith("_plug") and paths[i].endswith("/Chip")
        if not jaw and not chip and names[i] not in TABS:
            continue
        net = np.zeros(3)
        for j in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
            v = data[j].impulse
            net += (v[0], v[1], v[2])
        if names[i] in TABS:
            for j in range(h.friction_anchors_offset, h.friction_anchors_offset + h.num_friction_anchors_data):
                v = anchors[j].impulse
                net += (v[0], v[1], v[2])
        if i == 1:
            net = -net
        if names[i] in TABS:
            st["strip_net"][names[i]] = st["strip_net"].get(names[i], np.zeros(3)) + net
        key = ("|".join(sorted(names)), jaw or names[1-i])
        if jaw:
            st["jaws"][key] = st["jaws"].get(key, np.zeros(3)) + net
        if chip:
            st["chip"][key] = st["chip"].get(key, np.zeros(3)) + net


def _update_cover(env, st, sp):
    """The screws' angles (0 = at the seat, loosening positive, whatever the thread hand), the cover's clips and its clamp."""
    for k, h in enumerate(st["heads"]):
        y = _yaw(h.get_world_pose()[1]); st["acc"][k] += _wrap(y - st["prev"][k]); st["prev"][k] = y
    a = [hand_sign(sp, k) * v for k, v in enumerate(st["acc"])]; c = env.part_state("cover"); g = geom(sp, c, seats(sp)["cover"])
    near = math.hypot(g["along_mm"], g["across_mm"]) <= 1.2 and abs(g["yaw_off_deg"]) <= 2.0 and g["tilt_deg"] < 4.0
    if not st["off"] and (g["up_mm"] >= OFF_UP or math.hypot(g["along_mm"], g["across_mm"]) >= OFF_ASIDE):
        st["off"] = True; env.event("cover_off", label="the back cover is off the phone")
    for k, cl in enumerate(sp["clips"]):
        h = point_up(c, cl["u"], cl["side"] * CLIP_Y, ZS)
        if st["closed"][k]:
            if h > st["clip_h"][k] + 0.0005 or not near:
                st["closed"][k] = False; env.event("clip_open", clip=k, label=f"a snap clip lets go ({sum(st['closed'])} still hold)")
        elif st["off"]:
            st["clip_home"][k] = st["clip_home"][k] + 1 if near and h <= CLIP_CLICK else 0
            click = st["clip_home"][k] >= CLICK_ROWS; on = near and not click and h <= PROUD + (0.0003 if st["spring"][k] else 0.0)
            if on != st["spring"][k]:
                st["spring"][k] = on; _enable(env, st, M + f"/ClipSpring{k}", on, "the cover's edge on the open clip" if on else "clicked or off the clip")
            if click:
                st["n_clip"][k] += 1; path = M + f"/Clip{k}_{st['n_clip'][k]}"; why = "the cover pressed home here"
                if st["n_clip"][k] == 1:
                    _enable(env, st, path, True, why)
                else:                                                       # clicked again after it had been pried open again
                    _clip(env.stage, path, sp, k, CLIP_CLICK); _change(env, st, path, f"made ({why})")
                st["closed"][k], st["clip_h"][k] = True, CLIP_CLICK; env.event("clip_closed", clip=k, up_mm=round(1000 * h, 2), label=f"a snap clip clicks ({sum(st['closed'])} hold)")
    if st["clamped"] and all(v >= LOOSE_DEG for v in a):
        _enable(env, st, st["clamp"], False, "both screws backed out a full turn"); st["clamped"] = False; st["opened"] = True
        env.event("cover_unscrewed", screws_deg=[round(v, 1) for v in a], label="declared: both screws are loose (the clips still hold)")
    elif not st["clamped"] and all(v <= TIGHT_DEG for v in a) and all(st["closed"]) and near and abs(g["up_mm"]) <= 0.5 and g["tilt_deg"] < 0.5:
        st["count"] += 1; st["clamp"] = M + f"/CoverClamp_{st['count']}"; st["clamped"] = True
        _fixed(env.stage, st["clamp"], PARTS["cover"], c["pos"], c["quat_wxyz"]); _change(env, st, st["clamp"], "made (cover seated, every clip closed, both screws tight)")
        env.event("cover_screwed", label="declared: the cover is seated and both screws are tight")
    return a, g


def _update_battery(env, st, sp):
    """The old plug's snap, the glue, the new plug's press studs."""
    s = seats(sp); B = {k: env.part_state(k) for k in ("old_battery", "old_plug", "new_battery", "new_plug")}
    g = {k: geom(sp, v, s[k.split("_")[1]]) for k, v in B.items()}
    # tilted, the battery pries a weak snap open before its flex is taut: a plug that comes off while the battery is lifted counts as torn off
    lift = max(1000 * point_up(B["old_battery"], i * BATT[0] / 2, k * BATT[1] / 2, ZI) for i in (-1, 1) for k in (-1, 1)); off = g["old_plug"]["up_mm"] > 0.8
    if not st["old_lifted"] and lift > FLEX_TEAR:
        st["old_lifted"] = True
        if st["cable_on"]:
            st["torn"] = True
            env.event("flex_torn", lift_mm=round(lift, 2), label="battery lifted under the connected cover ribbon")
    if st["plug_on"] and not st["torn"] and (lift > FLEX_TEAR or off and lift > LIFTED):
        st["torn"] = True; env.event("flex_torn", lift_mm=round(lift, 2), label="the battery was pulled with its connector on: the flex is torn")
    if st["plug_on"] and off:
        st["plug_on"] = False; env.event("old_plug_off", label="the old battery's connector is off its socket")
    pull = 0.0
    if st["glued"]:
        pull = max(0.0, GLUE_K * sum(point_up(B["old_battery"], e * GLUE_X, 0.0, ZI) for e in (-1, 1))); st["pull"] = max(st["pull"], pull)
        st["cell_loads"] = (st["cell_loads"] + [pull])[-3:]
        if len(st["cell_loads"]) == 3 and sorted(st["cell_loads"])[1] > CELL_LIMIT and not st["cell_bent"]:
            st["cell_bent"] = True
            env.event("cell_bent", pull_N=round(pull, 2), label="battery bent against installed adhesive")
    n = g["new_plug"]; hs = [point_up(B["new_plug"], 0.0, e * STUD_Y, PLUG_Z) for e in (-1, 1)]
    near = math.hypot(n["along_mm"], n["across_mm"]) <= 0.9 and abs(n["yaw_off_deg"]) <= 3.0
    if st["clicked"]:
        if n["up_mm"] > st["click_h"] + 0.5:
            st["clicked"] = False; env.event("new_plug_off", label="the new connector came off again")
    else:
        home = near and max(hs) <= PLUG_CLICK; st["home"] = st["home"] + 1 if home else 0; click = st["home"] >= CLICK_ROWS; on = near and not click and min(hs) <= STUD_UP + (0.0002 if st["stud"] else 0.0)
        if on != st["stud"]:
            st["stud"] = on
            for k in range(2):
                _enable(env, st, M + f"/StudSpring{k}", on, "the new plug on the studs" if on else "clicked or off the studs")
        if click:
            st["n_plug"] += 1; path = M + f"/PlugHoldNew_{st['n_plug']}"; why = "both ends of the plug home"
            if st["n_plug"] == 1:
                _enable(env, st, path, True, why)
            else:
                _plug_hold(env.stage, path, sp, "new_plug", PLUG_CLICK); _change(env, st, path, f"made ({why})")
            st["clicked"], st["click_h"] = True, 1000.0 * PLUG_CLICK
            env.event("new_plug_clicked", up_mm=round(n["up_mm"], 2), label="the new connector clicks onto its socket")
    return pull, g


def _update_cable(env, st, sp):
    c, p = env.part_state("cover"), env.part_state("cable_plug")
    cp, R = np.asarray(c["pos"]), _R(c["quat_wxyz"])
    seat = np.array([*sp["cable"]["xy"], CABLE_SEAT])
    pp = np.asarray(p["pos"])
    g = geom(sp, p, seat)
    yaw = sp["cable"]["yaw_deg"]
    g["yaw_off_deg"] = _wrap(_yaw(p["quat_wxyz"]) - yaw)
    anchor = _w(sp, 0, HW, ZS)
    distance = float(np.linalg.norm(cp + R[:, 2] * COVER_T / 2 - anchor))
    if st["cable_on"] and distance > CABLE_REACH and not st["cable_torn"]:
        st["cable_torn"] = True
        env.event("cable_torn", distance_mm=round(distance * 1000, 2), label="cover pulled past the end of its ribbon")
    if st["cable_on"] and g["up_mm"] > .8:
        st["cable_on"], st["cable_off"] = False, True
        _enable(env, st, M + "/CableGuide", False, "plug lifted out of its socket")
        # Pin the floating tail to the cover at its current offset from the socket.
        # Preserve the mating frame at release, including any tilt of the cover.
        off = R.T @ (seat - cp)
        path = M + f"/CableFlex_{st['cable_n']}"
        j = _joint(env.stage, path, PARTS["cable_plug"], off, body0=PARTS["cover"],
                   limits={"transX": (-FLEX_SIDE, FLEX_SIDE), "transY": (-FLEX_SIDE, FLEX_SIDE),
                           "transZ": (-.0015, .006), "rotX": (-8, 8), "rotY": (1, -1), "rotZ": (1, -1)})
        qc = Gf.Quatf(*map(float, c["quat_wxyz"]))
        j.GetLocalRot0Attr().Set(qc.GetInverse() * _quat_z(yaw))
        _spring(j, "transX", 250, 4)
        _spring(j, "transY", 250, 4)
        _spring(j, "transZ", 400, 5, FLEX_UP)
        _spring(j, "rotX", .001, .00001)
        _change(env, st, path, "made (loose ribbon end carried by cover)")
        env.event("cable_unplugged", label="the cover ribbon is unplugged")
    if not st["cable_on"]:
        under = R.T @ (seat - cp)
        clear = abs(under[0]) > HL or abs(under[1]) > HW
        near = clear and np.linalg.norm(pp[:2] - seat[:2]) <= .0009 and abs(g["yaw_off_deg"]) <= 3
        hs = [point_up(p, 0, sign * STUD_Y, CABLE_SEAT) for sign in (-1, 1)]
        st["cable_home"] = st["cable_home"] + 1 if near and max(hs) <= PLUG_CLICK else 0
        click = st["cable_home"] >= CLICK_ROWS
        studs = near and not click and min(hs) <= STUD_UP + (.0002 if st["cable_studs"] else 0)
        if studs != st["cable_studs"]:
            for k in range(2):
                _enable(env, st, M + f"/CableStud{k}", studs, "plug on or off spring")
            st["cable_studs"] = studs
        if click:
            _enable(env, st, M + f"/CableFlex_{st['cable_n']}", False, "plug home")
            _enable(env, st, M + "/CableGuide", True, "socket guides the seated shell")
            st["cable_n"] += 1
            path = M + f"/CableHold_{st['cable_n']}"
            if st["cable_n"] == 1:
                _enable(env, st, path, True, "both ends home")
            else:
                _plug_hold(env.stage, path, sp, "cable_plug", PLUG_CLICK)
                _change(env, st, path, "made (both ends home)")
            st["cable_on"], st["cable_home"] = True, 0
            env.event("cable_plugged", label="the cover ribbon clicks home")
    pts = _ribbon_points(sp, cp, R, pp, st["cable_on"])
    if st["cable_torn"]:
        pts[-2:] = [pts[2], pts[3]]
    if "ribbon_pts" not in st or np.max(np.abs(st["ribbon_pts"] - pts)) > .00012:
        st["ribbon_pts"] = np.array(pts)
        # Mesh authoring duplicates vertices at the fold for the two faces.
        mesh = UsdGeom.Mesh.Get(env.stage, RIBBON)
        mesh.GetPointsAttr().Set([Gf.Vec3f(*map(float, pts[i])) for i in (0, 1, 2, 3, 3, 2, 4, 5)])
    return g, distance


def _update_strips(env, st, sp, jaw_load, dt):
    if not st["tabs_open"] and not st["plug_on"] and not st["cable_on"]:
        st["tabs_open"] = True
        for key in TABS:
            j = UsdPhysics.PrismaticJoint.Get(env.stage, M + "/Strip_" + key)
            j.GetLowerLimitAttr().Set(-.075)
            _change(env, st, M + "/Strip_" + key, "flex retainers clear, tab can slide")
    rows = []
    for i, key in enumerate(TABS):
        tab, d = st["strips"][i], sp["strips"][i]
        pos = np.asarray(env.part_state(key)["pos"])
        along = -_rot(-sp["phone"]["yaw_deg"], *(pos[:2] - d["xy"]))[0]
        force = st["strip_net"].get(key, np.zeros(3)) / dt
        pull = float(np.linalg.norm(force))
        angle = math.degrees(math.atan2(abs(force[2]), math.hypot(*force[:2])))
        grip = sum(v for pair, v in jaw_load.items() if key in pair.split("|"))
        if not tab["out"] and not tab["torn"]:
            steep = angle if pull > d["resistance_N"]/2 else 0.
            tab["history"] = (tab["history"] + [(pull, steep, grip)])[-3:]
            if len(tab["history"]) == 3:
                p, a, g = (sorted(v)[1] for v in zip(*tab["history"]))
                if p > STRIP_LIMIT or a > ANGLE_LIMIT or g > GRIP_LIMIT:
                    tab["torn"] = True
                    _enable(env, st, M + "/Fold_" + key, False, "torn end separates, adhesive remains")
                    env.event("strip_torn", tab=key, pull_N=round(p,2), angle_deg=round(a,2),
                              grip_N=round(g,2), label="the adhesive tore under load")
            if not tab["torn"] and st["tabs_open"] and along >= d["travel_m"]:
                tab["out"] = True
                _enable(env, st, M + "/Fold_" + key, False, "adhesive fully withdrawn")
                env.event("strip_out", tab=key, travel_mm=round(along*1000,1), label="adhesive released")
            mesh = UsdGeom.Mesh.Get(env.stage, ROOT + "/Film_" + key)
            if tab["out"] or tab["torn"]:
                mesh.MakeInvisible()
            elif tab["last_draw"] is None or abs(tab["last_draw"]-along) > .00025:
                mesh.GetPointsAttr().Set([Gf.Vec3f(*map(float, v)) for v in strip_points(sp, i, pos)])
                tab["last_draw"] = along
        rows.append({"out": tab["out"], "torn": tab["torn"], "travel_mm": round(along*1000,2),
                     "pull_N": round(pull,2), "angle_deg": round(angle,2), "vertical_N": round(float(force[2]),2), "grip_N": round(grip,2)})
    st["strip_net"].clear()
    if st["glued"] and all(t["out"] for t in st["strips"]):
        st["glued"] = False
        for i in range(2):
            _enable(env, st, M + f"/Glue{i}", False, "both adhesive strips out")
    return rows


def extra_state(env):
    """30 Hz: the mechanisms' switches (above) and what verify.py reads. screw_deg, clamp, cover_unscrewed, cover_was_off,
    clips_closed, cover / old_battery / old_plug / new_battery / new_plug (each against its seat: [mm along, mm across, mm up, tilt, yaw off]),
    old_plug_on, new_plug_clicked, flex_torn, glue_pull_N, chip_N."""
    st = _st(env); sp = env.spec
    from robodiy_sim.env import DT, LOG_EVERY
    a, c = _update_cover(env, st, sp); pull, g = _update_battery(env, st, sp); g["cover"] = c
    g["cable_plug"], reach = _update_cable(env, st, sp)
    chip = sum(float(np.linalg.norm(v)) for v in st["chip"].values()) / (LOG_EVERY * DT)
    jaw_load = {}
    for (pair, jaw), impulse in st["jaws"].items():
        jaw_load[pair] = jaw_load.get(pair, 0.0) + float(np.linalg.norm(impulse)) / (LOG_EVERY * DT)
    strips = _update_strips(env, st, sp, jaw_load, LOG_EVERY*DT)
    st["jaws"].clear()
    st["chip"].clear()
    return {"screw_deg": [round(v, 2) for v in a], "clamp": bool(st["clamped"]), "cover_unscrewed": bool(st["opened"]), "cover_was_off": bool(st["off"]),
            "clips_closed": [bool(v) for v in st["closed"]], "seat": {k: [round(v, 3) for v in d.values()] for k, d in g.items()},
            "old_plug_on": bool(st["plug_on"]), "new_plug_clicked": bool(st["clicked"]), "flex_torn": bool(st["torn"]), "glued": bool(st["glued"]),
            "cable_on": st["cable_on"], "cable_was_off": st["cable_off"], "cable_torn": st["cable_torn"], "cable_reach_mm": round(reach * 1000, 2),
            "strips": strips, "cell_bent": st["cell_bent"], "glue_pull_N": round(pull, 2), "chip_N": round(chip, 2), "jaw_N": jaw_load}


def audit_extra(env):
    st = getattr(env, "_pb", None) or {}
    return {"declared_joint_changes": st.get("changes", []), "note": "the mechanisms under /World/Cell/Mech (see card.md) are switched by the runtime hook from measured states only. No pose writes."}


def hud(env):
    st = getattr(env, "_pb", None)
    if st is None:
        return ""
    a = [hand_sign(env.spec, k) * v for k, v in enumerate(st["acc"])]
    return (f"Measured: screws {a[0]:+.0f}° / {a[1]:+.0f}° · {sum(st['closed'])} of {len(st['closed'])} clips closed · old connector {'on' if st['plug_on'] else 'off'} · "
            f"new connector {'clicked' if st['clicked'] else 'open'}")


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


# ------------------------------------------------------------------------------------------------ observing
def privileged_observation(env):
    sp = env.spec; st = _st(env); p, c, b = sp["phone"], sp["connector"], sp["battery"]; r = lambda v, n=5: np.round(np.asarray(v, float), n).tolist()   # noqa: E731
    o = {k: {"pos": r(s["pos"]), "quat_wxyz": r(s["quat_wxyz"])} for k, s in ((k, env.part_state(k)) for k in PARTS)}
    o["cover"].update(size_m=[2 * HL, 2 * HW, COVER_T], mass_kg=COVER_MASS, note="pos = the middle of the plate's underside, local x along the phone; a square cut-out (15 mm) at its corners +x+y and -x-y "
                      "leaves the screws free; smooth between local x -0.032 and 0.032, a ribbed rubber pad (0.3 mm thick, no cup seals on it) beyond")
    for k in ("old", "new"):
        o[k + "_battery"].update(size_m=list(BATT), mass_kg=BATT_MASS, note="pos = the middle of the underside; its plug lies past its local +x end, on a short flex; a paper label (26 mm along x, the full width; "
                                 "not sealable) lies off its middle, toward one end (which one is not reported)")
        o[k + "_plug"].update(size_m=list(PLUG), note="pos = the middle of the shell's underside; long side along local y; on its +x side a lug (2.5 mm out, 8 mm wide), its underside 2.1 mm above the shell's and its top 0.2 mm below the plug's; "
                              "on the middle of its top a fuse chip (4.4 x 6 mm, 0.8 mm tall)")
    o["old_plug"]["on_its_socket"] = bool(st["plug_on"]); o["new_plug"]["on_its_socket"] = bool(st["clicked"])
    o["cable_plug"].update(size_m=list(PLUG), on_its_socket=st["cable_on"], note=o["old_plug"]["note"])
    for i, key in enumerate(TABS):
        o[key].update(size_m=list(TAB_SIZE), released=st["strips"][i]["out"],
                      note="centre of the standing tab, withdrawal towards local -x")
    heads = []
    for k, h in enumerate(st["heads"]):
        q, qq = h.get_world_pose()
        heads.append({"head_top_center_xyz": r(q), "slot_yaw_deg": round(_yaw(qq), 2), "head_diameter_m": 2 * HEAD_R, "slot_width_m": SLOT_W, "slot_depth_m": SLOT_D, "turned_deg": round(st["acc"][k], 1)})
    row = FRAGILE["Row"]
    fx = {"phone": {"center_xy": p["center_xy"], "yaw_deg": p["yaw_deg"], "outline_m": [2 * (HL + SEAM + WALL_W), 2 * (HW + SEAM + WALL_W)], "top_z": p["top_z"], "wall_m": WALL_W, "seam_m": SEAM,
                    "cover_seat_xyz": r(seats(sp)["cover"]), "slot_under_cover_edge": {"floor_z": p["slot_floor_z"], "height_m": round(ZS - ZSLOT, 5), "overhang_m": RIM_IN},
                    "pry_windows": {"u_m": list(WIN_U), "width_m": WIN_W, "sill_z": round(ZSLOT + WIN_SILL, 5), "top_z": round(ZS + WIN_TOP, 5), "note": "openings in the side wall on both long sides, centred at these local x"},
                    "note": "fixed in the cradle, local x along its length; snap clips along both long sides hold the cover: how many, where and how strong is not reported"},
          "screws": heads, "screws_note": "the slot runs along slot_yaw_deg + 90 deg; turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hands are not reported",
          "cover_screws_hold": bool(st["clamped"]), "cover_rest_area_xy": sp["foam_xy"], "foam_top_z": BT + FOAM["floor_t"], "tape_xy": sp["rest_xy"],
          "cable_connector": {"plug_seat_xyz": [*sp["cable"]["xy"], CABLE_SEAT], "yaw_deg": sp["cable"]["yaw_deg"], "board_top_z": CABLE_BOARD},
          "battery_seat": {"xyz": r(seats(sp)["battery"]), "yaw_deg": p["yaw_deg"], "play_m": PLAY},
          "connector": {"plug_seat_xyz": r(seats(sp)["plug"]), "yaw_deg": p["yaw_deg"], "board_top_z": p["board_top_z"], "free_width_between_fragile_parts_m": round(2 * FRAGILE["CoilA"][2], 5),
                        "fragile_row_from_plug_centre_m": row[0], "fragile_top_z": round(ZP + row[4], 5), "note": "fragile parts at both ends of the plug (local +-y) and past its lug (local +x)"},
          "red_bin": {"center_xy": sp["bin"]["center_xy"], "inner_m": sp["bin"]["inner"], "floor_z": sp["bin"]["floor_z"], "rim_z": sp["bin"]["rim_z"]},
          "battery_tray": {k: sp["tray"][k] for k in ("center_xy", "yaw_deg", "inner", "floor_z")},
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
                                  "(once per design, 60 s charged to the episode clock, at most 6 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a repair bench would have them; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "phone": ((0.50, -0.02, ZT + 0.32), (0.47, 0.00, ZT), 32.0),            # from above, onto the phone
        "phone_side": ((0.52, -0.21, ZT + 0.07), (0.47, 0.00, ZT), 32.0),       # low along the side wall: seam and pry windows
        "connector": ((0.56, -0.05, ZT + 0.16), (0.505, 0.0, ZT), 45.0),        # onto the connector's end of the phone
        "bench_right": ((0.66, -0.50, 1.15), (0.44, -0.24, 0.79), 26.0),        # the red bin
        "bench_left": ((0.72, 0.02, 1.25), (0.43, 0.26, 0.78), 26.0),           # the new battery's tray, the cover's rest area
    }
