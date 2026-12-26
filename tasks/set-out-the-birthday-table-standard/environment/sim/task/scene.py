"""Scene module of the RoboDIY Exam task set-out-the-birthday-table.

Finish the birthday table: five small jobs at one kitchen counter. Every station is the mechanism of an earlier kitchen
task, on one counter (top z = 0.80, robot base on a riser plate at z = 0.812; metres, Z up):
  * a mousse cake (static) on a gold board, still in its steel baking ring (stuck to the cream: hidden), under a clear
    cover 200 mm across with a flat top, no knob, and a paper sticker on it that a cup does not seal on; on the cake a small
    candle holder with a snug hole; beside it a mat for the cover and a sink tray for the ring;
  * a full box of 20 candles, 7 mm apart; one of them has the birthday colour, which the greeting card shows;
  * a full wine bottle (free, 2.8 kg) whose cork is flush with its lip (its grip on the glass hidden), and a saucer;
  * a toaster oven (static), its door open, with a hot muffin tray on its rack, stuck by grease (hidden).
Everything a part or a tool can touch is a real PhysX collider; the kitchen around, the berries, the candles' wicks and the
plates and glasses at the counter's back are visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  RingStick   D6 joint world -> ring: height and level locked, the rest free; breaks at the hidden break-away force;
  CorkGrip    fixed joint bottle -> cork; breaks at the hidden grip;
  Grease      D6 joint world -> tray: square on the rack, height free, a capped drive (velocity target 0, damping 1e4, force
              cap = the hidden hold) along the way out; once the tray is entirely out of the oven the runtime hook lowers its
              break force and torque: it lets go.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "set-out-the-birthday-table"
TITLE = "Birthday table: cake, candle, wine and muffins"
GOAL = ("Finish the birthday table: take the cover and the baking ring off the cake, stand the candle in the birthday colour in the "
        "holder on the cake, pull the cork out of the wine bottle onto the saucer and the hot muffin tray out of the oven onto its door.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 260000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · ring's stick, cork's grip, grease = declared joints (hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: how hard the ring, the cork and the muffin tray hold."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.12, -0.86, 1.56), (0.36, 0.07, 0.87), 28.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 40.0
PP = ROOT + "/Parts/"
PARTS = {k: PP + n for k, n in (("cover", "Cover"), ("ring", "Ring"), ("candle", "Candle"), ("cork", "Cork"), ("bottle", "Bottle"),
                                ("tray", "MuffinTray"))}
SEALABLE = {k: k == "cover" for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J, GRIP_J, GREASE_J = (ROOT + "/Mech/" + n for n in ("RingStick", "CorkGrip", "Grease"))
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.80
# ---- the cake: its board, the cake, the ring, the candle holder, the cover; the mat and the sink tray
BOARD_R, BOARD_T = 0.118, 0.004
CAKE_R, CAKE_H = 0.075, 0.0645                # the cake's top is 4 mm above the ring's rim
RING_RIN, RING_ROUT, RING_H, RING_MASS = 0.078, 0.0795, 0.060, 0.25
HANG = 0.0005                                 # the ring hangs this far above the board while it sticks
STICK = (6.0, 14.0)                           # the ring's break-away force (N; hidden)
HOLD_R, HOLD_H, HOLE_R, HOLE_Z = 0.014, 0.016, 0.0047, 0.002   # the candle holder: radius, height; its hole: radius, floor
COVER_R, COVER_T, COVER_H = 0.100, 0.003, 0.115   # the cover: outer radius, wall, height
COVER_MASS, COVER_COM = 0.32, 0.074
STICKER_R, STICKER_T = 0.026, 0.0008          # the paper sticker on its top
MAT_R, MAT_T = 0.115, 0.004
SINK = (0.210, 0.003, 0.006, 0.012)           # the sink tray: outside, floor, its rim's width and height above the floor
CAKE_LIMIT_N = 10.0                           # the cake (and the holder on it) must not be pressed harder
# ---- the candles
COLOURS = {"red": (.82, .07, .07), "orange": (.95, .42, .04), "yellow": (.95, .82, .10), "green": (.08, .55, .18), "blue": (.07, .22, .80),
           "pink": (.95, .38, .68)}
CROWS, CCOLS, CPITCH = 4, 5, 0.015            # rows along y, columns along x
CANDLE_A, CANDLE_L = 0.004, 0.075             # a candle: half its width across flats, its length
CANDLE_MASS, CANDLE_MU = 0.008, 0.45
CBOX = (5 * 0.015 + 0.015, 4 * 0.015 + 0.015, 0.045, 0.003)   # the candle box: x, y, its plate's top, its floor's top
WELL = 0.0047                                 # half the opening in its plate round a candle
# ---- the bottle, its cork, the saucer
BODY_R, BODY_H, SHOULDER_H, BOT_H = 0.0525, 0.150, 0.060, 0.280
NECK_R, LIP_R, LIP_H = 0.016, 0.0175, 0.012
BORE_R, BORE_D = 0.0120, 0.046                # the neck's bore: radius, depth from the lip
BOTTLE_MASS, BOTTLE_MU = 2.8, 0.6
CORK_R, CORK_L, CORK_MASS, CORK_MU = 0.009, 0.044, 0.008, 0.7
PULL = (8.0, 14.0)                            # the cork's grip on the glass (N; hidden)
SAUCER_R, SAUCER_H, SAUCER_RIM = 0.060, 0.004, 0.010
# ---- the oven and the muffin tray, in the oven's own frame: x into the oven, its front at x = 0 (x is world +y)
OVEN = (0.260, 0.300, 0.250)                  # deep, wide, tall (above its feet)
FEET, WALL = 0.015, 0.010
CAV_Y, CAV_Z0, CAV_Z1 = 0.130, 0.035, 0.215   # the cavity: half width; floor and ceiling above the counter
RACK_Z, DOOR_DROP, DOOR_L, DOOR_W = 0.085, 0.002, 0.190, 0.280   # the open door lies 2 mm below the rack (no seam to snag on)
TRAY = (0.150, 0.210, 0.032)                  # the tray: deep, wide, its sheet's top
SHEET_T, SKIRT = 0.002, 0.025
CUP_R, CUP_RB, CUPS_X, CUPS_Y = 0.024, 0.018, (-0.011, 0.047), (-0.066, 0.0, 0.066)
SLOT = (-0.055, 0.018, 0.030)                 # the handle slot: its middle's x in the tray, its size along x, along y
TRAY_MASS, TRAY_MU = 0.9, 0.30
GREASE = (3.0, 7.0)                           # the grease's hold on top of the friction (N; hidden)
BEND_N = 30.0                                 # pulled harder than this, the tray's rim bends


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    at = lambda x, y, s: (x + j(s), y + j(s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    cx, cy = at(0.49, 0.03, 0.010)                              # the cake
    hx, hy = cx + j(0.012), cy + j(0.012)                       # the holder on it
    vx, vy = at(cx, cy, 0.004)                                  # the cover over it
    rho, phi = float(rng.uniform(0.008, 0.022)), float(rng.uniform(0.0, 2 * math.pi))   # the sticker, from the cover's middle
    mx, my = at(0.36, -0.25, 0.008)                             # the mat
    kx, ky = at(0.02, 0.42, 0.010)                              # the sink tray
    bx, by = at(0.34, 0.185, 0.008)                             # the candle box
    ox, oy = at(0.61, -0.24, 0.010)                             # the bottle
    sx, sy = at(0.66, -0.07, 0.008)                             # the saucer
    ex, ey = 0.42 + j(0.010), 0.48 + j(0.008)                   # the oven: its middle's x, its front's y
    depth = float(rng.uniform(0.030, 0.060))                    # the tray's front edge inside the opening
    gx, gy, gyaw = 0.715 + j(0.008), 0.165 + j(0.008), 16.0 + j(6.0)   # the card
    names = list(COLOURS); birthday = names[int(rng.integers(0, len(names)))]; others = [n for n in names if n != birthday]
    k = int(rng.integers(0, CROWS * CCOLS))                     # which candle has the birthday colour
    colours = [birthday if i == k else others[int(rng.integers(0, len(others)))] for i in range(CROWS * CCOLS)]
    stick, pull, grease = (float(rng.uniform(*v)) for v in (STICK, PULL, GREASE))        # hidden
    ctop = BT + BOARD_T + CAKE_H; lip = BT + BOT_H; ty = ey + depth + TRAY[0] / 2
    wells = [[bx + (c - (CCOLS - 1) / 2) * CPITCH, by + (r - (CROWS - 1) / 2) * CPITCH] for r in range(CROWS) for c in range(CCOLS)]
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012], "clear_top_z": round(lip + 0.04, 5),
        "cake": {"center_xy": r5([cx, cy]), "r": CAKE_R, "top_z": round(ctop, 5), "board_r": BOARD_R, "board_top_z": round(BT + BOARD_T, 5), "limit_N": CAKE_LIMIT_N},
        "ring": {"bottom_z": round(BT + BOARD_T + HANG, 5), "stick_N": round(stick, 3)},
        "holder": {"center_xy": r5([hx, hy]), "top_z": round(ctop + HOLD_H, 5), "hole_floor_z": round(ctop + HOLE_Z, 5), "hole_r": HOLE_R},
        "cover": {"pos": r5([vx, vy, BT + BOARD_T]), "sticker_xy": r5([rho * math.cos(phi), rho * math.sin(phi)])},
        "mat": {"center_xy": r5([mx, my]), "r": MAT_R, "top_z": round(BT + MAT_T, 5)},
        "sink": {"center_xy": r5([kx, ky]), "size": SINK[0], "floor_z": round(BT + SINK[1], 5)},
        "box": {"center_xy": r5([bx, by]), "plate_top_z": round(BT + CBOX[2], 5), "floor_z": round(BT + CBOX[3], 5), "wells_xy": [r5(w) for w in wells], "colours": colours},
        "candle": {"index": k, "colour": birthday, "pos": r5([*wells[k], BT + CBOX[3] + 0.0002])},
        "card": {"center_xy": r5([gx, gy]), "yaw_deg": round(gyaw, 3)},
        "bottle": {"center_xy": r5([ox, oy]), "top_z": round(lip, 5)},
        "cork": {"pull_N": round(pull, 3)},
        "saucer": {"center_xy": r5([sx, sy]), "r": SAUCER_R, "floor_z": round(BT + SAUCER_H, 5)},
        "oven": {"center_x": round(ex, 5), "front_y": round(ey, 5), "size": list(OVEN), "top_z": round(BT + FEET + OVEN[2], 5), "rack_top_z": round(BT + RACK_Z, 5),
                 "cavity": {"x": r5([ex - CAV_Y, ex + CAV_Y]), "y": r5([ey, ey + OVEN[0] - WALL]), "z": r5([BT + CAV_Z0, BT + CAV_Z1])},
                 "door": {"x": r5([ex - DOOR_W / 2, ex + DOOR_W / 2]), "y": r5([ey - DOOR_L, ey]), "top_z": round(BT + RACK_Z - DOOR_DROP, 5)}},
        "tray": {"start_xyz": r5([ex, ty, BT + RACK_Z]), "grease_N": round(grease, 3), "bend_N": BEND_N},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["ring.stick_N (how hard the baking ring sticks to the cake)", "cork.pull_N (how hard the cork grips the glass)",
                   "tray.grease_N (how hard the baked-on grease holds the muffin tray on the rack)"],
    }


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.85], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen round the counter, out of the arm's reach: floor, walls, wall cabinets, a window, a fridge; for
    the party a garland of pennants, balloons, a stack of plates and glasses at the counter's back."""
    P = "/World/Room"
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.15, BT + 0.30), (0.01, 1.4, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.30, 0.25, 0.80)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.80, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    party = [A.mat("Party" + n, c, .5) for n, c in COLOURS.items()]
    for i in range(15):                                                # the garland along the side wall, above the oven
        x = -0.62 + 0.13 * i; z = 1.30 - 0.10 * math.sin(math.pi * i / 14)
        A.hull(P + f"/Pennant{i}", [[x + u, 1.560 + v, z + w] for u, w in ((-0.05, 0.0), (0.05, 0.0), (0.0, -0.11)) for v in (0.0, 0.003)], party[i % 6])
    ball = [[math.cos(a) * math.cos(b), math.sin(a) * math.cos(b), 1.15 * math.sin(b)] for a in np.arange(20) * math.pi / 10 for b in np.linspace(-1.5, 1.5, 9)]
    for i, (x, y, z) in enumerate(((0.66, 1.20, 1.34), (0.80, 1.30, 1.46), (0.94, 1.22, 1.30), (-0.30, 1.30, 1.42), (-0.16, 1.22, 1.28))):
        A.hull(P + f"/Balloon{i}", [[x + 0.085 * u, y + 0.085 * v, z + 0.085 * w] for u, v, w in ball], party[(2 * i + 4) % 6])
        A.box(P + f"/String{i}", (x, y, z / 2 - 0.05), (0.002, 0.002, z - 0.1), handle, .0005)
    china = A.mat("PartyChina", (.94, .94, .92), .25); glass = A.mat("PartyGlass", (.85, .88, .90), .05, opacity=0.35)
    for i in range(6):
        A.prism(P + f"/Plate{i}", (0.95, 0.34, BT + 0.004 + 0.007 * i), 0.070, 0.005, china, 48, r_top=0.095)
    for i, (x, y) in enumerate(((0.90, 0.08), (0.98, 0.04), (0.92, -0.04), (1.00, -0.08))):
        A.prism(P + f"/GlassFoot{i}", (x, y, BT + 0.002), 0.032, 0.004, glass, 32); A.prism(P + f"/GlassStem{i}", (x, y, BT + 0.045), 0.004, 0.082, glass, 12)
        A.prism(P + f"/GlassBowl{i}", (x, y, BT + 0.130), 0.026, 0.090, glass, 32, r_top=0.036)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for n, x in (("A", -0.2), ("B", 1.0)):
        A.box(P + "/Lamp" + n, (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return {"props": []}


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the robot's riser plate."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _solid(A, path, pts, look, pm, offset=0.0003):
    """A convex piece seen as it collides."""
    _hull(A, path + "Col", pts, pm=pm, offset=offset); return _hull(A, path, pts, look)


def _part(A, name, pos, yaw, mass, com=None, inertia=None):
    """A workpiece: a rigid body with its mass properties."""
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in pos), yaw, mass); m = UsdPhysics.MassAPI(prim)
    if com is not None:
        m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    if inertia is not None:
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    return prim, PARTS[name]


def _damp(prim, ang, lin=None):
    px = PhysxSchema.PhysxRigidBodyAPI(prim); px.CreateAngularDampingAttr(ang)
    if lin is not None:
        px.CreateLinearDampingAttr(lin)


def _ring(r0, r1, z0, z1):
    return [(r0, r1, z0), (r0, r1, z1)]


def _sector(r0, r1, k, n, z0, z1):
    return [[r * math.cos(a), r * math.sin(a), z] for a in (2 * math.pi * k / n, 2 * math.pi * (k + 1) / n) for r in (r0, r1) for z in (z0, z1)]


def _slab(A, path, c, sz, look, pm, bevel=.001):
    """A static or rigid box seen as it collides."""
    A.box(path, c, sz, look, bevel); A.collider_box(path + "Col", c, sz, pm, .0004)


# --------------------------------------------------------------------------------------------------- the task parts
def add_cake(A, spec):
    """The cake on its board and the candle holder (static), the ring and the cover (rigid bodies, their frames at the middle
    of their lower edges), the mat and the sink tray (static)."""
    c = spec["cake"]; cx, cy = c["center_xy"]; z0 = c["board_top_z"]; zt = c["top_z"]
    _solid(A, ROOT + "/Board/Disc", _prism(_poly(BOARD_R, 48), BT, z0, cx, cy), A.mat("CakeBoardGold", (.85, .70, .30), .3, .8), A.pmat("board", .5, .45))
    Q = ROOT + "/Cake"
    _hull(A, Q + "/Col", _prism(_poly(CAKE_R, 48), z0, zt, cx, cy), pm=A.pmat("mousse", .6, .5))
    for k, (a0, a1, col) in enumerate([(0.000, 0.012, (.38, .22, .14)), (0.012, 0.030, (.88, .80, .70)), (0.030, 0.034, (.45, .28, .18)),
                                       (0.034, 0.060, (.93, .72, .74)), (0.060, CAKE_H, (.93, .88, .80))]):   # sponge, cream, sponge, mousse, icing
        A.prism(Q + f"/Layer{k}", (cx, cy, z0 + (a0 + a1) / 2), CAKE_R, a1 - a0, A.mat(f"CakeLayer{k}", col, .55), 64)
    fruit = [A.mat("Raspberry", (.70, .08, .15), .5), A.mat("Blueberry", (.12, .14, .38), .5), A.mat("Strawberry", (.85, .12, .10), .4)]
    for k in range(18):                                                # berries on top (visual, 8 mm high)
        a = 2 * math.pi * k / 18; r = 0.060 + 0.004 * (k % 2)
        A.prism(Q + f"/Berry{k}", (cx + r * math.cos(a), cy + r * math.sin(a), zt + 0.004), 0.0062, 0.008, fruit[k % 3], 14, r_top=0.0035)
    mint = A.mat("Mint", (.20, .55, .25), .6)
    for k in range(6):
        a = 2 * math.pi * (k + 0.25) / 6; A.prism(Q + f"/Mint{k}", (cx + 0.050 * math.cos(a), cy + 0.050 * math.sin(a), zt + 0.001), 0.005, 0.002, mint, 6)
    # the candle holder: a white flower with a snug hole
    hx, hy = spec["holder"]["center_xy"]; Q = ROOT + "/Flower"; white = A.mat("FlowerWhite", (.96, .96, .97), .4); pf = A.pmat("flower", .4, .35)
    _solid(A, Q + "/Base", _prism(_poly(HOLD_R, 24), zt, zt + HOLE_Z, hx, hy), white, pf)
    prof = _ring(HOLE_R, HOLD_R, zt + HOLE_Z, zt + HOLD_H)
    _shell(A, Q + "/RimCol", prof, 16, pm=pf, cx=hx, cy=hy); _shell(A, Q + "/Rim", prof, 24, look=white, cx=hx, cy=hy)
    for k in range(8):
        a = 2 * math.pi * k / 8; A.prism(Q + f"/Petal{k}", (hx + 0.013 * math.cos(a), hy + 0.013 * math.sin(a), zt + 0.0015), 0.006, 0.003, A.mat("PetalPink", (.96, .70, .80), .5), 16)
    # the ring
    prim, G = _part(A, "ring", (cx, cy, spec["ring"]["bottom_z"]), 0.0, RING_MASS, (0, 0, RING_H / 2), (9e-4, 9e-4, 1.6e-3))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateEnableSpeculativeCCDAttr(True)
    _shell(A, G + "/Col", _ring(RING_RIN, RING_ROUT, 0.0, RING_H), 40, pm=A.pmat("ring_steel", .4, .35))
    _shell(A, G + "/Wall", _ring(RING_RIN, RING_ROUT, 0.0, RING_H), 64, look=A.mat("RingSteel", (.82, .83, .85), .18, 1.0))
    # the cover: a clear cylinder with a flat top; on it the paper sticker ("Label": the platform's word for porous paper)
    prim, V = _part(A, "cover", spec["cover"]["pos"], 0.0, COVER_MASS, (0, 0, COVER_COM), (1.9e-3, 1.9e-3, 2.4e-3))
    clear = A.mat("CoverAcrylic", (.86, .92, .95), .04, opacity=0.16); edge = A.mat("CoverEdge", (.75, .86, .92), .1, opacity=0.45); pc = A.pmat("cover_acrylic", .35, .3)
    ztop = COVER_H - COVER_T
    _hull(A, V + "/TopCol", _prism(_poly(COVER_R, 60), ztop, COVER_H), pm=pc); _shell(A, V + "/WallCol", _ring(COVER_R - COVER_T, COVER_R, 0.0, ztop), 32, pm=pc)
    pts = [[x, y, z] for z in (0.003, ztop) for x, y in _poly(COVER_R, 72)]   # its looks: one open skin (few layers to see through), two edges
    u, v = spec["cover"]["sticker_xy"]; quads = [[k, (k + 1) % 72, 72 + (k + 1) % 72, 72 + k] for k in range(72)]
    top = [[x, y, ztop] for x, y in _poly(COVER_R, 72)] + [[u + x, v + y, ztop] for x, y in _poly(STICKER_R - 0.0005, 72)]   # open under the sticker, which the renderer would else dim
    skin = [A.mesh(V + "/Skin", pts, quads, clear, double=True), A.mesh(V + "/Top", top, quads, clear, double=True)]
    skin += [_hull(A, V + f"/Edge{n}{k:02d}", _sector(COVER_R - COVER_T, COVER_R + 0.0003, k, 48, z, z + 0.003), edge) for n, z in (("Lo", 0.0), ("Hi", ztop)) for k in range(48)]
    for p in skin:                                                     # clear acrylic lets the light through
        UsdGeom.PrimvarsAPI(p).CreatePrimvar("doNotCastShadows", Sdf.ValueTypeNames.Bool).Set(True)
    _solid(A, V + "/LabelSticker", _prism(_poly(STICKER_R, 32), COVER_H, COVER_H + STICKER_T, u, v), A.mat("StickerPaper", (.96, .80, .25), .8), pc, offset=0.0002)
    A.prism(V + "/StickerHeart", (u, v, COVER_H + STICKER_T + 0.00005), STICKER_R * 0.7, 0.0001, A.mat("StickerRed", (.80, .12, .20), .7), 5)
    _damp(prim, 0.5)
    # the mat and the sink tray
    x, y = spec["mat"]["center_xy"]
    _solid(A, ROOT + "/Mat/Disc", _prism(_poly(MAT_R, 48), BT, BT + MAT_T, x, y), A.mat("MatFelt", (.35, .52, .60), .9), A.pmat("mat", .6, .55))
    x, y = spec["sink"]["center_xy"]; W, T, B, H = SINK; steel = A.mat("SinkSteel", (.70, .73, .76), .3, .8); ps = A.pmat("sink_steel", .4, .35); Q = ROOT + "/Sink"
    _slab(A, Q + "/Floor", (x, y, BT + T / 2), (W, W, T), steel, ps)
    for n, dx, dy, sx, sy in (("N", 0, -1, W, B), ("S", 0, 1, W, B), ("W", -1, 0, B, W - 2 * B), ("E", 1, 0, B, W - 2 * B)):
        _slab(A, Q + "/Rim" + n, (x + dx * (W - B) / 2, y + dy * (W - B) / 2, BT + (T + H) / 2), (sx, sy, T + H), steel, ps)


def candle_points():
    """A candle's hull points: a dodecagon with flats facing +-x and +-y, 8 mm across flats, its bottom at z = 0."""
    return _prism(_poly(CANDLE_A / math.cos(math.pi / 12), 12, math.pi / 12), 0.0, CANDLE_L)


def _candle(A, P, colour, x=0.0, y=0.0, z=0.0):
    """A candle's looks: the wax in its colour, two white bands near its top, the wick."""
    A.hull(P + "/Wax", [[x + p[0], y + p[1], z + p[2]] for p in candle_points()], A.mat("Wax_" + colour, COLOURS[colour], .45))
    for k, h in enumerate((0.052, 0.062)):
        A.prism(P + f"/Band{k}", (x, y, z + h), CANDLE_A * 1.045, 0.003, A.mat("WaxWhite", (.97, .96, .93), .5), 24)
    A.prism(P + "/Wick", (x, y, z + CANDLE_L + 0.003), 0.0007, 0.006, A.mat("Wick", (.85, .82, .75), .9), 6)


def add_candles(A, spec):
    """The candle box (static: its floor, sides, and the plate round the one well that matters) with 19 static candles, the
    candle in the birthday colour (a rigid body, its frame at its bottom's middle), the greeting card (static)."""
    b = spec["box"]; bx, by = b["center_xy"]; X, Y, H, F = CBOX; P = ROOT + "/CandleBox"; k0 = spec["candle"]["index"]; wx, wy = b["wells_xy"][k0]
    kraft = A.mat("BoxKraft", (.55, .42, .72), .7); dark = A.mat("WellDark", (.20, .14, .28), .8); pm = A.pmat("candle_box", .4, .35); pw = A.pmat("wax", CANDLE_MU, CANDLE_MU - .05)
    _slab(A, P + "/Floor", (bx, by, BT + F / 2), (X, Y, F), kraft, pm)
    for n, cx, cy, sx, sy in (("N", bx, by - Y / 2 + 0.001, X, 0.002), ("S", bx, by + Y / 2 - 0.001, X, 0.002), ("W", bx - X / 2 + 0.001, by, 0.002, Y), ("E", bx + X / 2 - 0.001, by, 0.002, Y)):
        _slab(A, P + "/Side" + n, (cx, cy, BT + H / 2), (sx, sy, H), kraft, pm, .0003)
    x0, x1, y0, y1 = bx - X / 2, bx + X / 2, by - Y / 2, by + Y / 2; zp0, zp1 = BT + H - 0.004, BT + H
    for n, lo, hi in (("L", (x0, y0), (wx - WELL, y1)), ("R", (wx + WELL, y0), (x1, y1)), ("F", (wx - WELL, y0), (wx + WELL, wy - WELL)), ("B", (wx - WELL, wy + WELL), (wx + WELL, y1))):
        _solid(A, P + "/Plate" + n, _box((*lo, zp0), (*hi, zp1)), kraft, pm)
    for i, (x, y) in enumerate(b["wells_xy"]):
        if i != k0:
            A.box(P + f"/Well{i}", (x, y, zp1 + 0.0001), (2 * WELL, 2 * WELL, 0.0002), dark, .00005)
            _candle(A, ROOT + f"/Neighbours/C{i}", b["colours"][i], x, y, b["floor_z"])
            _hull(A, ROOT + f"/Neighbours/C{i}/Col", [[x + p[0], y + p[1], b["floor_z"] + p[2]] for p in candle_points()], pm=pw)
    prim, C = _part(A, "candle", spec["candle"]["pos"], 0.0, CANDLE_MASS, (0, 0, CANDLE_L / 2), (6e-6, 6e-6, 1.5e-6))   # inertia x1.5: solver stability
    _candle(A, C + "/Vis", spec["candle"]["colour"]); _hull(A, C + "/Col", candle_points(), pm=pw, offset=0.0002); _damp(prim, 1.0)
    # the greeting card: a folded card standing like a tent, on both faces a large candle in the birthday colour
    g = spec["card"]; G = ROOT + "/Card"; A.xform(G, (*g["center_xy"], BT), float(g["yaw_deg"])); W, L, t = 0.104, 0.095, math.radians(14.0)
    d = L * math.sin(t)
    _solid(A, G + "/Tent", [[x, y, z] for x in (-W / 2, W / 2) for y, z in ((-d, 0.0), (d, 0.0), (0.0, L * math.cos(t)))], A.mat("CardWhite", (.97, .96, .93), .7), A.pmat("card", .5, .45))
    col = A.mat("Wax_" + spec["candle"]["colour"], COLOURS[spec["candle"]["colour"]], .45); flame = A.mat("CardFlame", (.98, .72, .10), .6); cream = A.mat("CardCake", (.62, .40, .26), .7)
    for s in (-1, 1):
        def patch(name, pts, look, h):                                 # points (across, up the face), h proud of it
            out = [[u, s * (d - w * math.sin(t) + e * math.cos(t)), w * math.cos(t) + e * math.sin(t)] for u, w in pts for e in (0.0, h)]
            _hull(A, G + f"/Face{'NP'[s > 0]}{name}", out, look)
        rect = lambda u0, u1, w0, w1: [(u0, w0), (u1, w0), (u1, w1), (u0, w1)]   # noqa: E731
        patch("Cake", rect(-0.036, 0.036, 0.008, 0.024), cream, 0.0004); patch("Candle", rect(-0.010, 0.010, 0.024, 0.066), col, 0.0005)
        patch("Flame", [(-0.005, 0.072), (0.0, 0.067), (0.005, 0.072), (0.0, 0.086)], flame, 0.0005)
        for n, r in (("EdgeL", rect(-0.050, -0.045, 0.004, 0.091)), ("EdgeR", rect(0.045, 0.050, 0.004, 0.091))):
            patch(n, r, col, 0.0004)


def add_wine(A, spec):
    """The bottle (a rigid body, its frame at its base's middle: body, shoulder and the neck under the bore as hulls, the neck
    and its lip as rings of 24 sectors round the bore), the cork (a rigid body, its frame at its top's middle), the saucer."""
    b = spec["bottle"]; bx, by = b["center_xy"]; glass = A.mat("WineGlassGreen", (.05, .16, .08), .08); pb = A.pmat("bottle_glass", BOTTLE_MU, BOTTLE_MU * 0.9)
    _, B = _part(A, "bottle", (bx, by, BT), 0.0, BOTTLE_MASS, (0, 0, 0.090), (0.0115, 0.0115, 0.0040))
    zs = BODY_H + SHOULDER_H; zb = BOT_H - BORE_D
    _solid(A, B + "/Body", _prism(_poly(BODY_R, 40), 0.0, BODY_H), glass, pb, offset=.0005)
    _solid(A, B + "/Shoulder", [[x, y, BODY_H] for x, y in _poly(BODY_R, 32)] + [[x, y, zs] for x, y in _poly(NECK_R, 24)], glass, pb)
    _solid(A, B + "/NeckFoot", _prism(_poly(NECK_R, 24), zs, zb), glass, pb)
    for n, r1, z0, z1 in (("Neck", NECK_R, zb, BOT_H - LIP_H), ("Lip", LIP_R, BOT_H - LIP_H, BOT_H)):
        _shell(A, B + f"/{n}Col", _ring(BORE_R, r1, z0, z1), 24, pm=pb); _shell(A, B + "/" + n, _ring(BORE_R, r1, z0, z1), 32, look=glass)
    A.prism(B + "/BoreShade", (0.0, 0.0, zb + 0.0003), BORE_R, 0.0004, A.mat("WineDark", (.12, .02, .04), .3), 24)
    ink = A.mat("LabelInk", (.45, .06, .08), .5)
    A.prism(B + "/Paper", (0.0, 0.0, 0.080), BODY_R + 0.0004, 0.080, A.mat("LabelCream", (.90, .86, .74), .7), 48); A.prism(B + "/PaperBand", (0.0, 0.0, 0.105), BODY_R + 0.0007, 0.012, ink, 48)
    _, C = _part(A, "cork", (bx, by, b["top_z"]), 0.0, CORK_MASS)
    _solid(A, C + "/Body", _prism(_poly(CORK_R, 28), -CORK_L, 0.0), A.mat("Cork", (.62, .45, .28), .85), A.pmat("cork", CORK_MU, CORK_MU))
    A.prism(C + "/Stamp", (0.0, 0.0, 0.0001), CORK_R - 0.002, 0.0002, A.mat("CorkStamp", (.40, .12, .12), .8), 24)
    A.prism(C + "/WineEnd", (0.0, 0.0, -CORK_L + 0.0003), CORK_R + 0.0002, 0.0008, A.mat("CorkWine", (.35, .05, .08), .7), 28)
    x, y = spec["saucer"]["center_xy"]; Q = ROOT + "/Saucer"; china = A.mat("SaucerChina", (.94, .94, .92), .25); ps = A.pmat("china", .5, .45)
    _solid(A, Q + "/Floor", _prism(_poly(SAUCER_R, 40), BT, BT + SAUCER_H, x, y), china, ps)
    prof = _ring(SAUCER_R - 0.006, SAUCER_R, BT + SAUCER_H, BT + SAUCER_H + SAUCER_RIM)
    _shell(A, Q + "/RimCol", prof, 28, pm=ps, cx=x, cy=y); _shell(A, Q + "/Rim", prof, 48, look=china, cx=x, cy=y)


def add_oven(A, spec):
    """The toaster oven (static; its own frame: x into it, turned so that this is world +y), its rack and open door, and the
    muffin tray (a rigid body in the same orientation, its frame at the middle of its underside, the cups' bottoms)."""
    o = spec["oven"]; P = ROOT + "/Oven"; D, W, H = OVEN; A.xform(P, (o["center_x"], o["front_y"], BT), 90.0)
    steel = A.mat("OvenSteel", (.70, .71, .72), .3, .85); black = A.mat("OvenBlack", (.06, .06, .07), .5); inner = A.mat("OvenInner", (.30, .29, .28), .6, .3)
    pm = A.pmat("oven_steel", .5, .45); z0, z1 = FEET, FEET + H; side = W / 2 - CAV_Y
    for n, c, sz in (("Floor", (D / 2, 0, (z0 + CAV_Z0) / 2), (D, W, CAV_Z0 - z0)), ("Ceiling", (D / 2, 0, (CAV_Z1 + z1) / 2), (D, W, z1 - CAV_Z1)),
                     ("Back", (D - WALL / 2, 0, (z0 + z1) / 2), (WALL, W, H)), ("SideL", (D / 2, CAV_Y + side / 2, (z0 + z1) / 2), (D, side, H)),
                     ("SideR", (D / 2, -CAV_Y - side / 2, (z0 + z1) / 2), (D, side, H))):
        _slab(A, P + "/" + n, c, sz, steel, pm)
    A.box(P + "/BackLining", (D - WALL - 0.0005, 0, (CAV_Z0 + CAV_Z1) / 2), (0.001, 2 * CAV_Y - 0.002, CAV_Z1 - CAV_Z0 - 0.002), inner, .0002)
    A.box(P + "/Panel", (-0.0005, 0, (CAV_Z1 + z1) / 2), (0.001, W - 0.02, z1 - CAV_Z1 - 0.010), black, .0002)
    for k in range(3):
        A.box(P + f"/Dial{k}", (-0.004, -0.09 + 0.09 * k, (CAV_Z1 + z1) / 2), (0.008, 0.020, 0.020), steel, .004)
    glow = A.mat("OvenElement", (.6, .2, .05), .5, 0, emissive=(3.0, 0.8, 0.15))
    for k in range(3):
        A.box(P + f"/Element{k}", (0.05 + 0.08 * k, 0, CAV_Z1 - 0.008), (0.006, 2 * CAV_Y - 0.03, 0.006), glow, .002)
    for k, (x, y) in enumerate(((0.02, 0.12), (0.02, -0.12), (D - 0.02, 0.12), (D - 0.02, -0.12))):
        A.box(P + f"/Foot{k}", (x, y, FEET / 2), (0.03, 0.03, FEET), black, .003)
    L = D - WALL - 0.005; wire = A.mat("RackWire", (.80, .80, .78), .3, .9)   # the rack: a plate collider under its wires
    A.collider_box(P + "/RackCol", (L / 2, 0, RACK_Z - 0.002), (L, 2 * CAV_Y - 0.004, 0.004), A.pmat("oven_rack", TRAY_MU, TRAY_MU), .0005)
    for k in range(9):
        A.box(P + f"/RackW{k}", (L / 2, -0.12 + 0.03 * k, RACK_Z - 0.0015), (L, 0.003, 0.003), wire, .001)
    for k in range(3):
        A.box(P + f"/RackX{k}", (0.02 + 0.10 * k, 0, RACK_Z - 0.0045), (0.004, 2 * CAV_Y - 0.004, 0.004), wire, .001)
    dz = RACK_Z - DOOR_DROP                                            # the open door
    A.box(P + "/Door", (-DOOR_L / 2, 0, dz - 0.006), (DOOR_L, DOOR_W, 0.012), steel, .003); A.collider_box(P + "/DoorCol", (-DOOR_L / 2, 0, dz - 0.006), (DOOR_L, DOOR_W, 0.012), A.pmat("oven_door", TRAY_MU, TRAY_MU), .0005)
    A.box(P + "/DoorGlass", (-DOOR_L / 2 + 0.01, 0, dz + 0.0001), (DOOR_L - 0.06, DOOR_W - 0.06, 0.0003), A.mat("OvenGlass", (.10, .12, .13), .05, opacity=0.55), .0001)
    A.box(P + "/DoorHandle", (-DOOR_L + 0.012, 0, dz - 0.028), (0.016, 0.22, 0.016), black, .004)
    for s in (-1, 1):
        A.box(P + f"/DoorArm{'NP'[s > 0]}", (-0.03, s * 0.12, (FEET + dz - 0.012) / 2), (0.06, 0.008, dz - 0.012 - FEET), steel, .002)
    # the tray
    X, Y, Hh = TRAY; tin = A.mat("TrayTin", (.46, .45, .44), .35, .8); dark = A.mat("TrayCupDark", (.22, .21, .20), .5, .6); pt = A.pmat("tray_tin", TRAY_MU, TRAY_MU)
    _, T = _part(A, "tray", spec["tray"]["start_xyz"], 90.0, TRAY_MASS)
    zt = Hh - SHEET_T / 2; sx0, sx1 = SLOT[0] - SLOT[1] / 2, SLOT[0] + SLOT[1] / 2; ys = (SLOT[2] / 2 + Y / 2) / 2; wy = Y / 2 - SLOT[2] / 2
    for n, c, sz in (("SheetFront", ((-X / 2 + sx0) / 2, 0, zt), (sx0 + X / 2, Y, SHEET_T)), ("SheetBack", ((sx1 + X / 2) / 2, 0, zt), (X / 2 - sx1, Y, SHEET_T)),
                     ("SheetL", (SLOT[0], ys, zt), (SLOT[1], wy, SHEET_T)), ("SheetR", (SLOT[0], -ys, zt), (SLOT[1], wy, SHEET_T)),
                     ("SkirtF", (-X / 2 + 0.0005, 0, Hh - SKIRT / 2), (0.001, Y, SKIRT)), ("SkirtB", (X / 2 - 0.0005, 0, Hh - SKIRT / 2), (0.001, Y, SKIRT)),
                     ("SkirtL", (0, Y / 2 - 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT)), ("SkirtR", (0, -Y / 2 + 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT))):
        _slab(A, T + "/" + n, c, sz, tin, pt, .0003)
    tops = [A.mat("MuffinTop", (.62, .38, .16), .8), A.mat("MuffinCocoa", (.30, .17, .10), .8)]; k = 0
    for cx in CUPS_X:
        for cy in CUPS_Y:
            cup = [[cx + x, cy + y, z] for r, z in ((CUP_RB, 0.0), (CUP_R, Hh - SHEET_T)) for x, y in _poly(r, 24)]
            muf = [[cx + x, cy + y, Hh + z] for r, z in ((CUP_R + 0.001, 0.0), (CUP_R + 0.003, 0.007), (0.020, 0.016), (0.010, 0.022)) for x, y in _poly(r, 16)]
            _solid(A, T + f"/Cup{k}", cup, dark, pt); _solid(A, T + f"/Muffin{k}", muf, tops[k % 2], pt); k += 1
    A.box(T + "/SlotEdge", (sx0 - 0.0015, 0.0, Hh + 0.0002), (0.003, SLOT[2] + 0.006, 0.0004), dark, .0001)


def build_scene(A, spec, backdrop=True):
    if backdrop:
        add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info = {"counter": add_counter(A, spec),
            "station": S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)}
    for f in (add_cake, add_candles, add_wine, add_oven):
        f(A, spec)
    return info


def post_build(H, spec):
    """The declared mechanisms: the ring's stick, the cork's grip, the grease under the muffin tray."""
    stage = H["stage"]; UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    for k in range(1, 8):                                              # the arm's links report their contacts too (the platform: only the hand, the fingers)
        PhysxSchema.PhysxContactReportAPI.Apply(stage.GetPrimAtPath(f"/World/Franka/panda_link{k}")).CreateThresholdAttr(0.0)

    def joint(kind, path, part, pos0, yaw0, force, torque, body0=None):
        k = kind.Define(stage, path); a = math.radians(yaw0) / 2
        if body0:
            k.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[body0])])
        k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
        k.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos0])); k.CreateLocalRot0Attr(Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a)))
        k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateBreakForceAttr(float(force)); k.CreateBreakTorqueAttr(float(torque)); k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
        PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
        return k.GetPrim()

    def lock(prim, axes, lo, hi):
        for ax in axes:
            la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(lo); la.CreateHighAttr(hi)
    r = joint(UsdPhysics.Joint, STICK_J, "ring", (*spec["cake"]["center_xy"], spec["ring"]["bottom_z"]), 0.0, spec["ring"]["stick_N"], 1.0e4)
    lock(r, ("transZ",), 0.0, 0.0); lock(r, ("rotX", "rotY"), 1.0, -1.0)   # low > high: the axis is locked
    joint(UsdPhysics.FixedJoint, GRIP_J, "cork", (0.0, 0.0, BOT_H), 0.0, spec["cork"]["pull_N"], 1.0e4, body0="bottle")
    g = joint(UsdPhysics.Joint, GREASE_J, "tray", spec["tray"]["start_xyz"], 90.0, 1.0e4, 1.0e4)
    lock(g, ("transY", "rotX", "rotY", "rotZ"), 1.0, -1.0)
    d = UsdPhysics.DriveAPI.Apply(g, "transX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(spec["tray"]["grease_N"]))
    return {"ring_stick": STICK_J, "cork_grip": GRIP_J, "grease": GREASE_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.42, 0.12, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/Oven/Door", "oven door"), ("/Oven/Rack", "oven rack"), ("/Oven/", "oven"), ("/Cake/", "cake"), ("/Flower/", "flower"), ("/Board/", "board"), ("/Mat/", "mat"),
          ("/Sink/", "sink"), ("/CandleBox/", "box"), ("/Neighbours/", "neighbour"), ("/Card/", "card"), ("/Saucer/", "saucer"), ("/Bench/", "counter"))


def name_of(p):
    """No name may hold a part's name (the platform looks for them inside contact names)."""
    return next((n for key, n in STATIC if key in p), None)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _off(p, xy):
    return float(math.hypot(p[0] - xy[0], p[1] - xy[1]))


def geometry(env):
    """Where every part is, relative to where it belongs (m, deg)."""
    sp = env.spec; g = {}
    pose = {k: (np.asarray(s["pos"], float), _R(s["quat_wxyz"])) for k, s in ((k, env.part_state(k)) for k in PARTS)}
    p, R = pose["cover"]; m = sp["mat"]
    g["cover"] = {"lift": float(p[2] - sp["cover"]["pos"][2]), "mat_r": _off(p, m["center_xy"]), "mat_up": float(p[2] - m["top_z"]), "tilt": _tilt(R),
                  "top": p + R @ np.array([0, 0, COVER_H]), "sticker": p + R @ np.array([*sp["cover"]["sticker_xy"], COVER_H])}
    p, R = pose["ring"]; k = sp["sink"]
    g["ring"] = {"lift": float(p[2] - sp["ring"]["bottom_z"]), "sink": (float(p[0] - k["center_xy"][0]), float(p[1] - k["center_xy"][1]), float(p[2] - k["floor_z"])), "tilt": _tilt(R)}
    p, R = pose["candle"]; h = sp["holder"]
    g["candle"] = {"lift": float(p[2] - sp["candle"]["pos"][2]), "hole_r": _off(p, h["center_xy"]), "hole_up": float(p[2] - h["hole_floor_z"]), "tilt": _tilt(R), "top": p + R @ np.array([0, 0, CANDLE_L])}
    pb, Rb = pose["bottle"]; p, R = pose["cork"]; s = sp["saucer"]; mid = p + R @ np.array([0.0, 0.0, -CORK_L / 2])
    g["cork"] = {"up": float((Rb.T @ (p - pb))[2] - BOT_H), "saucer_r": _off(mid, s["center_xy"]), "saucer_up": float(mid[2] - s["floor_z"])}
    g["bottle"] = {"tilt": _tilt(Rb), "moved": _off(pb, sp["bottle"]["center_xy"])}
    p, R = pose["tray"]; o = sp["oven"]; X = TRAY[0]
    g["tray"] = {"moved": float(sp["tray"]["start_xyz"][1] - p[1]), "back_out": float(o["front_y"] - (p[1] + X / 2)), "front_on": float((p[1] - X / 2) - o["door"]["y"][0]),
                 "up": float(p[2] - o["door"]["top_z"]), "tilt": _tilt(R), "slot": p + R @ np.array([SLOT[0], 0.0, TRAY[2]])}
    return g


def extra_state(env):
    """30 Hz, for verify.py (mm, deg): where each part is relative to where it belongs. When the tray is entirely out of the
    oven, the grease joint's break force and torque are lowered (declared): it lets go."""
    st = getattr(env, "_bt", None)
    if st is None:
        st = env._bt = {"seen": {}, "changes": []}
    g = geometry(env); mm = lambda v: round(1000 * v, 2); dg = lambda v: round(v, 2)   # noqa: E731
    v, r, c, k, b, t = (g[n] for n in ("cover", "ring", "candle", "cork", "bottle", "tray"))
    for key, on, text in (("cover_off", v["lift"] > 0.003, "the cover is off its board"), ("ring_freed", r["lift"] > 0.002, "the ring lets go of the cake"),
                          ("candle_out", c["lift"] > CBOX[2], "the candle is out of the box"), ("cork_out", k["up"] > 0.046, "the cork is out of the neck"),
                          ("tray_moving", t["moved"] > 0.005, "the muffin tray slides"), ("tray_out", t["back_out"] > 0.0, "the muffin tray is out of the oven")):
        if on and not st["seen"].get(key):
            st["seen"][key] = True; env.event(key, label=text)
            if key == "tray_out":
                jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(GREASE_J)); jt.GetBreakForceAttr().Set(0.01); jt.GetBreakTorqueAttr().Set(0.0001)
                st["changes"].append({"joint": GREASE_J, "change": "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (the tray is out of the oven)", "t": round(float(env.world.current_time), 4)})
    return {"cover_lift_mm": mm(v["lift"]), "cover_mat_r_mm": mm(v["mat_r"]), "cover_mat_up_mm": mm(v["mat_up"]), "cover_tilt_deg": dg(v["tilt"]),
            "ring_lift_mm": mm(r["lift"]), "ring_sink_dx_mm": mm(r["sink"][0]), "ring_sink_dy_mm": mm(r["sink"][1]), "ring_sink_up_mm": mm(r["sink"][2]), "ring_tilt_deg": dg(r["tilt"]),
            "candle_lift_mm": mm(c["lift"]), "candle_hole_r_mm": mm(c["hole_r"]), "candle_hole_up_mm": mm(c["hole_up"]), "candle_tilt_deg": dg(c["tilt"]),
            "cork_up_mm": mm(k["up"]), "cork_saucer_r_mm": mm(k["saucer_r"]), "cork_saucer_up_mm": mm(k["saucer_up"]), "bottle_tilt_deg": dg(b["tilt"]), "bottle_moved_mm": mm(b["moved"]),
            "tray_moved_mm": mm(t["moved"]), "tray_back_out_mm": mm(t["back_out"]), "tray_front_on_mm": mm(t["front_on"]), "tray_up_mm": mm(t["up"]), "tray_tilt_deg": dg(t["tilt"])}


def audit_extra(env):
    return {"declared_joint_changes": (getattr(env, "_bt", None) or {}).get("changes", []),
            "note": "the grease joint's break force and torque are lowered once the muffin tray is out of the oven; the other two break by themselves. No pose writes to parts."}


def hud(env):
    try:
        g = geometry(env)
        return (f"Measured: cover {1000 * g['cover']['lift']:+.0f} mm · ring {1000 * g['ring']['lift']:+.0f} mm · cork {1000 * g['cork']['up']:+.0f} mm · "
                f"muffin tray {1000 * g['tray']['moved']:.0f} mm out")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); L = lambda v, n=5: np.round(v, n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": L(s["pos"]), "quat_wxyz": L(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    v, r, c, k, b, t = (g[n] for n in ("cover", "ring", "candle", "cork", "bottle", "tray"))
    objs = {
        "cover": {**pose("cover"), "top_center_xyz": L(v["top"]), "sticker_center_xyz": L(v["sticker"]), "sticker_r_m": STICKER_R, "radius_m": COVER_R, "height_m": COVER_H, "wall_m": COVER_T,
                  "mass_kg": COVER_MASS, "underside_above_mat_m": round(v["mat_up"], 5), "tilt_deg": round(v["tilt"], 2),
                  "note": "pos = the middle of its lower edge; its flat top is smooth except for the paper sticker, on which a suction cup does not seal"},
        "ring": {**pose("ring"), "r_in_m": RING_RIN, "r_out_m": RING_ROUT, "h_m": RING_H, "mass_kg": RING_MASS, "lift_m": round(r["lift"], 5),
                 "note": "pos = the middle of its lower edge; how hard it sticks to the cake is not reported"},
        "candle": {**pose("candle"), "colour": sp["candle"]["colour"], "top_xyz": L(c["top"]), "width_m": 2 * CANDLE_A, "length_m": CANDLE_L, "mass_kg": CANDLE_MASS, "friction": CANDLE_MU,
                   "tilt_deg": round(c["tilt"], 2), "note": "the candle in the birthday colour; pos = its bottom's middle; twelve flats, two of them facing +-x and two +-y"},
        "cork": {**pose("cork"), "up_m": round(k["up"], 5), "r_m": CORK_R, "length_m": CORK_L, "mass_kg": CORK_MASS, "friction": CORK_MU,
                 "note": "pos = its top's middle (flush with the lip at the start); up_m = above the lip; how hard it grips the glass is not reported; out of the neck at 44 mm"},
        "bottle": {**pose("bottle"), "height_m": BOT_H, "body_r_m": BODY_R, "lip_r_m": LIP_R, "bore_r_m": BORE_R, "bore_depth_m": BORE_D, "mass_kg": BOTTLE_MASS, "note": "pos = its base's middle; free on the counter"},
        "tray": {**pose("tray"), "size_m": list(TRAY), "mass_kg": TRAY_MASS, "friction": TRAY_MU, "slot_top_xyz": L(t["slot"]), "slot_size_m": [SLOT[2], SLOT[1]], "back_edge_out_m": round(t["back_out"], 5),
                 "note": "pos = the middle of its underside; hot: only a printed tool may touch it; slot_top_xyz = the middle of its handle slot (its size along world x, y) at the sheet's top; "
                         "how hard it is stuck is not reported"}}
    fx = {"cake": {**sp["cake"], "note": "static; its top is 4 mm above the ring's rim; 3 mm clear of the ring's wall"},
          "candle_holder": {**sp["holder"], "r_m": HOLD_R}, "mat": sp["mat"], "sink_tray": {**sp["sink"], "rim_w_m": SINK[2], "rim_h_m": SINK[3]},
          "candle_box": {**{a: sp["box"][a] for a in ("center_xy", "plate_top_z", "floor_z", "wells_xy", "colours")}, "size_m": list(CBOX[:2]), "pitch_m": CPITCH, "index": sp["candle"]["index"],
                         "note": "the other candles do not move"},
          "card": {**sp["card"], "colour": sp["candle"]["colour"]}, "saucer": {**sp["saucer"], "rim_h_m": SAUCER_RIM}, "oven": sp["oven"],
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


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
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "cake_top": ((0.70, -0.16, BT + 0.56), (0.49, 0.03, BT + 0.09), 30.0),           # the cover's top and its sticker, past the arm
        "cake_side": ((0.36, -0.42, BT + 0.22), (0.49, 0.03, BT + 0.06), 30.0),
        "candle_box": ((0.22, 0.06, BT + 0.36), (0.34, 0.185, BT + 0.06), 34.0),
        "card": ((0.80, -0.22, BT + 0.24), (0.715, 0.165, BT + 0.05), 32.0),
        "bottle_neck": ((0.50, -0.38, BT + 0.44), (0.61, -0.24, BT + 0.275), 32.0),
        "saucer": ((0.80, -0.26, BT + 0.34), (0.66, -0.07, BT + 0.01), 28.0),
        "oven_front": ((0.40, 0.02, BT + 0.30), (0.42, 0.50, BT + 0.10), 24.0),
        "sink": ((0.02, 0.10, BT + 0.48), (0.02, 0.42, BT + 0.02), 26.0),
    }
