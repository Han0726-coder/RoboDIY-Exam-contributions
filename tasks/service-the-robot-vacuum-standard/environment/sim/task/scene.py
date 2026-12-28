"""Scene module of the RoboDIY Exam task service-the-robot-vacuum.

Service a robot vacuum cleaner that lies on its back: brush guard off, brush roller out, hair ring off its shaft, front
wheel out, pebble out of the wheel's socket; then wheel, roller and guard back.

A room at home. On a table the round vacuum (330 across, 98 tall) lies upside down in a low stand and does not move. In its
underside (z = 0 of its frame, x along the brush, mm): a guard plate 200 x 116 in a recess 3 deep, held by two spring
latches 100 apart, each 17 down a 7 x 14 slot; under it a bed 38 wide and 42 deep with the brush roller (170 long, bristles 34
across, two bare collars 18 across; its square end 8.5 deep in the drive's square socket, its other shaft end in a cradle);
beside it the front wheel unit (36 x 40 x 22, flush, 2 of gap round it) in its socket, whose floor has a well 18 x 22 going
down to 42 with a pebble in it. Beside the vacuum a stand with two V-blocks for the roller, a bin under the end of its shaft, a mat.

Coordinates: metres, Z up; table top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a part can
touch is a real PhysX collider; the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  LatchA, LatchB  prismatic joints world -> latch button, a spring up (stiffness hidden);
  GuardLock       fixed joint world -> guard. The runtime hook takes it off when both buttons are pushed 2.5 mm down at once,
                  and turns GuardSpring on (a D6 joint, sideways and turns locked, a spring to 5 mm up) until the guard has been lifted 8 mm
                  or is pushed home again (against the same spring force as GuardPress): it clicks;
  GuardPress      D6 joint world -> guard, free, a spring up within 5 mm of the seat, while the guard is put back;
                  pushed home it clicks: a new GuardLock;
  WheelSnap       compliant axial and rocking springs hold the unit until its release travel. WheelPress and a new
                  WheelSnap on the way back in, like the guard;
  HairGrip        D6 joint roller -> hair ring that lets it cant by 2 deg only. The hook measures the push on the ring along the
                  shaft on either side of it: pushed on one side only the ring cants and jams; when twice the weaker side's push
                  reaches the hidden force the hook takes the joint off and turns HairSlide on (a D6 joint, free along the shaft only, dragging lightly) until the ring has
                  passed the shaft's end.
  SpindleIndex    roller -> square spindle. The square unwinds to a new detent when the ring clears.
  SocketDrag      capped axial drag on the roller while its clean square slides in the fixed drive.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "service-the-robot-vacuum"
TITLE = "Robot vacuum service: brush guard, roller, hair ring and front wheel"
GOAL = ("Service the robot vacuum: take the ring of hair off its brush roller and the pebble out of its front wheel's socket, "
        "both into the bin, and put the wheel, the roller and the brush guard back.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 310000
FOOTER = ("Tool change and 3D print = assumed black-box service · latches, guard and wheel snaps, the hair's grip = declared "
          "joints (forces hidden)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: the latches' springs, the wheel's snap, the hair's grip."
BT = 0.80                                     # table top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.22, -0.80, 1.52), (0.48, 0.00, 0.87), 30.0)
PIP_OFF = (0.13, -0.17, 0.13)
PIP_FOCAL = 42.0
MECH = ROOT + "/Mech"
PARTS = {"guard": ROOT + "/Guard", "latch_a": MECH + "/ButtonA", "latch_b": MECH + "/ButtonB", "roller": ROOT + "/Roller", "spindle": ROOT + "/SquareSpindle",
         "hair": ROOT + "/HairRing", "wheel": ROOT + "/WheelUnit", "pebble": ROOT + "/Pebble"}
SEALABLE = {k: False for k in PARTS}
LOCK_J, POP_J, GPRESS_J = MECH + "/GuardLock", MECH + "/GuardSpring", MECH + "/GuardPress"
SNAP_J, WPRESS_J, HAIR_J, SLIDE_J = MECH + "/WheelSnap", MECH + "/WheelPress", MECH + "/HairGrip", MECH + "/HairSlide"
DRAG_J = MECH + "/SocketDrag"
SPINDLE_J = MECH + "/SpindleIndex"
DECLARED_JOINTS = [MECH + "/LatchA", MECH + "/LatchB", LOCK_J, POP_J, GPRESS_J, SNAP_J, WPRESS_J, HAIR_J, SLIDE_J, SPINDLE_J, DRAG_J]
SNAP_TRAVEL = 0.0018
HOOK_TILT, PRESS_LIMIT, SOCKET_LIMIT = 2.5, 10.0, 12.0
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True                       # on_contact needs the friction on the hair ring: pinched and pulled it comes off too
IK_SMOOTH = True
TX0, TX1, TY0, TY1 = -0.34, 0.86, -0.46, 0.66  # table top: x and y

# ---- the vacuum (its frame: the underside's plane z = 0, the brush along x, the guard's middle at the origin)
BODY_R, BODY_H, BODY_CY, STAND_H = 0.165, 0.098, 0.030, 0.012
ZS = BT + STAND_H + BODY_H                    # the underside's plane in the world
INNER = (-0.110, 0.110, -0.070, 0.130)        # the part of it with the cavities (x0, x1, y0, y1)
RECESS_D, RECESS_GAP = 0.003, 0.001
BED = (-0.090, 0.099, -0.019, 0.019, 0.042)   # x0, x1, y0, y1, depth
AXIS_D = 0.022                                # the roller's axis below the underside
DRV_FACE, DRV_BACK, DRV_H, DRV_OUT = -0.0765, -0.0865, 0.0055, 0.0120   # the drive: its mouth, its floor, half the socket, half its outside
CRADLE = (0.080, 0.084, 0.0058)               # the cradle: x0, x1, half its slot
LATCH_Y, LATCH_TRAVEL, LATCH_FREE, LATCH_PRELOAD = 0.050, 0.004, 0.0025, 0.001
BUTTON = (0.018, 0.011, 0.008)                # a latch button: x, y, tall; its top 0.5 mm under the guard
BUTTON_MASS = 0.03
# ---- the guard (its frame: its underside's middle)
GUARD, GUARD_T, GUARD_MASS = (0.200, 0.116), 0.004, 0.16
WIN_X, WIN_Y = 0.075, (0.006, 0.019)          # its two windows over the roller, either side of the rib
RIB = (0.064, 0.012, 0.018)                   # the rib it is carried by: x, y, its top above the guard's underside
BOSS, SLOT = (0.024, 0.014, 0.018), (0.014, 0.007)   # a latch boss: x, y, top; the slot through it: x, y
POP, GUARD_FREE, POP_K = 0.005, 0.008, 600.0
GUARD_HOLD = 0.012                            # GuardPress acts this high on the guard, above its centre of mass (0.004): it stands on the spring and does not tip over
# ---- the brush roller (its frame: on its axis, x along it, 170 long)
SQ = (-0.085, -0.075, 0.0050)                 # square end: x0, x1, half its side
FLANGE, NECK, COL_A = (-0.075, -0.072, 0.0090), (-0.072, -0.066, 0.0050), (-0.066, -0.052, 0.0090)
BRISTLE, COL_B, SHAFT = (-0.052, 0.036, 0.0170), (0.036, 0.058, 0.0090), (0.058, 0.085, 0.0050)
ROLLER_MASS, ROLLER_COM = 0.16, -0.007
HAIR_X, HAIR_W, HAIR_RI, HAIR_RO, HAIR_MASS = 0.0656, 0.006, 0.0052, 0.0080, 0.020
HAIR_CANT = 2.0                               # how far it cants when it is pushed on one side (deg)
HAIR_DRAG = 2.0                               # its drag on the shaft once it has come loose (N, a drive's cap)
# ---- the front wheel unit (its frame: its top's middle, flush with the underside when it is in)
WC = (0.0, 0.096)                             # its socket's middle in the vacuum's frame
WU, WGAP = (0.036, 0.040, 0.022), 0.002
BRIDGE = (0.016, 0.010, 0.001, 0.009)         # the axle bridge: x, y, its top and its underside below the unit's top
POCKET_Y, WPLATE = 0.017, 0.015               # the pockets reach to this |y|; the unit's floor plate starts this far down
WHEEL_MASS, WPRESS_UP = 0.06, 0.003
WELL = (0.018, 0.022, 0.042)                  # the well in the socket's floor: x, y, its floor below the underside
PEB_MASS = 0.005
# ---- beside the vacuum
VA, VB = (-0.0705, -0.0675), (0.051, 0.057)   # the V-blocks along the roller: in the groove of its neck, under the outer collar
AXIS_UP = 0.062                               # the roller's axis above the table in the V-blocks
CHEEK = (0.058, 0.072, 0.0115, 0.0145)        # the stand's cheeks beside the hair: x0, x1, |y| from, to
BIN = (0.062, 0.100, 0.090, 0.036, 0.003)     # the bin in the stand's frame: x of its inside, inside x, y, height, wall
MAT = (0.300, 0.150, 0.002)
CLICK_UP = 0.0004                             # pushed home to within this, the guard and the wheel click
LOCK_N = 1.0e5


# ------------------------------------------------------------------------------------------------------------ helpers
def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _at(xy, yaw_deg, x, y):
    dx, dy = _rot(yaw_deg, x, y)
    return [round(xy[0] + dx, 6), round(xy[1] + dy, 6)]


def _qz(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _wrap(a, period=360.0):
    return (a + period / 2) % period - period / 2


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: float(rng.uniform(a, b))   # noqa: E731
    vxy, vyaw = [0.515 + j(0.012), 0.105 + j(0.012)], j(8.0)
    sxy, syaw = [0.415 + j(0.010), -0.140 + j(0.006)], j(4.0)
    mxy = [0.475 + j(0.010), -0.335 + j(0.006)]
    drive = u(-45.0, 45.0)
    pxy, pyaw = [j(0.0010), j(0.0015)], u(-180.0, 180.0)
    latch, snap, wpress, gpress, hair = u(8.0, 16.0), u(12.0, 25.0), u(10.0, 18.0), u(14.0, 24.0), u(6.0, 15.0)   # hidden (N)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    w = _at(vxy, vyaw, *WC)
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(ZS + 0.05, 5),
        "vacuum": {"center_xy": r5(vxy), "yaw_deg": round(vyaw, 3), "underside_z": round(ZS, 5), "guard_seat_z": round(ZS - RECESS_D, 5),
                   "axis_z": round(ZS - AXIS_D, 5), "drive_deg": round(drive, 3)},
        "latches": {"xy": {"a": r5(_at(vxy, vyaw, 0, LATCH_Y)), "b": r5(_at(vxy, vyaw, 0, -LATCH_Y))},
                    "button_top_z": round(ZS - RECESS_D - 0.0005, 5), "release_N": round(latch, 3), "release_m": LATCH_FREE},
        "guard": {"press_N": round(gpress, 3), "mass": GUARD_MASS},
        "wheel": {"center_xy": r5(w), "pull_N": round(snap, 3), "press_N": round(wpress, 3), "mass": WHEEL_MASS},
        "well": {"center_xy": r5(w), "size": list(WELL), "floor_z": round(ZS - WELL[2], 5)},
        "pebble": {"offset": r5(pxy), "yaw_deg": round(pyaw, 2), "mass": PEB_MASS},
        "hair": {"slip_deg": round(float(rng.choice([-1, 1])) * u(12, 45), 3), "grip_N": round(hair, 3), "mass": HAIR_MASS},
        "stand": {"center_xy": r5(sxy), "yaw_deg": round(syaw, 3), "axis_z": round(BT + AXIS_UP, 5)},
        "bin": {"center_xy": r5(_at(sxy, syaw, BIN[0] + BIN[1] / 2, 0.0)), "yaw_deg": round(syaw, 3), "inner": [BIN[1], BIN[2]],
                "floor_z": round(BT + BIN[4], 5), "rim_z": round(BT + BIN[3], 5)},
        "mat": {"center_xy": r5(mxy), "size": list(MAT), "top_z": round(BT + MAT[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["hair.slip_deg", "vacuum.drive_deg", "latches.release_N", "wheel.pull_N", "wheel.press_N", "guard.press_N", "hair.grip_N"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("OakFloor", (.55, .40, .26), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_table(A, spec)
    info["station"] = S.add_station(A, spec)
    UsdGeom.Scope.Define(A.stage, MECH)
    add_vacuum(A, spec)
    add_beside(A, spec)
    add_guard(A, spec)
    add_buttons(A, spec)
    add_roller(A, spec)
    add_wheel(A, spec)
    add_pebble(A, spec)
    return info


# ----------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only living room around the table: a wooden floor, the room's other walls, a window, a bookcase, an office
    chair and a ceiling light. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):                                            # floor boards (visual seams)
        A.box(P + f"/Seam{k:02d}", (0.2, -3.2 + 0.58 * k, 0.0002), (7.0, 0.004, 0.0004), A.mat("FloorSeam", (.36, .25, .16), .6), .0001)
    wall = A.mat("RoomWallPaint", (.86, .85, .80), .85)
    A.box(P + "/SideWallL", (0.2, 2.2, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.2, -2.6, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/BackWall", (-2.2, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/Ceiling", (0.2, 0.0, 2.82), (7.0, 7.0, 0.04), A.mat("Ceiling", (.94, .94, .92), .9), .002)
    A.box(P + "/Window", (0.20, 2.135, 1.55), (1.10, 0.01, 0.90), A.mat("WindowDay", (.75, .85, .95), .2, 0, emissive=(1.7, 1.9, 2.2)), .002)
    A.box(P + "/WindowFrame", (0.20, 2.13, 1.55), (1.18, 0.012, 0.98), A.mat("WindowFrame", (.95, .95, .93), .5), .002)
    shelf = A.mat("BookcaseWhite", (.90, .89, .86), .6)
    A.box(P + "/Bookcase", (-1.40, 1.90, 0.95), (0.80, 0.34, 1.90), shelf, .004)
    cols = [(.55, .12, .10), (.12, .28, .50), (.20, .45, .25), (.80, .62, .20), (.30, .30, .32), (.60, .40, .55)]
    for r in range(4):
        for k in range(9):
            h = 0.20 + 0.03 * ((k * 7 + r * 3) % 4)
            A.box(P + f"/Book{r}_{k}", (-1.72 + 0.075 * k, 1.78, 0.30 + 0.45 * r + h / 2), (0.05, 0.20, h), A.mat(f"Book{(r + k) % 6}", cols[(r + k) % 6], .6), .002)
    dark = A.mat("ChairFabric", (.12, .13, .15), .8); metal = A.mat("ChairMetal", (.55, .57, .60), .3, .9)
    A.box(P + "/ChairSeat", (-0.62, 0.42, 0.48), (0.48, 0.48, 0.07), dark, .02)
    A.box(P + "/ChairBack", (-0.86, 0.42, 0.82), (0.06, 0.46, 0.56), dark, .02)
    A.prism(P + "/ChairColumn", (-0.62, 0.42, 0.25), 0.025, 0.40, metal, 16)
    A.box(P + "/Rug", (-0.30, 0.10, 0.003), (1.80, 1.30, 0.006), A.mat("RugGrey", (.42, .44, .46), .95), .001)
    A.prism(P + "/CeilingLamp", (0.10, 0.0, 2.76), 0.22, 0.05, A.mat("CeilingLampGlow", (.95, .95, .95), .3, 0, emissive=(9.0, 8.8, 8.2)), 32)
    A.box(P + "/WallBehind", (1.95, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    return info


def add_table(A, spec):
    """A wooden table (collider: its top), the robot's riser plate."""
    P = ROOT + "/Table"; oak = A.mat("TableOak", (.66, .50, .33), .45); leg = A.mat("TableLeg", (.90, .89, .86), .5)
    cx, cy, W, D = (TX0 + TX1) / 2, (TY0 + TY1) / 2, TX1 - TX0, TY1 - TY0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), oak, .003, .6)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("table_wood", .5, .45))
    for x, a in ((TX0 + 0.05, "F"), (TX1 - 0.05, "B")):
        for y, b in ((TY0 + 0.05, "R"), (TY1 - 0.05, "L")):
            A.box(P + "/Leg" + a + b, (x, y, (BT - 0.04) / 2), (0.06, 0.06, BT - 0.04), leg, .004)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)


# ---------------------------------------------------------------------------------------------------------- the solids
def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex solid: a visual if look is given, a collider if pm is."""
    h = A.hull(path, np.asarray(pts, float), look)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if look is None:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _solid(A, path, lo, hi, look, pm, bevel=.0004, offset=.0003):
    """A box: a bevelled visual and an exact box collider."""
    c = [(a + b) / 2 for a, b in zip(lo, hi)]; sz = [b - a for a, b in zip(lo, hi)]
    if look is not None: A.box(path, c, sz, look, bevel)
    if pm is not None: A.collider_box(path + "_col", c, sz, pm, offset)


def _cyl_x(r, x0, x1, n=32, ch=0.0):
    """Points of a cylinder along x (n-gon), its x1 end chamfered by ch."""
    out = []
    for x, rr in ((x0, r), (x1 - ch, r)) + (((x1, r - ch),) if ch else ()):
        out += [[x, rr * math.cos(2 * math.pi * k / n), rr * math.sin(2 * math.pi * k / n)] for k in range(n)]
    return out


def _carve(rect, holes, z0, z1):
    """Boxes that fill rect x z0..z1 without the holes (x0, x1, y0, y1, depth below 0): layers, then strips along x."""
    cuts = sorted({z0, z1} | {-h[4] for h in holes if z0 < -h[4] < z1}); out = []
    for a, b in zip(cuts[:-1], cuts[1:]):
        hs = [h for h in holes if -h[4] < b - 1e-9]
        ys = sorted({rect[2], rect[3]} | {v for h in hs for v in h[2:4]})
        for y0, y1 in zip(ys[:-1], ys[1:]):
            x = rect[0]
            for h in sorted(h for h in hs if h[2] < y1 - 1e-9 and h[3] > y0 + 1e-9) + [(rect[1],) * 2]:
                if h[0] > x + 1e-9: out.append(((x, y0, a), (h[0], y1, b)))
                x = max(x, h[1])
    return out


# -------------------------------------------------------------------------------------------------- the vacuum (static)
def add_vacuum(A, spec):
    v = spec["vacuum"]; P = ROOT + "/Vacuum"
    A.xform(P, (*v["center_xy"], ZS), v["yaw_deg"])
    shell = A.mat("VacShell", (.34, .36, .39), .55); inside = A.mat("VacInside", (.52, .54, .56), .6); pm = A.pmat("vac_abs", .35, .30)
    ax0, ax1, ay0, ay1 = INNER; r2 = BODY_R
    arc = lambda a0, a1, n=14: [(r2 * math.cos(a0 + (a1 - a0) * k / n), BODY_CY + r2 * math.sin(a0 + (a1 - a0) * k / n)) for k in range(n + 1)]   # noqa: E731
    hy0, hy1, cxr = math.asin((ay1 - BODY_CY) / r2), math.asin((ay0 - BODY_CY) / r2), math.asin(ax1 / r2)
    yc = math.sqrt(r2 ** 2 - ax1 ** 2)
    segs = {"Right": arc(cxr - math.pi / 2, math.pi / 2 - cxr), "Left": arc(math.pi / 2 + cxr, 3 * math.pi / 2 - cxr),
            "Top": [(ax0, ay1), (ax1, ay1), (ax1, BODY_CY + yc), (ax0, BODY_CY + yc)] + [p for p in arc(hy0, math.pi - hy0) if abs(p[0]) <= ax1 + 1e-6],
            "Bottom": [(ax0, ay0), (ax1, ay0), (ax1, BODY_CY - yc), (ax0, BODY_CY - yc)] + [p for p in arc(math.pi - hy1, 2 * math.pi + hy1) if abs(p[0]) <= ax1 + 1e-6]}
    for nm, poly in segs.items():                                          # the round body outside the part with the cavities
        _hull(A, P + "/Seg" + nm, [[x, y, z] for x, y in poly for z in (-BODY_H, 0.0)], shell, pm, .0005)
    rx, ry = GUARD[0] / 2 + RECESS_GAP, GUARD[1] / 2 + RECESS_GAP; wx, wy = WU[0] / 2 + WGAP, WU[1] / 2 + WGAP
    b = (BUTTON[0] / 2 + 0.001, BUTTON[1] / 2 + 0.001)
    holes = [BED, (-rx, rx, -ry, ry, RECESS_D), (WC[0] - wx, WC[0] + wx, WC[1] - wy, WC[1] + wy, WU[2]),
             (WC[0] - WELL[0] / 2, WC[0] + WELL[0] / 2, WC[1] - WELL[1] / 2, WC[1] + WELL[1] / 2, WELL[2])]
    holes += [(-b[0], b[0], s * LATCH_Y - b[1], s * LATCH_Y + b[1], 0.018) for s in (-1, 1)]
    for k, (lo, hi) in enumerate(_carve(INNER, holes, -BODY_H, 0.0)):
        _solid(A, P + f"/Core{k:02d}", lo, hi, shell if hi[2] > -1e-6 else inside, pm, .0001, .0005)
    # the drive at the bed's -x end: a square hub with a square socket, turned by the drive's angle; its mouth opens 1 mm
    D = P + "/Drive"; dark = A.mat("DriveBlack", (.05, .05, .055), .4); pd = A.pmat("drive_pom", .15, .12)
    q = UsdGeom.Xform.Define(A.stage, D); api = UsdGeom.XformCommonAPI(q)
    api.SetTranslate(Gf.Vec3d(0, 0, -AXIS_D)); api.SetRotate(Gf.Vec3f(float(v["drive_deg"]), 0, 0))
    for k in range(4):
        c, s = math.cos(k * math.pi / 2), math.sin(k * math.pi / 2)
        for nm, x0, x1, h0, h1 in (("Wall", DRV_BACK, DRV_FACE - 0.0013, DRV_H, DRV_H), ("Mouth", DRV_FACE - 0.0013, DRV_FACE, DRV_H, DRV_H + 0.001)):
            pts = [[x, c * a - s * t, s * a + c * t] for x, h in ((x0, h0), (x1, h1)) for a, t in ((h, -h), (h, h), (DRV_OUT, -DRV_OUT), (DRV_OUT, DRV_OUT))]
            _hull(A, D + f"/{nm}{k}", pts, dark)
        # its collider: one solid from the floor to the mouth, over the full width, so that no seam lies where the square end slides (seams threw it back)
        pts = [[x, c * a - s * t, s * a + c * t] for x, h in ((DRV_BACK, DRV_H), (DRV_FACE - 0.0013, DRV_H), (DRV_FACE, DRV_H + 0.001)) for a in (h, DRV_OUT) for t in (-DRV_OUT, DRV_OUT)]
        _hull(A, D + f"/Side{k}", pts, None, pd)
    _solid(A, D + "/Back", (BED[0], -DRV_OUT, -DRV_OUT), (DRV_BACK, DRV_OUT, DRV_OUT), dark, pd)
    A.box(D + "/Mark", ((DRV_BACK + DRV_FACE) / 2, 0, DRV_OUT), (0.0085, 0.002, 0.0003), A.mat("PaintWhite", (.93, .93, .90), .6), .0001)
    # the cradle for the shaft's end: a U, its slot's mouth chamfered
    x0, x1, h = CRADLE; zb, zt = -BED[4], -AXIS_D + 0.007; zf = -AXIS_D - SHAFT[2] - 0.0002
    grey = A.mat("CradleGrey", (.62, .63, .64), .5)
    _solid(A, P + "/CradleFoot", (x0, -h, zb), (x1, h, zf), grey, pd)
    for nm, lo, hi, sg in (("Yp", (x0, h, zb), (x1, BED[3], zt), -1), ("Ym", (x0, BED[2], zb), (x1, -h, zt), 1)):
        A.make_collider(A.chamfered_bar(P + "/Cradle" + nm, lo, hi, 1, sg, 0.003, mat=grey), pd, .0003)
    # the stand it lies in, side wheels and rating plate (visual but the stand)
    _hull(A, P + "/StandRing", [[0.130 * math.cos(t), BODY_CY + 0.130 * math.sin(t), z] for t in np.linspace(0, 2 * math.pi, 32, endpoint=False) for z in (-BODY_H - STAND_H, -BODY_H)],
          A.mat("StandWood", (.80, .68, .50), .6), pm, .0005)
    rub = A.mat("RubberBlack", (.04, .04, .045), .85)
    for s in (-1, 1):
        A.box(P + f"/SideWheel{s + 1}", (s * 0.128, 0.050, 0.0001), (0.022, 0.066, 0.0004), rub, .0001)
        A.box(P + f"/Contact{s + 1}", (s * 0.040, 0.158, 0.0001), (0.018, 0.010, 0.0004), A.mat("ContactSteel", (.75, .76, .78), .25, .9), .0001)
    A.box(P + "/Plate", (0.0, -0.092, 0.0001), (0.070, 0.022, 0.0004), A.mat("RatingPlate", (.85, .85, .82), .5), .0001)


# ------------------------------------------------------------------------------------------- the stand, the bin, the mat
def add_beside(A, spec):
    """The roller's stand (two V-blocks and two cheeks beside the shaft's end on one foot), the bin under the shaft's end and the mat: static."""
    s = spec["stand"]; P = ROOT + "/VStand"; A.xform(P, (*s["center_xy"], BT), s["yaw_deg"])
    wood = A.mat("StandBirch", (.84, .74, .56), .55); pm = A.pmat("stand_waxed", .10, .08, "min")
    _solid(A, P + "/Foot", (-0.080, -0.030, 0.0), (0.0570, 0.030, 0.008), wood, pm, .001)
    for nm, (x0, x1), r in (("A", VA, NECK[2]), ("B", VB, COL_B[2])):        # 90 deg V whose faces touch the round at 45 deg
        zv = AXIS_UP - r * math.sqrt(2.0); w = 0.016; zt = AXIS_UP + 0.003
        _solid(A, P + "/V" + nm + "Post", (x0, -w, 0.0079), (x1, w, zv), wood, pm, .0002)
        for g in (-1, 1):
            _hull(A, P + f"/V{nm}Side{g + 1}", [[x, g * y, z] for x in (x0, x1) for y, z in ((0.0, zv), (w, zv), (w, zt), (zt - zv, zt))], wood, pm)
    for g in (-1, 1):
        lo, hi = sorted((g * CHEEK[2], g * CHEEK[3]))
        _solid(A, P + f"/Cheek{g + 1}", (0.0535, lo, AXIS_UP - 0.008), (CHEEK[1], hi, AXIS_UP + 0.012), wood, pm, .0003)
        lo, hi = sorted((g * 0.0145, g * 0.022))
        _solid(A, P + f"/Arm{g + 1}", (0.0535, lo, 0.0079), (VB[1], hi, AXIS_UP + 0.012), wood, pm, .0003)
    b = spec["bin"]; B = ROOT + "/Bin"; IX, IY = b["inner"]; H, W = BIN[3], BIN[4]
    A.xform(B, (*b["center_xy"], BT), b["yaw_deg"]); red = A.mat("BinRed", (.70, .13, .10), .5); pb = A.pmat("bin_pp", .5, .4)
    for nm, lo, hi in (("Floor", (-IX / 2 - W, -IY / 2 - W, 0), (IX / 2 + W, IY / 2 + W, W)), ("Xm", (-IX / 2 - W, -IY / 2 - W, W), (-IX / 2, IY / 2 + W, H)),
                       ("Xp", (IX / 2, -IY / 2 - W, W), (IX / 2 + W, IY / 2 + W, H)), ("Ym", (-IX / 2, -IY / 2 - W, W), (IX / 2, -IY / 2, H)), ("Yp", (-IX / 2, IY / 2, W), (IX / 2, IY / 2 + W, H))):
        _solid(A, B + "/" + nm, lo, hi, red, pb, .0006)
    m = spec["mat"]; M = ROOT + "/Mat"; A.xform(M, (*m["center_xy"], BT), 0.0)
    _solid(A, M + "/Felt", (-MAT[0] / 2, -MAT[1] / 2, 0), (MAT[0] / 2, MAT[1] / 2, MAT[2]), A.mat("MatBlue", (.16, .28, .42), .9), A.pmat("mat_felt", .7, .6), .0005, .0005)


# ----------------------------------------------------------------------------------------------------- the moving parts
def _body(A, name, xyz, yaw, mass, inertia, com=(0, 0, 0)):
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in xyz), yaw, mass); m = UsdPhysics.MassAPI(prim)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia)); m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    return PARTS[name]


def add_guard(A, spec):
    v = spec["vacuum"]; G = _body(A, "guard", (*v["center_xy"], v["guard_seat_z"]), v["yaw_deg"], GUARD_MASS, (2.0e-4, 5.5e-4, 7.4e-4), (0, 0, 0.004))
    org = A.mat("GuardOrange", (.86, .36, .08), .45); pm = A.pmat("guard_abs", .5, .45)
    hx, hy = GUARD[0] / 2, GUARD[1] / 2; sx, sy = SLOT[0] / 2, SLOT[1] / 2; bx, by = BOSS[0] / 2, BOSS[1] / 2
    boxes = [((-hx, -WIN_Y[0], 0), (hx, WIN_Y[0], GUARD_T))]                   # the middle bar, over the roller
    for g in (-1, 1):
        box = lambda x0, x1, y0, y1, z0, z1: boxes.append(((x0, min(g * y0, g * y1), z0), (x1, max(g * y0, g * y1), z1)))   # noqa: E731
        box(-hx, -WIN_X, WIN_Y[0], WIN_Y[1], 0, GUARD_T); box(WIN_X, hx, WIN_Y[0], WIN_Y[1], 0, GUARD_T)
        box(-hx, -sx, WIN_Y[1], hy, 0, GUARD_T); box(sx, hx, WIN_Y[1], hy, 0, GUARD_T)
        box(-sx, sx, WIN_Y[1], LATCH_Y - sy, 0, GUARD_T); box(-sx, sx, LATCH_Y + sy, hy, 0, GUARD_T)
        box(-bx, -sx, LATCH_Y - by, LATCH_Y + by, GUARD_T, BOSS[2]); box(sx, bx, LATCH_Y - by, LATCH_Y + by, GUARD_T, BOSS[2])
        box(-sx, sx, LATCH_Y - by, LATCH_Y - sy, GUARD_T, BOSS[2]); box(-sx, sx, LATCH_Y + sy, LATCH_Y + by, GUARD_T, BOSS[2])
    boxes.append(((-RIB[0] / 2, -RIB[1] / 2, GUARD_T), (RIB[0] / 2, RIB[1] / 2, RIB[2])))
    for k, (lo, hi) in enumerate(boxes):
        _solid(A, G + f"/B{k:02d}", lo, hi, org, pm, .0002)


def add_buttons(A, spec):
    """The two latch buttons under the guard's slots: free bodies on spring slides to the world; the guard passes them."""
    v, l = spec["vacuum"], spec["latches"]; blue = A.mat("LatchBlue", (.10, .35, .80), .4); pm = A.pmat("latch_pom", .3, .25)
    k = l["release_N"] / (LATCH_FREE + LATCH_PRELOAD); X, Y, Z = BUTTON
    for key in ("a", "b"):
        x, y = l["xy"][key]; z = l["button_top_z"]
        B = _body(A, "latch_" + key, (x, y, z), v["yaw_deg"], BUTTON_MASS, (2e-6, 2e-6, 2e-6), (0, 0, -Z / 2))
        _solid(A, B + "/Body", (-X / 2, -Y / 2, -Z), (X / 2, Y / 2, 0), blue, pm)
        UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(B)).CreateFilteredPairsRel().SetTargets([Sdf.Path(PARTS["guard"])])
        j = UsdPhysics.PrismaticJoint.Define(A.stage, MECH + "/Latch" + key.upper()); j.CreateBody1Rel().SetTargets([B]); j.CreateAxisAttr("Z")
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(x, y, z)); j.CreateLocalRot0Attr().Set(_qz(v["yaw_deg"]))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        j.CreateLowerLimitAttr(-LATCH_TRAVEL); j.CreateUpperLimitAttr(0.0); j.CreateCollisionEnabledAttr(False)
        d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear"); d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(15.0)
        d.CreateTargetPositionAttr(LATCH_PRELOAD); PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())


def add_roller(A, spec):
    """The brush roller with its hair ring, seated: its square end in the drive, its shaft's end in the cradle."""
    v = spec["vacuum"]; phi, yaw = v["drive_deg"], v["yaw_deg"]
    Rl = _body(A, "roller", (*v["center_xy"], v["axis_z"]), yaw, ROLLER_MASS, (2.0e-5, 3.4e-4, 3.4e-4), (ROLLER_COM, 0, 0))

    core = A.mat("RollerCore", (.86, .86, .84), .45); br = A.mat("BristleGreen", (.12, .50, .38), .9); tuft = A.mat("BristleTuft", (.80, .82, .84), .9)
    pm = A.pmat("roller_abs", .40, .35, "min"); pb = A.pmat("bristles", .30, .25, "min")
    h = SQ[2]; c = 0.001                                                      # the square end, its tip chamfered
    tip_xy = _at(v["center_xy"], yaw, SQ[1], 0.0)
    tip = _body(A, "spindle", (*tip_xy, v["axis_z"]), yaw, .016, (5e-7, 7e-7, 7e-7), (-.005, 0, 0))
    UsdGeom.XformCommonAPI(A.stage.GetPrimAtPath(tip)).SetRotate(Gf.Vec3f(float(phi), 0, float(yaw)))
    _hull(A, tip + "/Square", [[x - SQ[1], a * w, b * w] for x, w in ((SQ[0], h - c), (SQ[0] + c, h), (SQ[1], h)) for a in (-1, 1) for b in (-1, 1)], core, pm)
    for nm, (x0, x1, r) in (("Flange", FLANGE), ("Neck", NECK), ("CollarA", COL_A), ("CollarB", COL_B)):
        _hull(A, Rl + "/" + nm, _cyl_x(r, x0, x1), core)
        c = UsdGeom.Cylinder.Define(A.stage, Rl + f"/{nm}_col"); c.CreateAxisAttr("X"); c.CreateRadiusAttr(r); c.CreateHeightAttr(x1 - x0)   # truly
        UsdGeom.XformCommonAPI(c).SetTranslate(Gf.Vec3d((x0 + x1) / 2, 0, 0)); A.make_collider(c.GetPrim(), pm, .0003)     # round: a hull's flats keep
        UsdGeom.Imageable(c).MakeInvisible()                               # it from rolling in the V-blocks
    _hull(A, Rl + "/Shaft", _cyl_x(SHAFT[2], SHAFT[0], SHAFT[1], 24, 0.0008), core, pm)
    _hull(A, Rl + "/Bristles", _cyl_x(BRISTLE[2], BRISTLE[0], BRISTLE[1]), br, pb)
    for k in range(4):                                                     # tufts in four spirals (visual)
        for i in range(9):
            a = math.pi / 2 * k + 0.16 * i; x = BRISTLE[0] + 0.0045 + 0.0098 * i
            A.box(Rl + f"/Tuft{k}{i}", (x, (BRISTLE[2] - .0003) * math.cos(a), (BRISTLE[2] - .0003) * math.sin(a)), (0.007, 0.0016, 0.0016), tuft, .0002)
    A.box(Rl + "/Mark", (-0.0735, 0, FLANGE[2]), (0.0028, 0.002, 0.0003), A.mat("PaintBlack", (.05, .05, .05), .6), .0001)
    p = _at(v["center_xy"], yaw, HAIR_X, 0.0)
    Hr = _body(A, "hair", (*p, v["axis_z"]), yaw, HAIR_MASS, (2e-6, 2e-6, 2e-6))

    fur = A.mat("HairBrown", (.22, .13, .08), .95); ph = A.pmat("hair", .15, .12, "min"); n = 12
    for k in range(n):
        t0, t1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n; ri = HAIR_RI / math.cos(math.pi / n)
        _hull(A, Hr + f"/Seg{k:02d}", [[x, r * math.cos(t), r * math.sin(t)] for x in (-HAIR_W / 2, HAIR_W / 2) for r in (ri, HAIR_RO) for t in (t0, t1)], fur, ph)


def add_wheel(A, spec):
    """The front wheel unit: a floor plate, two end blocks with the twin wheels, thin sides, and the axle bridge between two pockets."""
    v = spec["vacuum"]; W = _body(A, "wheel", (*spec["wheel"]["center_xy"], ZS), v["yaw_deg"], WHEEL_MASS, (1.2e-5, 1.0e-5, 1.4e-5), (0, 0, -0.013))
    dk = A.mat("WheelFrame", (.12, .12, .13), .5); wh = A.mat("WheelGrey", (.70, .71, .72), .7); pm = A.pmat("wheel_pp", .35, .30)
    hx, hy, H = WU[0] / 2, WU[1] / 2, WU[2]; px = BRIDGE[0] / 2
    _solid(A, W + "/Plate", (-hx, -hy, -H), (hx, hy, -WPLATE), dk, pm)
    for g in (-1, 1):
        lo, hi = sorted((g * px, g * hx)); _solid(A, W + f"/End{g + 1}", (lo, -hy, -WPLATE), (hi, hy, 0), dk, pm)
        lo, hi = sorted((g * POCKET_Y, g * hy)); _solid(A, W + f"/Side{g + 1}", (-px, lo, -WPLATE), (px, hi, 0), dk, pm)
        A.box(W + f"/Tread{g + 1}", (g * (px + 0.005), 0, 0.0001), (0.0070, 0.022, 0.0004), wh, .0001)
    _solid(A, W + "/Bridge", (-px, -BRIDGE[1] / 2, -BRIDGE[3]), (px, BRIDGE[1] / 2, -BRIDGE[2]), A.mat("BridgeSteel", (.72, .73, .75), .3, .9), pm)


def add_pebble(A, spec):
    v, w, p = spec["vacuum"], spec["well"], spec["pebble"]; x, y = _at(w["center_xy"], v["yaw_deg"], *p["offset"])
    B = _body(A, "pebble", (x, y, w["floor_z"] + 0.0001), v["yaw_deg"] + p["yaw_deg"], PEB_MASS, (6e-8, 6e-8, 7e-8), (0, 0, 0.0035))
    pts = [[.0045, .0005, .0030], [.0030, .0032, .0042], [-.0005, .0040, .0028], [-.0036, .0024, .0040], [-.0046, -.0004, .0030], [-.0028, -.0032, .0036],
           [.0008, -.0039, .0030], [.0034, -.0027, .0038], [.0028, .0010, .0], [-.0008, .0027, .0], [-.0028, -.0002, .0], [.0006, -.0026, .0], [.0020, .0008, .0070], [-.0016, .0014, .0072], [-.0004, -.0018, .0070]]
    _hull(A, B + "/Stone", pts, A.mat("PebbleStone", (.78, .74, .66), .8), A.pmat("pebble", .5, .45))


# ------------------------------------------------------------------------------------------------ the declared joints
def _joint(stage, path, body, pos, rot, locked=(), limits=None, enabled=True, collide=True):
    """A D6 joint world -> body at the world pose (pos, rot): locked axes, limited axes {axis: (low, high)}."""
    j = UsdPhysics.Joint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)]); p = j.GetPrim()
    for ax in locked:
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    for ax, (lo, hi) in (limits or {}).items():
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(float(lo)); la.CreateHighAttr(float(hi))
    PhysxSchema.PhysxJointAPI.Apply(p)
    q = rot if isinstance(rot, Gf.Quatf) else Gf.Quatf(*[float(v) for v in rot])
    j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos])); j.CreateLocalRot0Attr(q)
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateCollisionEnabledAttr(collide); j.CreateJointEnabledAttr(enabled)
    return j


def _drive(j, axis, k, d, target, cap=None):
    dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis); dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(float(k)); dr.CreateDampingAttr(float(d))
    if k: dr.CreateTargetPositionAttr(float(target))
    else: dr.CreateTargetVelocityAttr(float(target))
    if cap is not None: dr.CreateMaxForceAttr(float(cap))


ROTS, XYZ = ("rotX", "rotY", "rotZ"), ("transX", "transY", "transZ")


def _wheel_snap(stage, path, pos, rot, pull_N):
    j = _joint(stage, path, PARTS["wheel"], pos, rot, locked=("rotZ",))
    _drive(j, "transZ", pull_N / SNAP_TRAVEL, 6.0, 0.0)
    for axis in ("rotX", "rotY"):
        _drive(j, axis, .0015, .0001, 0.0)


def post_build(H, spec):
    """The declared joints as the scene starts (the latch buttons' slides are built with them)."""
    st = H["stage"]; v = spec["vacuum"]; q = _qz(v["yaw_deg"]); g0 = (*v["center_xy"], v["guard_seat_z"]); w0 = (*spec["wheel"]["center_xy"], ZS)
    _joint(st, LOCK_J, PARTS["guard"], g0, q, locked=XYZ + ROTS)
    k = POP_K; _drive(_joint(st, POP_J, PARTS["guard"], g0, q, locked=("transX", "transY") + ROTS, enabled=False), "transZ", k, 12.0, POP + GUARD_MASS * 9.81 / k)
    j = _joint(st, GPRESS_J, PARTS["guard"], (*g0[:2], g0[2] + GUARD_HOLD), q, enabled=False); j.GetLocalPos1Attr().Set(Gf.Vec3f(0, 0, GUARD_HOLD))
    _drive(j, "transZ", spec["guard"]["press_N"] / POP, 20.0, POP)
    _wheel_snap(st, SNAP_J, w0, q, spec["wheel"]["pull_N"])
    _drive(_joint(st, WPRESS_J, PARTS["wheel"], w0, q, enabled=False), "transZ", spec["wheel"]["press_N"] / WPRESS_UP, 20.0, WPRESS_UP)
    for path, locked, lim in ((HAIR_J, XYZ + ("rotX",), {"rotY": (-HAIR_CANT, HAIR_CANT), "rotZ": (-HAIR_CANT, HAIR_CANT)}), (SLIDE_J, ("transY", "transZ") + ROTS, {"transX": (-0.002, 0.2)})):
        j = _joint(st, path, PARTS["hair"], (HAIR_X, 0, 0), Gf.Quatf(1, 0, 0, 0), locked=locked, limits=lim, enabled=path == HAIR_J, collide=False)
        j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["roller"])])
    _drive(j, "transX", 0.0, 1.0e3, 0.0, HAIR_DRAG)
    spindle = UsdPhysics.RevoluteJoint.Define(st, SPINDLE_J)
    spindle.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["roller"])])
    spindle.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["spindle"])])
    spindle.CreateLocalPos0Attr(Gf.Vec3f(SQ[1], 0, 0))
    phase = math.radians(v["drive_deg"]) / 2
    spindle.CreateLocalRot0Attr(Gf.Quatf(math.cos(phase), math.sin(phase), 0., 0.))
    spindle.CreateAxisAttr("X")
    spindle.CreateCollisionEnabledAttr(False)
    spindle.CreateLowerLimitAttr(0.0)
    spindle.CreateUpperLimitAttr(0.0)
    _drive(spindle, "angular", .03, .0008, 0.0, .045)
    drag = _joint(st, DRAG_J, PARTS["roller"], (*v["center_xy"], v["axis_z"]), q, enabled=False)
    _drive(drag, "transX", 0., 1e4, 0., 2.3)
    return {"mechanisms": MECH}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 2600., 4600.), ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 1100., 6200.),
                                 ("KeyFront", (1.2, -1.3, 1.9), (1.0, 0.8), 1300., 5200.), ("TableLamp", (0.45, 0.05, BT + 0.75), (0.30, 0.30), 500., 5000.)],
                             (0.4, 0.0, 0.8), dome=(HDRI, 650., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if ROOT + "/Vacuum/Drive/" in p:
        return "socket"
    for key, nm in (("/Vacuum/", "vacuum"), ("/VStand/", "roller_stand"), ("/Bin/", "bin"), ("/Mat/", "mat"), ("/Table/", "table")):
        if ROOT + key in p: return nm
    return None


def on_contact_wants(n0, n1):
    return ("roller" in (n0, n1) or "hair" in (n0, n1)) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """Between two trace rows: what the robot presses on the roller's bristles (the normal impulses of its contacts within
    their length, more than 10 mm off the axis) and what it pushes or drags (friction) the hair ring along the shaft, right and left of it."""
    s = env.part_state("roller"); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"])
    if "hair" in (n0, n1):
        y = np.cross([0.0, 0.0, 1.0], R[:, 0]); push = env.__dict__.setdefault("_hair_push", [0.0, 0.0])        # level, across the shaft
        for pos, imp in [*points, *friction]:
            push[int(float((np.asarray(pos, float) - p) @ y) > 0.0)] += float(np.dot(np.asarray(imp, float), R[:, 0]))
        return
    for pos, imp in points:
        d = R.T @ (np.asarray(pos, float) - p)
        if BRISTLE[0] - 0.0005 <= d[0] <= BRISTLE[1] + 0.0005 and math.hypot(d[1], d[2]) > 0.0100:
            env._bristle = getattr(env, "_bristle", 0.0) + float(np.linalg.norm(imp))


def in_frame(xy, yaw, pos):
    return _rot(-yaw, float(pos[0]) - xy[0], float(pos[1]) - xy[1])


def seat_geom(spec, name, st):
    """The guard or the wheel unit from its seat: mm sideways and up, tilt and yaw (deg; both are the same turned by 180)."""
    v = spec["vacuum"]; xy, z = (v["center_xy"], v["guard_seat_z"]) if name == "guard" else (spec["wheel"]["center_xy"], ZS)
    p, R = np.asarray(st["pos"], float), _R(st["quat_wxyz"])
    return {"off": 1000 * math.hypot(p[0] - xy[0], p[1] - xy[1]), "up": 1000 * float(p[2] - z), "tilt": _tilt(R),
            "yaw": abs(_wrap(math.degrees(math.atan2(R[1, 0], R[0, 0])) - v["yaw_deg"], 180.0))}


def roller_geom(spec, st, spindle):
    """The roller from its place in the bed: mm out of the drive (along the axis), sideways, up, its axis's angle to the
    drive's (deg), its turn from the socket's square (deg, +-45)."""
    v = spec["vacuum"]; p, R = np.asarray(st["pos"], float), _R(st["quat_wxyz"]); a = R[:, 0]; yaw = math.radians(v["yaw_deg"]); d = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    x, y = in_frame(v["center_xy"], v["yaw_deg"], p)
    return {"out": 1000 * x, "side": 1000 * y, "up": 1000 * float(p[2] - v["axis_z"]), "axis": math.degrees(math.acos(max(-1.0, min(1.0, float(a @ d))))),
            "turn": _wrap(roll_deg(_R(spindle["quat_wxyz"])) - v["drive_deg"], 90.0)}


def roll_deg(R):
    """The roller's turn about its own axis (deg), 0 when its local z points up."""
    return math.degrees(math.atan2(float(R[2, 1]), float(R[2, 2])))


def _st(env):
    st = getattr(env, "_vac", None)
    if st is None:
        st = env._vac = {"lock": LOCK_J, "pop": None, "popped": False, "stiff": False, "gpress": False, "opened": False, "snap": SNAP_J, "wpress": False, "wheel_out": False,
                         "hooks_intact": True, "socket_intact": True, "hair_on": True, "hair_loose": False, "hair_N": 0.0, "hair_side_N": [0.0, 0.0], "n": 0, "changes": []}
    return st


def _enable(env, st, path, on, why):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))
    st["changes"].append({"joint": path, "change": f"jointEnabled -> {bool(on)} ({why})", "t": round(float(env.world.current_time), 4)})


def _made(env, st, path, why):
    st["changes"].append({"joint": path, "change": f"made ({why})", "t": round(float(env.world.current_time), 4)})


def _near_home(g, up):
    """On its springs: wider than any pose the recess or the socket allows (the wheel: 2.83 mm into a corner, turned by 6 deg)."""
    return g["off"] < 3.0 and g["tilt"] < 4.0 and g["yaw"] < 8.0 and g["up"] < up


def _guard_spring(env, st, sp, s):
    """The spring under the guard as it is let go: GuardSpring, and a new one where the guard lies if it was put back in between."""
    path = POP_J
    if st["opened"]:
        st["n"] += 1; path = f"{POP_J}_{st['n']}"
        j = _joint(env.stage, path, PARTS["guard"], (*s["pos"][:2], sp["vacuum"]["guard_seat_z"]), s["quat_wxyz"], locked=("transX", "transY") + ROTS, enabled=False)
        _drive(j, "transZ", POP_K, 12.0, POP + GUARD_MASS * 9.81 / POP_K); _made(env, st, path, "the guard let go again")
    _enable(env, st, path, True, "both latches down"); st.update(pop=path, popped=False, stiff=False, opened=True)


def _click_guard(env, st, s, g, off_path, why):
    _enable(env, st, off_path, False, why); st["n"] += 1; st["lock"] = f"{LOCK_J}_{st['n']}"; st["gpress"] = False; st["pop"] = None
    _joint(env.stage, st["lock"], PARTS["guard"], s["pos"], s["quat_wxyz"], locked=XYZ + ROTS); _made(env, st, st["lock"], why)
    env.event("guard_clicked", up_mm=round(g["up"], 2), label="both latches click: the guard is held")


def _update_guard(env, st, sp, down):
    s = env.part_state("guard"); g = seat_geom(sp, "guard", s)
    if st["lock"] and min(down) >= 1000 * LATCH_FREE:
        _enable(env, st, st["lock"], False, "both latches down"); st["lock"] = None; _guard_spring(env, st, sp, s)
        env.event("guard_released", latches_mm=[round(v, 2) for v in down], label="both latches down: the guard springs up")
    elif st["pop"] and g["up"] >= 1000 * GUARD_FREE:
        _enable(env, st, st["pop"], False, "the guard lifted 8 mm"); st["pop"] = None
    elif st["pop"]:                                                        # it has sprung up: pushed down again it meets the latches' springs, and clicks
        st["popped"] = st["popped"] or (g["up"] >= 800 * POP and min(down) < 1000 * LATCH_FREE); stiff = st["popped"] and g["up"] < 800 * POP; was = st["stiff"]
        if stiff != st["stiff"]:
            k = sp["guard"]["press_N"] / POP if stiff else POP_K; d = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(st["pop"]), "transZ"); st["stiff"] = stiff
            d.GetStiffnessAttr().Set(float(k)); d.GetTargetPositionAttr().Set(float(POP + GUARD_MASS * 9.81 / k))
        if stiff and was and min(down) < 1000 * LATCH_FREE and g["up"] <= 1000 * CLICK_UP and g["tilt"] < 0.6:
            _click_guard(env, st, s, g, st["pop"], "the guard pushed home again")
    elif not st["lock"] and not st["pop"]:
        on = _near_home(g, 1000 * POP); was = st["gpress"]                 # no click in the row the spring comes on: a part that fell home is pushed up again first
        if on != st["gpress"]:
            st["gpress"] = on; _enable(env, st, GPRESS_J, on, "the guard on its latches" if on else "off its latches")
        if on and was and g["up"] <= 1000 * CLICK_UP and g["tilt"] < 0.6:
            _click_guard(env, st, s, g, GPRESS_J, "the guard pushed home")
    return g


def _median3(st, key, value):
    samples = st.setdefault(key, [0., 0., 0.])
    samples[:] = [samples[1], samples[2], value]
    return sorted(samples)[1]


def _update_drive(env, st, sp):
    # contact_tick vectors are the signed push on the alphabetically first body,
    # summed over the eight physics steps of this trace interval.
    pair = env.contact_tick.get("socket|spindle")
    force = 0.0
    if pair:
        dx, dy = _rot(sp["vacuum"]["yaw_deg"], 1., 0.)
        force = max(0., -(dx * pair["net"][0] + dy * pair["net"][1]) / 8.)
    spindle = env.part_state("spindle")
    R = _R(spindle["quat_wxyz"])
    v = sp["vacuum"]
    if not st["hair_on"] and not st.get("indexed"):
        roll = _R(env.part_state("roller")["quat_wxyz"])
        relative = _wrap(roll_deg(roll.T @ R) - v["drive_deg"])
        target = sp["hair"]["slip_deg"]
        if abs(_wrap(relative - target)) < .3:
            spindle_joint = UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(SPINDLE_J))
            spindle_joint.GetLowerLimitAttr().Set(target)
            spindle_joint.GetUpperLimitAttr().Set(target)
            st["indexed"] = True
    # At the straight section of the socket, does the shank fit between all four flats?
    yaw = math.radians(v["yaw_deg"])
    phi = math.radians(v["drive_deg"])
    transverse = np.array([[-math.sin(yaw), math.cos(yaw), 0.], [0., 0., 1.]])
    flats = np.array([[math.cos(phi), math.sin(phi)], [-math.sin(phi), math.cos(phi)]]) @ transverse
    centre = np.array([*v["center_xy"], v["axis_z"]])
    tip = np.array(spindle["pos"]) + (SQ[0] + .001 - SQ[1]) * R[:, 0]
    half = SQ[2] * np.sum(np.abs(flats @ R[:, 1:]), axis=1)
    misaligned = np.any(np.abs(flats @ (tip - centre)) + half > DRV_H)
    load = _median3(st, "socket_load", force if misaligned else 0.)
    if load > SOCKET_LIMIT and st["socket_intact"]:
        st["socket_intact"] = False
        env.event("socket_rounded", axial_N=round(load, 2))
    engagement = DRV_FACE - in_frame(v["center_xy"], v["yaw_deg"], tip)[0]
    engaged = not st["hair_on"] and engagement > .001 and np.linalg.norm(flats @ (tip - centre)) < DRV_H
    if engaged != st.get("drag", False):
        _enable(env, st, DRAG_J, engaged, "square in socket" if engaged else "square clear")
        st["drag"] = engaged
    return load


def _update_wheel(env, st, sp):
    s = env.part_state("wheel"); g = seat_geom(sp, "wheel", s)
    snapped = bool(st["snap"])
    # Project the net normal impulses on the wheel, with both jaws included.
    press = 0.0
    for key, pair in env.contact_tick.items():
        names = key.split("|")
        if "wheel" in names and any(n.startswith(("robot:", "tool:")) for n in names):
            sign = 1.0 if names[0] == "wheel" else -1.0
            press -= sign * pair["net"][2] / 8.0
    # The returning unit is at its socket when its centre overlies the opening
    # and its lowest edge reaches the rim (including the collider skin).
    x, y = in_frame(sp["wheel"]["center_xy"], sp["vacuum"]["yaw_deg"], s["pos"])
    R = _R(s["quat_wxyz"])
    low = s["pos"][2] - abs(R[2, 0]) * WU[0] / 2 - abs(R[2, 1]) * WU[1] / 2 - max(0., R[2, 2]) * WU[2]
    pressing = (abs(x) <= WU[0] / 2 + WGAP and abs(y) <= WU[1] / 2 + WGAP
                and low <= ZS + .0003)
    push = _median3(st, "wheel_load", max(0., press) if pressing else 0.)
    at_risk = snapped or (pressing and push > PRESS_LIMIT)
    st["pull_tilt"] = g["tilt"] if snapped else 0.0
    st["press_tilt"] = g["tilt"] if pressing and push > PRESS_LIMIT else 0.0
    st["wheel_push"] = push
    if at_risk and g["tilt"] > HOOK_TILT and st["hooks_intact"]:
        st["hooks_intact"] = False
        env.event("wheel_hook_broken", tilt_deg=round(g["tilt"], 3), push_N=round(push, 2))
    if st["snap"]:
        if g["up"] >= 1000 * SNAP_TRAVEL:
            _enable(env, st, st["snap"], False, "pulled out of its snap"); st["snap"] = None
            env.event("wheel_unsnapped", label="the wheel's snap lets go")
    else:
        on = _near_home(g, 1000 * WPRESS_UP) and st["wheel_out"]; was = st["wpress"]     # as for the guard
        if on != st["wpress"]:
            st["wpress"] = on; _enable(env, st, WPRESS_J, on, "the wheel on its snap" if on else "off its snap")
        if on and was and g["up"] <= 1000 * CLICK_UP and g["tilt"] < 1.5:
            why = "the wheel pushed home"; st["n"] += 1; st["snap"] = f"{SNAP_J}_{st['n']}"; st["wpress"] = False; _enable(env, st, WPRESS_J, False, why)
            _wheel_snap(env.stage, st["snap"], s["pos"], s["quat_wxyz"], sp["wheel"]["pull_N"]); _made(env, st, st["snap"], why)
            env.event("wheel_clicked", up_mm=round(g["up"], 2), label="the wheel clicks in")
        if not st["wheel_out"] and g["up"] > 1000 * WU[2]:
            st["wheel_out"] = True; env.event("wheel_out", label="the wheel is out of its socket")
    return g


def _update_hair(env, st, sp):
    a, b = env.part_state("roller"), env.part_state("hair"); along = float((_R(a["quat_wxyz"]).T @ (np.asarray(b["pos"], float) - np.asarray(a["pos"], float)))[0])
    sides = getattr(env, "_hair_push", [0.0, 0.0]); env._hair_push = [0.0, 0.0]                              # impulses over the row's 1/30 s
    push = 2 * 30.0 * min(abs(v) for v in sides) if sides[0] * sides[1] > 0 else 0.0; st["hair_N"] = push; st["hair_side_N"] = [30.0 * v for v in sides]
    if not st["hair_loose"] and push >= sp["hair"]["grip_N"]:
        st["hair_loose"] = True; why = f"pushed {push:.1f} N along the shaft, on both sides"; _enable(env, st, HAIR_J, False, why); _enable(env, st, SLIDE_J, True, why)
        env.event("hair_loose", push_N=round(push, 1), label="the hair ring comes loose on the shaft")
    if st["hair_on"] and along > SHAFT[1] + HAIR_W / 2 - 0.0005:
        # The twisted shaft unloads when the ring clears it. The socket stays fixed.
        spindle = UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(SPINDLE_J))
        target = sp["hair"]["slip_deg"]
        spindle.GetLowerLimitAttr().Set(min(0., target))
        spindle.GetUpperLimitAttr().Set(max(0., target))
        UsdPhysics.DriveAPI(spindle.GetPrim(), "angular").GetTargetPositionAttr().Set(target)
        st["hair_on"] = False; _enable(env, st, SLIDE_J, False, "the hair ring past the shaft's end"); env.event("hair_off", label="the hair ring is off the shaft")
    return 1000 * (along - HAIR_X)


def extra_state(env):
    """30 Hz: latch_mm (each button down), guard_latched, guard_opened (it was let go once), guard_seat / wheel_seat (off, up,
    tilt, yaw), wheel_latched, wheel_out (latched: it was out of its socket once), roller_seat (roller_geom), hair_mm (the ring
    along the shaft from its place), hair_push_N (twice the weaker
    side's push), hair_side_N, hair_loose, hair_on, bristle_Ns (the robot's push on the bristles since the last row), wrist_N (the net
    force at the wrist, mean over the row). The declared
    mechanisms are switched here."""
    st, sp = _st(env), env.spec
    down = [1000 * (sp["latches"]["button_top_z"] - float(env.part_state(k)["pos"][2])) for k in ("latch_a", "latch_b")]
    g, w, h = _update_guard(env, st, sp, down), _update_wheel(env, st, sp), _update_hair(env, st, sp); rd = lambda d: {k: round(float(x), 3) for k, x in d.items()}   # noqa: E731
    br = getattr(env, "_bristle", 0.0); env._bristle = 0.0
    return {"socket_misaligned_N": round(float(_update_drive(env, st, sp)), 4),
            "socket_intact": st["socket_intact"], "hooks_intact": st["hooks_intact"],
            "pull_tilt_deg": round(st["pull_tilt"], 4), "press_tilt_deg": round(st["press_tilt"], 4),
            "wheel_push_N": round(st["wheel_push"], 4), "wrist_N": round(float(np.linalg.norm(env.wrist_wrench()[0])), 3), "latch_mm": [round(v, 3) for v in down], "guard_latched": bool(st["lock"]), "guard_opened": st["opened"], "guard_seat": rd(g), "wheel_seat": rd(w),
            "wheel_latched": bool(st["snap"]), "wheel_out": st["wheel_out"], "roller_seat": rd(roller_geom(sp, env.part_state("roller"), env.part_state("spindle"))),
            "hair_mm": round(h, 3), "hair_push_N": round(st["hair_N"], 2), "hair_side_N": [round(v, 2) for v in st["hair_side_N"]], "hair_loose": st["hair_loose"], "hair_on": st["hair_on"], "bristle_Ns": round(br, 5)}


def audit_extra(env):
    return {"declared_joint_changes": _st(env)["changes"], "note": "The mechanisms are switched from measured states only. No pose writes to parts."}


def hud(env):
    st = getattr(env, "_vac", None)
    if st is None:
        return ""
    return f"Measured: guard {'held' if st['lock'] else 'free'} · wheel {'held' if st['snap'] else 'free'} · hair ring {'on' if st['hair_on'] else 'off'}"


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def privileged_observation(env):
    sp, st = env.spec, _st(env); v = sp["vacuum"]; o = {}
    for k in PARTS:
        if k == "spindle":
            continue
        s = env.part_state(k); R = _R(s["quat_wxyz"])
        o[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(math.degrees(math.atan2(R[1, 0], R[0, 0])), 3), "tilt_deg": round(_tilt(R), 3)}
    o["guard"].update(size_m=[*GUARD, GUARD_T], rib_m=list(RIB), slots={"y_m": [LATCH_Y, -LATCH_Y], "size_m": list(SLOT), "top_m": BOSS[2]}, mass_kg=GUARD_MASS,
                      note="pos = the middle of its underside; the rib stands along its x on its middle; the latches are at the bottom of the two slots; how hard they push is not reported")
    for k in ("latch_a", "latch_b"):
        o[k].update(size_m=list(BUTTON), note="pos = the middle of its top; it goes straight down against a spring")
    R = _R(o["roller"]["quat_wxyz"])
    o["roller"].update(roll_deg=round(roll_deg(R), 2), length_m=0.170, square_end={"x_m": list(SQ[:2]), "side_m": 2 * SQ[2]}, neck={"x_m": list(NECK[:2]), "diameter_m": 2 * NECK[2]},
                       collars=[{"x_m": list(c[:2]), "diameter_m": 2 * c[2]} for c in (COL_A, COL_B)], bristles={"x_m": list(BRISTLE[:2]), "diameter_m": 2 * BRISTLE[2]},
                       shaft_end={"x_m": list(SHAFT[:2]), "diameter_m": 2 * SHAFT[2]}, mass_kg=ROLLER_MASS, tilt_deg=round(math.degrees(math.asin(max(-1.0, min(1.0, float(R[2, 0]))))), 3),
                       note="pos = on its axis, x along it, from the square end (-) to the bare shaft end (+); roll_deg = its turn about the axis; tilt_deg = its + end up")
    o["hair"].update(width_m=HAIR_W, diameter_m=2 * HAIR_RO, note="a tight ring on the roller's shaft end; pos = its middle; pushed on one side of the shaft only it cants and jams; how tight it is is not reported")
    o["wheel"].update(size_m=list(WU), bridge={"size_xy_m": list(BRIDGE[:2]), "top_below_m": BRIDGE[2], "underside_below_m": BRIDGE[3]}, pockets={"x_m": BRIDGE[0], "y_from_to_m": [BRIDGE[1] / 2, POCKET_Y], "floor_below_m": WPLATE},
                      mass_kg=WHEEL_MASS, note="pos = the middle of its top; the axle bridge between its two pockets is open underneath; how hard it snaps is not reported")
    o["pebble"].update(size_m=[0.009, 0.008, 0.007], note="pos = the middle of its underside")
    fx = {"vacuum": {**{k: val for k, val in v.items() if k != "drive_deg"}, "diameter_m": 2 * BODY_R, "bed": {"x_m": list(BED[:2]), "y_m": list(BED[2:4]), "depth_m": BED[4]}, "drive": {"mouth_x_m": DRV_FACE, "floor_x_m": DRV_BACK, "socket_side_m": 2 * DRV_H},
                     "cradle": {"x_m": list(CRADLE[:2]), "slot_m": 2 * CRADLE[2]}, "note": "fixed; local x along the brush; fixed square socket; sense alignment by axial load and travel"},
          "wheel_socket": {"center_xy": sp["wheel"]["center_xy"], "size_m": [WU[0] + 2 * WGAP, WU[1] + 2 * WGAP], "floor_z": round(ZS - WU[2], 5)}, "well": sp["well"],
          "roller_stand": {**sp["stand"], "v_blocks_x_m": [list(VA), list(VB)], "cheeks": {"x_m": list(CHEEK[:2]), "inner_width_m": 2 * CHEEK[2]}, "note": "local x like the roller's; axis_z = the roller's axis when it lies in the V-blocks"},
          "bin": sp["bin"], "mat": sp["mat"], "state": {"guard_latched": bool(st["lock"]), "wheel_latched": bool(st["snap"]), "hair_on_shaft": st["hair_on"]},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": o, "fixtures": fx}


def CAMERAS(spec):
    """The room's fixed cameras (640 x 480, RGB + depth) over the table; they do not follow the seed. The wrist camera on the
    hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "vacuum_top": ((0.56, 0.06, BT + 0.62), (0.515, 0.12, ZS), 30.0),
        "vacuum_side": ((0.84, 0.22, BT + 0.36), (0.51, 0.11, ZS - 0.02), 34.0),     # low, into the bed toward the drive
        "stand": ((0.60, -0.42, BT + 0.30), (0.45, -0.14, BT + 0.05), 30.0),
        "bin_and_mat": ((0.52, -0.20, BT + 0.60), (0.48, -0.24, BT), 22.0),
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
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]
