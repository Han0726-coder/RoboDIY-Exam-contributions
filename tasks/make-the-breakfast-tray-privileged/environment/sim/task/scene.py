"""Scene module of the RoboDIY Exam task make-the-breakfast-tray.

Make the breakfast tray ready: seven small jobs at one kitchen counter. Every station is the mechanism of an earlier
kitchen task, on one counter (top z = 0.80, robot base on a riser plate at z = 0.812; metres, Z up):
  * a teapot (static, its opening 70 mm across, its rim 175 mm up) closed by a flat porcelain lid without a knob (92 mm
    across, wider than the fingers open), stuck by steam (hidden); in it, on the bottom, a tea infuser with a small wire
    loop, stuck by the wet leaves (hidden); beside it a cork rest for the lid and a drip bowl for the infuser;
  * a toaster (static) with a slice of toast 50 mm down in its slot, held by the guard wires (hidden);
  * an open egg box: six wet eggs 8 mm apart, one of them brown, whose shell cracks when squeezed too hard (hidden);
  * a juice bottle (static, in a holder) with a crimped crown cap (pull-off force hidden), and a bin for the cap;
  * a glass carafe full of water (free, 2 kg) with a teaspoon in it, leaning some way;
  * a wooden tray (static) with a plate, an egg cup and a cup place.
Everything a part or a tool can touch is a real PhysX collider; the kitchen around, the tea and the water are visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/), each between the world and one part, each only a hold that
breaks at its hidden force (the force alone decides: PhysX compares breakTorque with a torque about the world's origin, so
it is set out of reach) and is never changed at run time:
  LidSteam    fixed joint, breaks at the steam's stick;
  Leaves      fixed joint, breaks at the leaves' stick;
  GuardWires  fixed joint, breaks at the wires' hold;
  Crimp       D6 joint: rotations locked, z limited to 10 mm down (only a pull up loads it), breaks at the pull-off force.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "make-the-breakfast-tray"
TITLE = "Breakfast tray: toast, tea, egg and juice"
GOAL = ("Make the breakfast tray ready: take the infuser out of the teapot and put the lid back on, put the toast on the plate, "
        "the brown egg in the egg cup and the teaspoon on the tray, and open the juice bottle, its cap in the bin.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 210000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · steam, leaves, guard wires, crimp = declared joints (holds hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 6 prints). Hidden: four holding forces, the egg shell's strength."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.02, -0.92, 1.66), (0.34, 0.06, 0.88), 27.0)
PIP_OFF = (0.12, -0.14, 0.08)
PIP_FOCAL = 40.0
PP = ROOT + "/Parts/"
PARTS = {k: PP + n for k, n in (("lid", "Lid"), ("infuser", "Infuser"), ("slice", "Slice"), ("egg", "Egg"), ("cap", "Cap"),
                                ("spoon", "Spoon"), ("carafe", "Carafe"))}
SEALABLE = {k: k == "lid" for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STEAM_J, LEAVES_J, WIRES_J, CRIMP_J = (ROOT + "/Mech/" + n for n in ("LidSteam", "Leaves", "GuardWires", "Crimp"))
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.80
# ---- the teapot, its lid and the infuser
POT_T = 0.004                                 # the porcelain
POT_R, POT_WALL_H, POT_FLOOR = 0.075, 0.130, 0.006   # the body: outer radius, the straight wall up to, its bottom
NECK_R, NECK_Z0, RIM_Z = 0.035, 0.162, 0.175  # the neck: inner radius, from (the shoulder's end) up to the rim
LID_R, LID_RIM_T = 0.046, 0.0025              # the lid: radius, its rim's thickness (the underside is flat)
PATCH_R, LID_TOP = 0.022, 0.0115              # the flat patch in its middle (where a knob would be): radius, its top
LID_MASS, LID_MU, LID_COM = 0.110, 0.35, 0.004
STEAM = (2.5, 4.5)                            # the steam's stick (N; hidden)
BASKET_R, BASKET_H = 0.022, 0.035             # the infuser's basket
LOOP_R, LOOP_W = 0.008, 0.002                 # its loop: the wire's middle radius, the wire's thickness
LOOP_GAP = 0.002                              # the loop's bottom above the basket's top
INF_MASS, INF_MU = 0.050, 0.35
STICK = (1.5, 3.5)                            # the wet leaves' stick (N; hidden)
REST_R, REST_H = 0.055, 0.010                 # the cork rest for the lid
BOWL_R, BOWL_T, BOWL_RIM = 0.052, 0.004, 0.018   # the drip bowl: its floor's radius, thickness, its rim's height
# ---- the toaster
TOASTER = (0.280, 0.170, 0.190)               # x, y, tall
SLOT_L, SLOT_W, SLOT_D = 0.130, 0.026, 0.150  # a slot: long (x), wide (y), deep (its top to the rack)
SLOT_Y = 0.035                                # the slots' middles at y = +-
TOAST = (0.110, 0.012, 0.100)                 # the slice: long (x), thick (y), tall
TOAST_MASS, TOAST_MU = 0.025, 0.6
HOLD = (0.8, 2.0)                             # the guard wires' hold (N; hidden)
# ---- the egg box
PITCH, ROWS, COLS = 0.052, 2, 3               # the cups: rows along x, columns along y
BOX = (2 * 0.052 + 0.014, 3 * 0.052 + 0.014, 0.035)
HOLE = 0.036                                  # the square openings round the eggs in the box's top plate
SEAT_R, SEAT_Z = 0.009, 0.025                 # each egg's seat: radius, top above the counter
EGG_A, EGG_C = 0.022, 0.0285                  # an egg: half its width across flats at its middle, half its height
EGG_MASS, EGG_MU, EGG_COM_Z = 0.050, 0.15, 0.025
POST_H, POST_R, EDGE_R = 0.040, (0.012, 0.008), 0.006   # the posts between the cups: height above the box; radii
CRACK = (19.0, 28.0)                          # the shell cracks above this (N, all robot/tool contacts on it; hidden)
CUP_RO = 0.026                                # the egg cup: outer radius
SOCKET = ((0.0075, 0.0), (0.0171, 0.00835), (0.0194, 0.014))   # its socket: (inner radius, height above the seat), 1 mm
                                              # outside an egg's lower part all round
# ---- the bottle
BODY_R, BODY_H = 0.030, 0.150                 # body radius, its top (the shoulder's start)
BNECK_R, BNECK_Z0 = 0.0125, 0.195             # the neck: radius, from this height (the shoulder's end)
MOUTH_Z = 0.230                               # the glass's top
BEAD_R, BEAD_H = 0.0135, 0.005                # the mouth's bead
CAP_R, CAP_T = 0.0160, 0.0010                 # the cap: top disc radius and thickness
SKIRT_IN, SKIRT_OUT, SKIRT_H = 0.0140, 0.0156, 0.0055   # the skirt (from the cap's top down)
FLARE_R, FLARE_H, FLARE_COL_UP = 0.0163, 0.0010, 0.0015  # the flare at its lower edge; its collider reaches 1.5 mm higher
CAP_MASS, CAP_MU = 0.012, 0.15
PULL_N = (40.0, 60.0)                         # the crimp lets go of a pull up above this (hidden)
COLLAR_R, COLLAR_GAP, COLLAR_H = 0.020, 0.006, 0.004   # the neck's collar: radius, below the flare's bottom, height
HOLDER_R, HOLDER_H = 0.040, 0.060             # the bottle holder (a cup round the bottle's foot)
BIN = (0.110, 0.110, 0.003, 0.060)            # the bin: outside x, y; floor; walls' height above the floor
# ---- the carafe and the spoon
GLASS_T = 0.003
CBODY_R, CBODY_H = 0.055, 0.150               # outside radius; the body's straight wall up to here
FLOOR_T = 0.006
CNECK_R, CNECK_Z0, CMOUTH_Z = 0.023, 0.200, 0.250   # the neck: outside radius, from this height to the mouth
LIP_R, LIP_H = 0.0265, 0.005
CARAFE_MASS, WATER_Z = 2.0, 0.185             # glass and water; the water's surface (visual)
TILT_SPILL = 10.0                             # tipped beyond this: spilled
SPOON_MASS, SPOON_MU = 0.025, 0.3
BOWL_A, BOWL_B, BOWL_D = 0.021, 0.014, 0.007  # the spoon's bowl: half length, half width, depth
HANDLE_END, HANDLE_T = 0.119, 0.0025          # the handle's end (from the bowl's centre), its thickness
LEAN_DEG = 45.0                               # its start: leaning at about this pitch (it settles)
# ---- the tray (all relative to its middle)
TRAY = (0.300, 0.440, 0.012)                  # x, y, its floor above the counter
TRAY_RIM, TRAY_RIM_H = 0.010, 0.024           # its rim: width, top above the counter
PLATE_DXY, EGGCUP_DXY, PLACE_DXY = (-0.010, -0.100), (-0.095, 0.120), (0.045, 0.145)
PLATE_R, PLATE_RIM, PLATE_T = 0.095, 0.014, 0.005   # the plate: its floor's radius, its rim's top, its floor's top
PLACE_R = 0.042                               # the cup place: a cork disc let into the tray


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    at = lambda x, y, sx, sy: (x + j(sx), y + j(sy))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    px, py = at(0.48, 0.40, 0.010, 0.010)                       # the teapot
    ix, iy = j(0.006), j(0.006)                                 # the infuser off its axis
    yaw = float(rng.uniform(0.0, 180.0))                        # the loop's turn (its plane's normal, world)
    rx, ry = at(0.275, 0.235, 0.008, 0.008)                     # the cork rest
    wx, wy = at(0.630, 0.245, 0.010, 0.010)                     # the drip bowl
    tx, ty = at(0.03, 0.60, 0.010, 0.010)                       # the toaster
    sx = j(0.008)                                               # the slice along its slot
    bx, by = at(0.47, 0.165, 0.008, 0.008)                      # the egg box
    k = int(rng.integers(0, ROWS * COLS))                       # which egg is brown
    ox, oy = at(0.715, -0.10, 0.008, 0.010)                     # the bottle
    nx, ny = at(0.690, 0.105, 0.008, 0.008)                     # the bin
    cx, cy = at(0.24, 0.43, 0.008, 0.010)                       # the carafe
    ux, uy = at(0.48, -0.19, 0.008, 0.008)                      # the tray
    steam, stick, hold = (float(rng.uniform(*v)) for v in (STEAM, STICK, HOLD))            # hidden
    crack, pull, lean = float(rng.uniform(*CRACK)), float(rng.uniform(*PULL_N)), float(rng.uniform(0.0, 360.0))
    top = BT + TOASTER[2]; rack = top - SLOT_D; btop = BT + BOX[2]; tf = BT + TRAY[2]
    cups = [[bx + (r - (ROWS - 1) / 2) * PITCH, by + (c - (COLS - 1) / 2) * PITCH] for r in range(ROWS) for c in range(COLS)]
    posts = [[bx, by + (c - 1) * PITCH, POST_R[0]] for c in (0.5, 1.5)]                       # between four cups
    posts += [[bx, by + s_ * (1.5 * PITCH), EDGE_R] for s_ in (-1, 1)]                       # along the side walls
    posts += [[bx + s_ * PITCH, by + (c - 1) * PITCH, EDGE_R] for s_ in (-1, 1) for c in (0.5, 1.5)]   # front, back
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + CMOUTH_Z + 0.06, 5),
        "teapot": {"center_xy": r5([px, py]), "rim_z": round(BT + RIM_Z, 5), "floor_z": round(BT + POT_FLOOR, 5)},
        "lid": {"pos": r5([px, py, BT + RIM_Z]), "stick_N": round(steam, 3)},
        "infuser": {"pos": r5([px + ix, py + iy, BT + POT_FLOOR]), "yaw_deg": round(yaw, 3), "stick_N": round(stick, 3)},
        "rest": {"center_xy": r5([rx, ry]), "r": REST_R, "top_z": round(BT + REST_H, 5)},
        "bowl": {"center_xy": r5([wx, wy]), "r": BOWL_R, "top_z": round(BT + BOWL_T, 5)},
        "toaster": {"center_xy": r5([tx, ty]), "top_z": round(top, 5), "rack_z": round(rack, 5),
                    "slots_y": r5([ty - SLOT_Y, ty + SLOT_Y])},
        "slice": {"pos": r5([tx + sx, ty - SLOT_Y, rack]), "hold_N": round(hold, 3)},
        "box": {"center_xy": r5([bx, by]), "top_z": round(btop, 5), "cups_xy": [r5(c) for c in cups], "seat_z": round(BT + SEAT_Z, 5),
                "posts_xyr": [r5(p) for p in posts], "post_top_z": round(btop + POST_H, 5)},
        "egg": {"index": k, "xy": r5(cups[k]), "bottom_z": round(BT + SEAT_Z, 5), "crack_N": round(crack, 3)},
        "bottle": {"center_xy": r5([ox, oy]), "mouth_z": round(BT + MOUTH_Z, 5)},
        "cap": {"pull_N": round(pull, 3)},
        "bin": {"center_xy": r5([nx, ny]), "floor_z": round(BT + BIN[2], 5)},
        "carafe": {"center_xy": r5([cx, cy]), "floor_z": round(BT + FLOOR_T, 5), "neck_z0": round(BT + CNECK_Z0, 5), "mouth_z": round(BT + CMOUTH_Z, 5)},
        "spoon": {"lean_deg": round(lean, 3)},
        "tray": {"center_xy": r5([ux, uy]), "floor_z": round(tf, 5)},
        "plate": {"center_xy": r5([ux + PLATE_DXY[0], uy + PLATE_DXY[1]]), "top_z": round(tf + PLATE_T, 5)},
        "eggcup": {"center_xy": r5([ux + EGGCUP_DXY[0], uy + EGGCUP_DXY[1]]), "seat_z": round(tf + SEAT_Z, 5)},
        "place": {"center_xy": r5([ux + PLACE_DXY[0], uy + PLACE_DXY[1]])},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.stick_N (how hard the steam holds the lid on the teapot)", "infuser.stick_N (how hard the wet leaves stick the infuser)",
                   "slice.hold_N (how hard the guard wires hold the slice)", "egg.crack_N (the squeeze that cracks the brown egg)",
                   "cap.pull_N (the pull that the crimp lets go of)"],
    }


def workspace(spec):
    return {"x": [-0.45, 1.05], "y": [-0.80, 0.85], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen round the counter, out of the arm's reach: tiled floor, walls, a splashback, wall cabinets, a
    window, a fridge, a kettle and a fruit bowl."""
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
    A.prism(P + "/Kettle", (0.95, 0.66, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.93, 0.36, BT + 0.04), 0.10, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.12)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.93 + dx, 0.36 + dy, BT + 0.09), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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


def loop_pieces(n=12):
    """The loop's pieces in the infuser's frame (origin at the basket's bottom middle, z up): n straight pieces of wire
    (2 x 2 mm) round a circle of radius 8 mm in the x = 0 plane (so the loop's opening faces along x), its middle at
    the basket's top + 2 mm + 8 mm."""
    zc = BASKET_H + LOOP_GAP + LOOP_R; h = LOOP_W / 2; out = []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        pts = []
        for a in (a0, a1):
            for dr in (-h, h):
                y, z = (LOOP_R + dr) * math.cos(a), zc + (LOOP_R + dr) * math.sin(a)
                for x in (-h, h):
                    pts.append([x, y, z])
        out.append(pts)
    return out


def add_teapot(A, spec):
    """The teapot (static), the cork rest and the drip bowl (static), the lid and the infuser (rigid bodies)."""
    cx, cy = spec["teapot"]["center_xy"]; P = ROOT + "/Teapot"
    A.xform(P, (cx, cy, BT), 0.0)
    china = A.mat("TeapotChina", (.93, .92, .88), .22); blue = A.mat("TeapotBlue", (.18, .30, .58), .3)
    inside = A.mat("TeapotInside", (.86, .84, .78), .3); tea = A.mat("TeaDark", (.20, .10, .03), .1)
    pm = A.pmat("teapot_china", .45, .4)
    ri = POT_R - POT_T; ni, no = NECK_R, NECK_R + POT_T
    shoulder = [(ri + (ni - ri) * u, POT_R + (no - POT_R) * u, POT_WALL_H + (NECK_Z0 - POT_WALL_H) * u) for u in (0, .25, .5, .75, 1)]
    _hull(A, P + "/FloorCol", _prism(_poly(POT_R, 32), 0.0, POT_FLOOR), pm=pm)
    _shell(A, P + "/WallCol", [(ri, POT_R, POT_FLOOR), (ri, POT_R, POT_WALL_H)], 32, pm=pm)
    _shell(A, P + "/ShoulderCol", shoulder, 32, pm=pm)
    _shell(A, P + "/NeckCol", [(ni, no, NECK_Z0), (ni, no, RIM_Z)], 24, pm=pm)
    _hull(A, P + "/Floor", _prism(_poly(POT_R, 64), 0.0, POT_FLOOR), inside)
    _shell(A, P + "/Wall", [(ri, POT_R, POT_FLOOR), (ri, POT_R, POT_WALL_H)], 64, look=china)
    _shell(A, P + "/Shoulder", shoulder, 64, look=china)
    _shell(A, P + "/Neck", [(ni, no, NECK_Z0), (ni, no, RIM_Z - 0.003)], 48, look=china)
    _shell(A, P + "/Rim", [(ni, no, RIM_Z - 0.003), (ni, no, RIM_Z)], 48, look=blue)
    _shell(A, P + "/Band", [(POT_R - 0.0005, POT_R + 0.0006, 0.080), (POT_R - 0.0005, POT_R + 0.0006, 0.092)], 64, look=blue)
    A.prism(P + "/Tea", (0.0, 0.0, POT_FLOOR + 0.006), ri - 0.001, 0.010, tea, 48)
    # the spout toward the counter's back, the handle toward the robot: chains of convex pieces, seen as they collide
    ring = lambda c, r: [[c[0] + r * u, c[1] + r * v, c[2] + r * w] for u, v, w in                     # noqa: E731
                         ((math.cos(a) * math.cos(b), math.sin(a) * math.cos(b), math.sin(b)) for a in np.arange(10) * math.pi / 5 for b in (-0.9, 0.0, 0.9))]
    spout = [((d * 0.6, d * 0.8, z), r) for d, z, r in ((0.068, 0.060, 0.016), (0.096, 0.076, 0.012), (0.114, 0.110, 0.009), (0.130, 0.150, 0.007))]
    bow = [((-d * 0.7071, -d * 0.7071, z), 0.006) for d, z in ((0.072, 0.120), (0.096, 0.122), (0.112, 0.108), (0.115, 0.086), (0.106, 0.062), (0.088, 0.046), (0.072, 0.042))]
    for n, chain in (("Spout", spout), ("Handle", bow)):
        for k, ((c0, r0), (c1, r1)) in enumerate(zip(chain[:-1], chain[1:])):
            A.make_collider(A.hull(P + f"/{n}{k}", ring(c0, r0) + ring(c1, r1), china), pm, .0003)
    # the cork rest
    x, y = spec["rest"]["center_xy"]; cork = A.mat("Cork", (.72, .55, .36), .9)
    _solid(A, ROOT + "/Rest/Disc", _prism(_poly(REST_R, 48), BT, BT + REST_H, x, y), cork, A.pmat("cork", .6, .55))
    # the drip bowl
    x, y = spec["bowl"]["center_xy"]; Q = ROOT + "/Bowl"; A.xform(Q, (x, y, BT), 0.0)
    prof = [(BOWL_R - 0.004, BOWL_R, BOWL_T), (BOWL_R + 0.006, BOWL_R + 0.010, BOWL_RIM)]
    _hull(A, Q + "/FloorCol", _prism(_poly(BOWL_R, 32), 0.0, BOWL_T), pm=pm); _shell(A, Q + "/RimCol", prof, 32, pm=pm)
    _hull(A, Q + "/Floor", _prism(_poly(BOWL_R, 48), 0.0, BOWL_T), blue); _shell(A, Q + "/Rim", prof, 48, look=blue)
    # the lid: one convex piece, its frame at its underside's middle
    prim, L = _part(A, "lid", spec["lid"]["pos"], 0.0, LID_MASS, (0, 0, LID_COM), (LID_MASS * LID_R ** 2 / 4,) * 2 + (LID_MASS * LID_R ** 2 / 2,))
    pts = lambda n: _prism(_poly(LID_R, n), 0.0, LID_RIM_T) + [[u, v, LID_TOP] for u, v in _poly(PATCH_R, max(24, n * 3 // 4))]   # noqa: E731
    _hull(A, L + "/Col", pts(64), pm=A.pmat("lid_china", LID_MU, LID_MU - 0.05), offset=0.0002)
    _hull(A, L + "/Body", pts(96), china)
    _shell(A, L + "/Bead", [(LID_R - 0.004, LID_R + 0.0002, 0.0005), (LID_R - 0.004, LID_R + 0.0002, LID_RIM_T + 0.0004)], 64, look=blue)
    _hull(A, L + "/KnobStub", _prism(_poly(0.006, 20), LID_TOP - 0.0002, LID_TOP + 0.0002), A.mat("KnobStub", (.55, .50, .44), .8))
    _damp(prim, 0.5)
    # the infuser: its frame at its basket's bottom middle, turned so that its loop's opening faces its x
    f = spec["infuser"]
    prim, I = _part(A, "infuser", f["pos"], float(f["yaw_deg"]), INF_MASS, (0, 0, 0.016), (1.4e-5, 1.4e-5, 1.2e-5))
    steel = A.mat("InfuserSteel", (.80, .81, .83), .2, .95); mesh = A.mat("InfuserMesh", (.55, .56, .58), .45, .8)
    pm_i = A.pmat("infuser_steel", INF_MU, INF_MU - 0.05)
    _hull(A, I + "/BasketCol", _prism(_poly(BASKET_R, 24), 0.0, BASKET_H), pm=pm_i)
    _hull(A, I + "/StemCol", _prism(_poly(0.0025, 8), BASKET_H - 0.0005, BASKET_H + LOOP_GAP + 0.0005), pm=pm_i)
    A.prism(I + "/Basket", (0.0, 0.0, BASKET_H / 2), BASKET_R - 0.0004, BASKET_H - 0.002, mesh, 48)
    A.prism(I + "/Base", (0.0, 0.0, 0.0008), BASKET_R, 0.0016, steel, 48)
    A.prism(I + "/Brim", (0.0, 0.0, BASKET_H - 0.0012), BASKET_R + 0.0008, 0.0024, steel, 48)
    A.prism(I + "/Stem", (0.0, 0.0, BASKET_H + LOOP_GAP / 2), 0.0025, LOOP_GAP + 0.001, steel, 12)
    for k, p in enumerate(loop_pieces()):
        _hull(A, I + f"/LoopCol{k:02d}", p, pm=pm_i); _hull(A, I + f"/Loop{k:02d}", p, steel)
    _damp(prim, 0.8, 0.3)


def add_toaster(A, spec):
    """The toaster (static: its top round the slots, the slots' walls, racks and body) and the slice (a rigid body, its
    frame at its bottom's middle)."""
    tx, ty = spec["toaster"]["center_xy"]; P = ROOT + "/Toaster"; A.xform(P, (tx, ty, BT), 0.0)
    shell = A.mat("ToasterCream", (.90, .86, .74), .35, .2); chrome = A.mat("ToasterChrome", (.84, .85, .87), .12, 1.0)
    dark = A.mat("SlotDark", (.05, .04, .04), .7); wire = A.mat("GuardWire", (.55, .55, .56), .3, .9)
    pm = A.pmat("toaster", .4, .35)
    X, Y, top = TOASTER; rack = top - SLOT_D; hl, hw = SLOT_L / 2, SLOT_W / 2; e = top - 0.006
    ys = [-SLOT_Y - hw, -SLOT_Y + hw, SLOT_Y - hw, SLOT_Y + hw]
    # the top plate round the two slots, then the body under it: strips along x and blocks at the slots' ends
    strips = [(-X / 2, X / 2, -Y / 2, ys[0]), (-X / 2, X / 2, ys[1], ys[2]), (-X / 2, X / 2, ys[3], Y / 2)]
    ends = [(x0, x1, sy - hw, sy + hw) for sy in (-SLOT_Y, SLOT_Y) for x0, x1 in ((-X / 2, -hl), (hl, X / 2))]
    for k, (x0, x1, y0, y1) in enumerate(strips + ends):
        _solid(A, P + f"/Top{k}", _box((x0, y0, e), (x1, y1, top)), chrome, pm)
        _solid(A, P + f"/Body{k}", _box((x0, y0, 0.0), (x1, y1, e)), shell, pm)
    for i, sy in enumerate((-SLOT_Y, SLOT_Y)):
        _solid(A, P + f"/Rack{i}", _box((-hl, sy - hw, 0.0), (hl, sy + hw, rack)), dark, pm)
        for s in (-1, 1):                                  # dark walls and the guard wires (visual, 0.3 and 1 mm)
            y0, y1 = sorted((sy + s * hw, sy + s * (hw - 0.0003)))
            _hull(A, P + f"/Slot{i}Dark{'NP'[s > 0]}", _box((-hl, y0, rack), (hl, y1, e)), dark)
            for k in range(5):
                y0, y1 = sorted((sy + s * (hw - 0.0013), sy + s * (hw - 0.0003)))
                _hull(A, P + f"/Slot{i}Wire{k}{'NP'[s > 0]}", _box((-hl + 0.012 + 0.026 * k, y0, rack + 0.01), (-hl + 0.014 + 0.026 * k, y1, top - 0.02)), wire)
    A.box(P + "/Lever", (X / 2 + 0.012, 0.0, 0.06), (0.024, 0.030, 0.012), dark, .003)
    A.prism(P + "/Dial", (X / 2 + 0.004, -0.04, 0.06), 0.014, 0.008, chrome, 24)
    prim, T = _part(A, "slice", spec["slice"]["pos"], 0.0, TOAST_MASS, (0, 0, TOAST[2] / 2))
    tl, tw, th = TOAST
    crumb = A.mat("ToastCrumb", (.93, .80, .55), .8); crust = A.mat("ToastCrust", (.55, .33, .12), .8)
    _solid(A, T + "/Crust", _box((-tl / 2, -tw / 2, 0.0), (tl / 2, tw / 2, th)), crust, A.pmat("toast", TOAST_MU, TOAST_MU - 0.05))
    _hull(A, T + "/Crumb", _box((-tl / 2 + 0.004, -tw / 2 - 0.0002, 0.004), (tl / 2 - 0.004, tw / 2 + 0.0002, th - 0.004)), crumb)
    _damp(prim, 0.5)


def egg_points():
    """An egg's hull points (origin = the middle of its underside): a dodecagon in plan with flats facing +-x and +-y
    (43.6 mm across flats at its middle, where it is widest), a band 8 mm tall at its middle, a flat bottom (a hexagon 13 mm
    across) to stand on and a point on top: 55 points, under PhysX's 64-vertex hull limit, so the hull is exact."""
    av = EGG_A / math.cos(math.pi / 12)                               # radius at the corners
    pts = [[0.0065 * math.cos(math.pi * k / 3), 0.0065 * math.sin(math.pi * k / 3), 0.0] for k in range(6)]
    for t in (-45.0, -8.0, 8.0, 45.0):
        r = av * math.cos(math.radians(t)); z = EGG_C * (1 + math.sin(math.radians(t)))
        pts += [[r * math.cos(math.pi / 12 + math.pi * k / 6), r * math.sin(math.pi / 12 + math.pi * k / 6), z] for k in range(12)]
    return pts + [[0.0, 0.0, 2 * EGG_C]]


def _seat(A, P, x, y, z0, pm, mat):
    A.make_collider(A.hull(P, _prism(_poly(SEAT_R, 16), z0, z0 + SEAT_Z, x, y), mat), pm, .0003)


def add_egg_box(A, spec):
    """The open egg box (static: its body, its top plate round the cups, the seats, the posts), five static eggs, the
    brown egg (a free rigid body, its frame at the middle of its underside)."""
    b = spec["box"]; bx, by = b["center_xy"]; X, Y, H = BOX; top = b["top_z"]; P = ROOT + "/Carton"
    card = A.mat("EggBoxCard", (.60, .63, .66), .85); dark = A.mat("CupShadow", (.32, .34, .36), .9)
    white = A.mat("EggWhite", (.95, .93, .88), .35); brown = A.mat("EggBrown", (.70, .36, .16), .35)
    pm = A.pmat("egg_box", .6, .55); pm_egg = A.pmat("egg_shell_wet", EGG_MU, EGG_MU, combine="min")
    x0, y0 = bx - X / 2, by - Y / 2
    A.box(P + "/Body", (bx, by, BT + (H - 0.002) / 2), (X, Y, H - 0.002), card, .003)
    for n, c, sz in (("N", (bx, by - Y / 2 + 0.0015), (X, 0.003)), ("S", (bx, by + Y / 2 - 0.0015), (X, 0.003)),
                     ("W", (bx - X / 2 + 0.0015, by), (0.003, Y)), ("E", (bx + X / 2 - 0.0015, by), (0.003, Y))):
        A.collider_box(P + "/Side" + n, (*c, BT + H / 2 - 0.001), (*sz, H - 0.002), pm, .0003)
    # the top plate round the cups: strips between the square openings
    xs = [x0] + sum([[c[0] - HOLE / 2, c[0] + HOLE / 2] for c in b["cups_xy"][::COLS]], []) + [x0 + X]
    ys = [y0] + sum([[c[1] - HOLE / 2, c[1] + HOLE / 2] for c in b["cups_xy"][:COLS]], []) + [y0 + Y]
    for i in range(len(xs) - 1):
        for k in range(len(ys) - 1):
            if i % 2 == 1 and k % 2 == 1:
                continue                                   # an opening
            c = ((xs[i] + xs[i + 1]) / 2, (ys[k] + ys[k + 1]) / 2, top - 0.001); sz = (xs[i + 1] - xs[i], ys[k + 1] - ys[k], 0.002)
            A.collider_box(P + f"/Top{i}{k}", c, sz, pm, .0003); A.box(P + f"/Top{i}{k}Vis", c, sz, card, .0003)
    for n, (x, y) in enumerate(b["cups_xy"]):
        _seat(A, P + f"/Seat{n}", x, y, BT, pm, dark)
        A.prism(P + f"/Cup{n}", (x, y, top - 0.0005), HOLE / 2 - 0.001, 0.001, dark, 24)
        if n != spec["egg"]["index"]:
            A.make_collider(A.hull(ROOT + f"/Neighbours/E{n}", [[x + p[0], y + p[1], BT + SEAT_Z + p[2]] for p in egg_points()], white), pm_egg, .0003)
    for n, (x, y, r) in enumerate(b["posts_xyr"]):
        r_top = POST_R[1] if r > EDGE_R else EDGE_R
        pts = [[x + u, y + v, top - 0.002] for u, v in _poly(r, 16)] + [[x + u, y + v, top + POST_H] for u, v in _poly(r_top, 16)]
        A.make_collider(A.hull(P + f"/Post{n}", pts, card), pm, .0003)
    # the yolk end low, inertia x3 and some angular damping: solver stability for a 50 g part between two stiff jaws
    prim, E = _part(A, "egg", (*spec["egg"]["xy"], BT + SEAT_Z), 0.0, EGG_MASS, (0, 0, EGG_COM_Z), (3.9e-5, 3.9e-5, 2.9e-5))
    _damp(prim, 2.0)
    A.make_collider(A.hull(E + "/Shell", egg_points(), brown), pm_egg, .0003)
    A.collider_box(E + "/Foot", (0.0, 0.0, 0.0005), (0.009, 0.009, 0.001), pm_egg, .0003)   # a box foot under its flat


def add_bottle(A, spec):
    """The juice bottle in its holder and the bin (static), the crown cap (a rigid body, its frame at its top disc's
    underside, on the glass's top)."""
    bx, by = spec["bottle"]["center_xy"]; P = ROOT + "/Bottle"
    glass = A.mat("BottleGlass", (.80, .36, .06), .08); label = A.mat("BottleLabel", (.95, .90, .75), .6)
    pm = A.pmat("bottle_glass", .4, .35); ring = lambda r0, r1, z0, z1: [(r0, r1, z0), (r0, r1, z1)]   # noqa: E731
    _solid(A, P + "/Body", _prism(_poly(BODY_R, 32), BT, BT + BODY_H, bx, by), glass, pm)
    sh = []
    for k in range(7):
        t = k / 6.0 * math.pi / 2; r = BODY_R + (BNECK_R - BODY_R) * (1 - math.cos(t)); z = BT + BODY_H + (BNECK_Z0 - BODY_H) * math.sin(t)
        sh += [[bx + x, by + y, z] for x, y in _poly(r, 32)]
    _solid(A, P + "/Shoulder", sh, glass, pm)
    _solid(A, P + "/Neck", _prism(_poly(BNECK_R, 32), BT + BNECK_Z0 - 0.002, BT + MOUTH_Z, bx, by), glass, pm)
    _shell(A, P + "/BandCol", ring(BNECK_R - 0.002, BEAD_R, BT + MOUTH_Z - 0.001, BT + MOUTH_Z), 24, pm=pm, cx=bx, cy=by)
    _hull(A, P + "/Bead", _prism(_poly(BEAD_R, 32), BT + MOUTH_Z - BEAD_H, BT + MOUTH_Z - 0.0002, bx, by), glass)
    cz = BT + MOUTH_Z + CAP_T - SKIRT_H - FLARE_H - COLLAR_GAP            # the collar's top: 6 mm below the flare
    _shell(A, P + "/CollarCol", ring(BNECK_R - 0.002, COLLAR_R, cz - COLLAR_H, cz), 32, pm=pm, cx=bx, cy=by)
    _shell(A, P + "/Collar", ring(BNECK_R - 0.002, COLLAR_R, cz - COLLAR_H, cz), 48, look=glass, cx=bx, cy=by)
    _hull(A, P + "/Label", _prism(_poly(BODY_R + 0.0004, 32), BT + 0.070, BT + 0.135, bx, by), label)
    H = ROOT + "/Holder"; wood = A.mat("HolderWood", (.55, .38, .22), .6); pw = A.pmat("wood", .5, .45)
    _solid(A, H + "/Base", _prism(_poly(HOLDER_R + 0.015, 32), BT, BT + 0.008, bx, by), wood, pw)
    prof = ring(BODY_R + 0.0005, HOLDER_R, BT + 0.008, BT + HOLDER_H)
    _shell(A, H + "/WallCol", prof, 16, pm=pw, cx=bx, cy=by); _shell(A, H + "/Wall", prof, 16, look=wood, cx=bx, cy=by)
    # the bin
    x, y = spec["bin"]["center_xy"]; Bx, By, Bf, Bw = BIN; grey = A.mat("BinGrey", (.25, .27, .29), .5); pb = A.pmat("bin", .6, .5); Q = ROOT + "/Bin"
    for n, c, sz in (("Floor", (x, y, BT + Bf / 2), (Bx, By, Bf)),
                     ("WallN", (x, y + By / 2 - 0.0015, BT + Bf + Bw / 2), (Bx, 0.003, Bw)), ("WallS", (x, y - By / 2 + 0.0015, BT + Bf + Bw / 2), (Bx, 0.003, Bw)),
                     ("WallE", (x + Bx / 2 - 0.0015, y, BT + Bf + Bw / 2), (0.003, By, Bw)), ("WallW", (x - Bx / 2 + 0.0015, y, BT + Bf + Bw / 2), (0.003, By, Bw))):
        A.box(Q + "/" + n, c, sz, grey, .0005); A.collider_box(Q + f"/{n}Col", c, sz, pb, .0004)
    # the cap (12 g and a flare 2.5 mm thick in its collider: a lighter, thinner one lets a thin tool through)
    _, C = _part(A, "cap", (bx, by, BT + MOUTH_Z), 0.0, CAP_MASS, None, (4e-6, 4e-6, 6e-6))
    pc = A.pmat("cap_paint", CAP_MU, CAP_MU, "min"); red = A.mat("CapRed", (.72, .08, .07), .25, .6); steel = A.mat("CapSteel", (.70, .71, .72), .3, .9)
    _hull(A, C + "/TopCol", _prism(_poly(CAP_R, 32), 0.0, CAP_T), pm=pc); _hull(A, C + "/Top", _prism(_poly(CAP_R, 48), 0.0, CAP_T), red)
    zs, zf = CAP_T - SKIRT_H, CAP_T - SKIRT_H - FLARE_H
    _shell(A, C + "/SkirtCol", ring(SKIRT_IN, SKIRT_OUT, zs, 0.0), 24, pm=pc, offset=0.0002)
    _shell(A, C + "/Skirt", ring(SKIRT_IN, SKIRT_OUT, zs, 0.0), 24, look=red)
    _shell(A, C + "/FlareCol", ring(SKIRT_IN, FLARE_R, zf, zs + FLARE_COL_UP), 24, pm=pc, offset=0.0002)
    _shell(A, C + "/Flare", ring(SKIRT_IN, FLARE_R, zf, zs), 21, look=steel)


SPOON_COM = np.array([0.040, 0.0, 0.008])           # the spoon's centre of mass in its own frame


def _ellipse(a, b, n=20):
    return [[a * math.cos(2 * math.pi * k / n), b * math.sin(2 * math.pi * k / n)] for k in range(n)]


def spoon_pieces():
    """The spoon's convex pieces in its own frame (origin under the bowl's centre, x toward the handle's end, z up): the
    bowl (a dish 42 x 28 mm, 7 mm deep), the neck, the handle (to x 119 mm, 2.5 mm thick, 7 to 11 mm wide)."""
    bowl = [[x * 0.55, y * 0.55, 0.0] for x, y in _ellipse(BOWL_A, BOWL_B)] + [[x, y, BOWL_D] for x, y in _ellipse(BOWL_A, BOWL_B)]
    neck = [[x, y, z] for x, zb in ((BOWL_A - 0.003, BOWL_D - HANDLE_T), (0.036, BOWL_D + 0.002)) for y in (-0.003, 0.003) for z in (zb, zb + HANDLE_T)]
    handle = [[x, y, z] for x, hw, zb in ((0.036, 0.0035, BOWL_D + 0.002), (HANDLE_END, 0.0055, BOWL_D + 0.008))
              for y in (-hw, hw) for z in (zb, zb + HANDLE_T)]
    return [("Bowl", bowl), ("Neck", neck), ("Handle", handle)]


def _rpy_q(yaw_deg, pitch_deg):
    """Quaternion (w, x, y, z) of yaw about z after a pitch about y (positive pitch: the frame's x rises)."""
    cy, sy = math.cos(math.radians(yaw_deg) / 2), math.sin(math.radians(yaw_deg) / 2)
    cp, sp = math.cos(math.radians(-pitch_deg) / 2), math.sin(math.radians(-pitch_deg) / 2)
    return (cy * cp, -sy * sp, cy * sp, sy * cp)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def spoon_start(spec):
    """The spoon's start pose: leaning toward the lean azimuth at LEAN_DEG, the back of its bowl 2 mm from the wall
    opposite, its lowest point 1 mm above the carafe's floor."""
    c = spec["carafe"]; cx, cy = c["center_xy"]; lean = spec["spoon"]["lean_deg"]
    q = _rpy_q(lean, LEAN_DEG); R = _R(q)
    pts = np.array([p for _, ps in spoon_pieces() for p in ps])
    w = pts @ R.T
    u = np.array([math.cos(math.radians(lean)), math.sin(math.radians(lean)), 0.0])
    back = float(np.min(w @ u))                                       # the bowl's back, along the lean direction
    r_in = CBODY_R - GLASS_T
    off = -(r_in - 0.002) - back                                      # its back 2 mm from the wall opposite
    zlow = float(np.min(w[:, 2]))
    pos = np.array([cx, cy, BT + FLOOR_T + 0.001 - zlow]) + u * off
    return pos, q


def add_carafe(A, spec):
    """The carafe (glass and water, one free rigid body, its frame at its bottom's centre) and the spoon in it (a free
    rigid body whose frame starts world-aligned: the lean is in its pieces, R0)."""
    cx, cy = spec["carafe"]["center_xy"]
    glass = A.mat("CarafeGlass", (.80, .88, .90), .05, opacity=0.25); water = A.mat("CarafeWater", (.55, .75, .85), .05, opacity=0.18)
    pm = A.pmat("carafe_glass", .4, .35)
    _, P = _part(A, "carafe", (cx, cy, BT), 0.0, CARAFE_MASS, (0, 0, 0.075), (0.006, 0.006, 0.003))
    ri, ni = CBODY_R - GLASS_T, CNECK_R - GLASS_T
    _solid(A, P + "/Floor", _prism(_poly(CBODY_R, 32), 0.0, FLOOR_T), glass, pm)
    shoulder = [(ri + (ni - ri) * t, CBODY_R + (CNECK_R - CBODY_R) * t, CBODY_H + (CNECK_Z0 - CBODY_H) * t) for t in (0, .25, .5, .75, 1)]
    for name, prof, n in (("Wall", [(ri, CBODY_R, FLOOR_T), (ri, CBODY_R, CBODY_H)], 32), ("Shoulder", shoulder, 32),
                          ("Neck", [(ni, CNECK_R, CNECK_Z0), (ni, CNECK_R, CMOUTH_Z - LIP_H)], 24),
                          ("Lip", [(ni, LIP_R, CMOUTH_Z - LIP_H), (ni, LIP_R, CMOUTH_Z)], 24)):
        _shell(A, P + f"/{name}Col", prof, n, pm=pm); _shell(A, P + "/" + name, prof, 48, look=glass)
    A.prism(P + "/Water", (0.0, 0.0, (FLOOR_T + CBODY_H) / 2 + 0.0002), ri - 0.0005, CBODY_H - FLOOR_T, water, 48)
    wt = []
    for t in (0, .5, 1):
        z = CBODY_H + (WATER_Z - CBODY_H) * t; wt.append((0.0, ri + (ni - ri) * (z - CBODY_H) / (CNECK_Z0 - CBODY_H) - 0.0005, z))
    _shell(A, P + "/WaterTop", wt, 32, look=water)
    pos, q = spoon_start(spec); R0 = _R(q)
    _, Q = _part(A, "spoon", pos, 0.0, SPOON_MASS, R0 @ SPOON_COM, (1.5e-5, 1.5e-5, 1.5e-5))
    steel = A.mat("SpoonSteel", (.82, .83, .85), .15, 1.0); ps = A.pmat("spoon_steel", SPOON_MU, SPOON_MU - .05)
    for name, pts in spoon_pieces():
        _solid(A, Q + "/" + name, (np.asarray(pts, float) @ R0.T).tolist(), steel, ps, offset=0.0005)


def add_tray(A, spec):
    """The tray (static): a wooden slab with a rim, on it the plate, the egg cup and the cup place."""
    x, y = spec["tray"]["center_xy"]; X, Y, T = TRAY; W, Hr = TRAY_RIM, TRAY_RIM_H; P = ROOT + "/Tray"
    wood = A.mat("TrayWood", (.66, .46, .27), .55); edge = A.mat("TrayEdge", (.50, .33, .18), .55); pm = A.pmat("wood", .5, .45)
    for n, c, sz, m in (("Slab", (x, y, BT + T / 2), (X, Y, T), wood),
                        ("RimN", (x, y - Y / 2 + W / 2, BT + Hr / 2), (X, W, Hr), edge), ("RimP", (x, y + Y / 2 - W / 2, BT + Hr / 2), (X, W, Hr), edge),
                        ("RimW", (x - X / 2 + W / 2, y, BT + Hr / 2), (W, Y - 2 * W, Hr), edge), ("RimE", (x + X / 2 - W / 2, y, BT + Hr / 2), (W, Y - 2 * W, Hr), edge)):
        A.box(P + "/" + n, c, sz, m, .001); A.collider_box(P + f"/{n}Col", c, sz, pm, .0004)
    zf = spec["tray"]["floor_z"]; cork = A.mat("PlaceCork", (.30, .18, .10), .9); u, v = spec["place"]["center_xy"]
    A.prism(P + "/CupPlace", (u, v, zf + 0.0001), PLACE_R, 0.0002, cork, 48)
    # the plate
    u, v = spec["plate"]["center_xy"]; Q = ROOT + "/Plate"; A.xform(Q, (u, v, zf), 0.0)
    china = A.mat("PlateChina", (.95, .95, .93), .22); band = A.mat("PlateBand", (.20, .45, .60), .3); pc = A.pmat("plate_china", .45, .4)
    prof = [(PLATE_R - 0.004, PLATE_R, PLATE_T), (PLATE_R + 0.010, PLATE_R + 0.014, PLATE_RIM)]
    _hull(A, Q + "/FloorCol", _prism(_poly(PLATE_R, 32), 0.0, PLATE_T), pm=pc); _shell(A, Q + "/RimCol", prof, 32, pm=pc)
    _hull(A, Q + "/Floor", _prism(_poly(PLATE_R, 64), 0.0, PLATE_T), china); _shell(A, Q + "/Rim", prof, 64, look=china)
    _shell(A, Q + "/RimBand", [(PLATE_R + 0.0102, PLATE_R + 0.0142, PLATE_RIM - 0.0006), (PLATE_R + 0.0102, PLATE_R + 0.0142, PLATE_RIM + 0.0002)], 64, look=band)
    # the egg cup: a seat in a socket whose inside stays 1 mm outside an egg's lower part
    u, v = spec["eggcup"]["center_xy"]; E = ROOT + "/EggHolder"; zs = spec["eggcup"]["seat_z"]; pe = A.pmat("egg_box", .6, .55)
    _seat(A, E + "/Seat", u, v, zf, pe, china)
    (r0, _), (r1, h1), (r2, h2) = SOCKET
    _shell(A, E + "/LowCol", [(r0, CUP_RO, zf), (r0, CUP_RO, zs), (r1, CUP_RO, zs + h1)], 16, pm=pe, cx=u, cy=v)
    _shell(A, E + "/HighCol", [(r1, CUP_RO, zs + h1), (r2, CUP_RO, zs + h2)], 16, pm=pe, cx=u, cy=v)
    _shell(A, E + "/Foot", [(r0, CUP_RO, zf), (r0, CUP_RO - 0.008, zf + 0.008), (r0, CUP_RO - 0.006, zs - 0.004), (r1, CUP_RO, zs + h1), (r2, CUP_RO, zs + h2)], 48, look=band, cx=u, cy=v)


def build_scene(A, spec, backdrop=True):
    if backdrop:
        add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info = {"counter": add_counter(A, spec),
            "station": S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)}
    for f in (add_teapot, add_toaster, add_egg_box, add_bottle, add_carafe, add_tray):
        f(A, spec)
    return info


def post_build(H, spec):
    """The declared mechanisms: three fixed joints and the crimp's D6 joint, world -> part, each breaking at its hidden
    force."""
    stage = H["stage"]; UsdGeom.Scope.Define(stage, ROOT + "/Mech")

    def hold(kind, path, part, pos, yaw, force, torque):
        k = kind.Define(stage, path); a = math.radians(yaw) / 2
        k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
        k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos])); k.CreateLocalRot0Attr().Set(Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a)))
        k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateBreakForceAttr(float(force)); k.CreateBreakTorqueAttr(float(torque))
        k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
        return k.GetPrim()
    for path, part, pos, yaw, f in ((STEAM_J, "lid", spec["lid"]["pos"], 0.0, spec["lid"]["stick_N"]),
                                    (LEAVES_J, "infuser", spec["infuser"]["pos"], spec["infuser"]["yaw_deg"], spec["infuser"]["stick_N"]),
                                    (WIRES_J, "slice", spec["slice"]["pos"], 0.0, spec["slice"]["hold_N"])):
        hold(UsdPhysics.FixedJoint, path, part, pos, yaw, f, 1.0e6)
    c = hold(UsdPhysics.Joint, CRIMP_J, "cap", (*spec["bottle"]["center_xy"], BT + MOUTH_Z), 0.0, spec["cap"]["pull_N"], 1.0e6)
    la = UsdPhysics.LimitAPI.Apply(c, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    for ax in ("rotX", "rotY", "rotZ"):                    # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(c, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(c)
    return {"steam": STEAM_J, "leaves": LEAVES_J, "guard_wires": WIRES_J, "crimp": CRIMP_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.42, 0.12, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/Toaster/", "toaster"), ("/Teapot/", "teapot"), ("/Rest/", "rest"), ("/Bowl/", "bowl"), ("/Carton/", "box"), ("/Neighbours/", "neighbour"),
          ("/EggHolder/", "cup"), ("/Tray/", "tray"), ("/Plate/", "plate"), ("/Bottle/", "bottle"), ("/Holder/", "holder"), ("/Bin/", "bin"), ("/Bench/", "counter"))


def name_of(p):
    return next((n for key, n in STATIC if key in p), None)


def _mat_q(M):
    """Quaternion (w, x, y, z) of a rotation matrix."""
    t = M[0, 0] + M[1, 1] + M[2, 2]
    if t > 0:
        r = math.sqrt(1 + t) * 2; return [0.25 * r, (M[2, 1] - M[1, 2]) / r, (M[0, 2] - M[2, 0]) / r, (M[1, 0] - M[0, 1]) / r]
    i = int(np.argmax([M[0, 0], M[1, 1], M[2, 2]]))
    if i == 0:
        r = math.sqrt(1 + M[0, 0] - M[1, 1] - M[2, 2]) * 2; return [(M[2, 1] - M[1, 2]) / r, 0.25 * r, (M[0, 1] + M[1, 0]) / r, (M[0, 2] + M[2, 0]) / r]
    if i == 1:
        r = math.sqrt(1 + M[1, 1] - M[0, 0] - M[2, 2]) * 2; return [(M[0, 2] - M[2, 0]) / r, (M[0, 1] + M[1, 0]) / r, 0.25 * r, (M[1, 2] + M[2, 1]) / r]
    r = math.sqrt(1 + M[2, 2] - M[0, 0] - M[1, 1]) * 2; return [(M[1, 0] - M[0, 1]) / r, (M[0, 2] + M[2, 0]) / r, (M[1, 2] + M[2, 1]) / r, 0.25 * r]


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _off(p, xy):
    return float(math.hypot(p[0] - xy[0], p[1] - xy[1]))


def spoon_frame(env):
    """The spoon's own frame now (origin under the bowl's centre, x along the spoon to the handle's end, z the bowl's
    up): its body's pose times the start lean R0."""
    s = env.part_state("spoon"); _, q0 = spoon_start(env.spec)
    return np.asarray(s["pos"], float), _R(s["quat_wxyz"]) @ _R(q0)


def geometry(env):
    """Where every part is, relative to where it belongs (m, deg)."""
    sp = env.spec; g = {}
    pose = {k: (np.asarray(s["pos"], float), _R(s["quat_wxyz"])) for k, s in ((k, env.part_state(k)) for k in PARTS)}
    p, R = pose["lid"]; t = sp["teapot"]
    g["lid"] = {"above_rim": float(p[2] - t["rim_z"]), "off": _off(p, t["center_xy"]), "tilt": _tilt(R), "top": p + R @ np.array([0, 0, LID_TOP]),
                "above_rest": float(p[2] - sp["rest"]["top_z"])}
    p, R = pose["infuser"]; b = sp["bowl"]
    mid = p + R @ np.array([0.0, 0.0, BASKET_H / 2])
    low = float(min((p + R @ np.array([BASKET_R * math.cos(a), BASKET_R * math.sin(a), 0.0]))[2] for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)))
    g["infuser"] = {"loop": p + R @ np.array([0.0, 0.0, BASKET_H + LOOP_GAP + LOOP_R]), "axis": R[:, 0], "tilt": _tilt(R), "above_rim": low - t["rim_z"],
                    "above_bowl": low - b["top_z"], "bowl_r": _off(mid, b["center_xy"]), "inside": bool(_off(mid, t["center_xy"]) < POT_R and mid[2] < t["rim_z"])}
    p, R = pose["slice"]; o = sp["toaster"]; pl = sp["plate"]
    c = [p + R @ np.array([x, y, z]) for x in (-TOAST[0] / 2, TOAST[0] / 2) for y in (-TOAST[1] / 2, TOAST[1] / 2) for z in (0.0, TOAST[2])]
    mid = p + R @ np.array([0.0, 0.0, TOAST[2] / 2]); low = float(min(q[2] for q in c))
    g["slice"] = {"mid": mid, "top": float(max(q[2] for q in c)), "low": low, "above_plate": low - pl["top_z"], "plate_r": _off(mid, pl["center_xy"]),
                  "inside": bool(abs(mid[0] - o["center_xy"][0]) < TOASTER[0] / 2 and abs(mid[1] - o["center_xy"][1]) < TOASTER[1] / 2 and mid[2] < o["top_z"])}
    p, R = pose["egg"]; u = sp["eggcup"]
    g["egg"] = {"lift": float(p[2] - sp["egg"]["bottom_z"]), "cup_r": _off(p + R @ np.array([0, 0, EGG_C]), u["center_xy"]), "cup_up": float(p[2] - u["seat_z"]), "tilt": _tilt(R)}
    p, R = pose["cap"]; n = sp["bin"]; m = p + R @ np.array([0.0, 0.0, (CAP_T - SKIRT_H) / 2]); bt = sp["bottle"]
    g["cap"] = {"up": float(p[2] - bt["mouth_z"]), "tilt": _tilt(R), "off": _off(m, bt["center_xy"]),
                "bin": (float(m[0] - n["center_xy"][0]), float(m[1] - n["center_xy"][1]), float(m[2] - n["floor_z"]))}
    pc, Rc = pose["carafe"]; ca = sp["carafe"]; ps, Rs = spoon_frame(env); tr = sp["tray"]
    m = ps + Rs @ SPOON_COM; loc = Rc.T @ (m - pc)                    # the spoon's centre of mass, also in the carafe's frame
    g["carafe"] = {"tilt": _tilt(Rc), "moved": _off(pc, ca["center_xy"])}
    g["spoon"] = {"frame": (ps, Rs), "com": m, "inside": bool(loc[2] < CMOUTH_Z + 0.005 and math.hypot(loc[0], loc[1]) < CBODY_R),
                  "up": float(m[2] - ca["floor_z"]), "tray": (float(m[0] - tr["center_xy"][0]), float(m[1] - tr["center_xy"][1]), float(m[2] - tr["floor_z"]))}
    return g


def extra_state(env):
    """30 Hz, for verify.py (mm, deg). Latched: lid_free (its underside rose 3 mm off the rim), infuser_out (its lowest
    point rose above the rim), slice_out (its lowest point rose above the toaster's top), cap_unseated (the crimp let
    go: moved 1.5 mm or tilted 5 deg), spilled (the carafe tipped over 10 deg), spoon_out. The rest is where each part is now."""
    st = getattr(env, "_bt", None)
    if st is None:
        st = env._bt = {}
    g = geometry(env); mm = lambda v: round(1000 * v, 2)   # noqa: E731
    lid, i, s, e, c, k, p = (g[n] for n in ("lid", "infuser", "slice", "egg", "cap", "carafe", "spoon"))
    for key, on, text in (("lid_free", lid["above_rim"] > 0.003, "the lid is off the teapot"), ("infuser_out", i["above_rim"] > 0.0, "the infuser is out of the teapot"),
                          ("slice_out", s["low"] > env.spec["toaster"]["top_z"], "the slice is out of the toaster"),
                          ("cap_unseated", abs(c["up"]) > 0.0015 or c["off"] > 0.0015 or c["tilt"] > 5.0, "the crimp lets go"),
                          ("spilled", k["tilt"] > TILT_SPILL, "the carafe tipped: the water spills"), ("spoon_out", not p["inside"], "the spoon is out of the carafe")):
        if on and not st.get(key):
            env.event(key, label=text)
        st[key] = bool(on or st.get(key))
    return {**st, "lid_above_rim_mm": mm(lid["above_rim"]), "lid_off_mm": mm(lid["off"]), "lid_tilt_deg": round(lid["tilt"], 2),
            "infuser_inside": i["inside"], "infuser_bowl_r_mm": mm(i["bowl_r"]), "infuser_above_bowl_mm": mm(i["above_bowl"]), "infuser_tilt_deg": round(i["tilt"], 2),
            "slice_inside": s["inside"], "slice_plate_r_mm": mm(s["plate_r"]), "slice_above_plate_mm": mm(s["above_plate"]),
            "egg_lift_mm": mm(e["lift"]), "egg_cup_r_mm": mm(e["cup_r"]), "egg_cup_up_mm": mm(e["cup_up"]), "egg_tilt_deg": round(e["tilt"], 2),
            "cap_bin_dx_mm": mm(c["bin"][0]), "cap_bin_dy_mm": mm(c["bin"][1]), "cap_bin_up_mm": mm(c["bin"][2]),
            "carafe_tilt_deg": round(k["tilt"], 2), "carafe_moved_mm": mm(k["moved"]),
            "spoon_inside": p["inside"], "spoon_tray_dx_mm": mm(p["tray"][0]), "spoon_tray_dy_mm": mm(p["tray"][1]), "spoon_tray_up_mm": mm(p["tray"][2])}


def hud(env):
    try:
        g = geometry(env)
        return (f"Measured: lid {1000 * g['lid']['above_rim']:+.0f} mm above the rim · infuser {'in the pot' if g['infuser']['inside'] else 'out'} · "
                f"slice {'in the toaster' if g['slice']['inside'] else 'out'} · carafe tilted {g['carafe']['tilt']:.1f} deg")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); L = lambda v, n=5: np.round(v, n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": L(s["pos"]), "quat_wxyz": L(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    lid, i, s, e, c, k, p = (g[n] for n in ("lid", "infuser", "slice", "egg", "cap", "carafe", "spoon"))
    ps, Rs = p["frame"]
    objs = {
        "lid": {**pose("lid"), "top_center_xyz": L(lid["top"]), "radius_m": LID_R, "flat_patch_r_m": PATCH_R, "height_m": LID_TOP, "mass_kg": LID_MASS,
                "tilt_deg": round(lid["tilt"], 3), "underside_above_rim_m": round(lid["above_rim"], 5), "underside_above_rest_m": round(lid["above_rest"], 5),
                "off_teapot_axis_m": round(lid["off"], 5),
                "note": "pos = its underside's middle (flat); its top rises to a flat patch in the middle; stuck to the teapot's rim by steam (how hard is not reported)"},
        "infuser": {**pose("infuser"), "loop_center_xyz": L(i["loop"]), "loop_axis_xyz": L(i["axis"], 4), "loop_wire_mid_r_m": LOOP_R, "loop_wire_m": LOOP_W,
                    "basket_r_m": BASKET_R, "basket_h_m": BASKET_H, "mass_kg": INF_MASS, "tilt_deg": round(i["tilt"], 2), "bottom_above_rim_m": round(i["above_rim"], 5),
                    "bottom_above_bowl_m": round(i["above_bowl"], 5), "inside_teapot": i["inside"],
                    "note": "pos = its basket's bottom middle; its loop stands upright on the basket, its opening (14 mm) facing along loop_axis_xyz; stuck by the wet leaves (how hard is not reported)"},
        "slice": {**pose("slice"), "middle_xyz": L(s["mid"]), "top_z": round(s["top"], 5), "size_m": list(TOAST), "mass_kg": TOAST_MASS, "in_toaster": s["inside"],
                  "lowest_above_plate_m": round(s["above_plate"], 5),
                  "note": "pos = its bottom's middle; long side along x, 12 mm thick along y; held by the guard wires (how hard is not reported)"},
        "egg": {**pose("egg"), "widest_d_m": round(2 * EGG_A * math.cos(math.radians(8.0)), 5), "height_m": 2 * EGG_C, "mass_kg": EGG_MASS, "friction": EGG_MU, "index": sp["egg"]["index"],
                "note": "the brown egg; pos = the middle of its underside; widest at half its height; how hard it can be squeezed is not reported"},
        "cap": {**pose("cap"), "r_m": CAP_R, "flare_r_m": FLARE_R, "height_m": SKIRT_H + FLARE_H, "mass_kg": CAP_MASS,
                "note": "pos = its top disc's underside (on the glass's top while seated), its top 1 mm above; its flared lower edge 6.5 mm below its top; glossy (mu 0.15)"},
        "spoon": {"pos": L(ps), "quat_wxyz": L(_mat_q(Rs)), "handle_end_xyz": L(ps + Rs @ np.array([HANDLE_END, 0.0, BOWL_D + 0.008 + HANDLE_T / 2])),
                  "center_of_mass_xyz": L(p["com"]), "length_m": HANDLE_END + BOWL_A, "mass_kg": SPOON_MASS, "handle_thickness_m": HANDLE_T, "handle_width_m": [0.007, 0.011],
                  "note": "pos = under the bowl's centre; its x axis runs along the spoon to the handle's end (x 0.119 m), its z axis is the bowl's up; the handle is 7 mm wide at x 0.036, "
                          "11 mm at its end; its middle line runs at z 0.01025 + 0.006 (x - 0.036) / 0.083 above the frame"},
        "carafe": {**pose("carafe"), "tilt_deg": round(k["tilt"], 2), "note": "pos = the bottom's centre; glass and water, 2 kg, free on the counter; tipped over 10 deg it spills"}}
    b, t, o, ca = sp["box"], sp["teapot"], sp["toaster"], sp["carafe"]
    fx = {"teapot": {**t, "opening_r_m": NECK_R, "neck_z0": round(BT + NECK_Z0, 5), "inner_r_m": POT_R - POT_T, "body_r_m": POT_R},
          "lid_rest": {"center_xy": sp["rest"]["center_xy"], "r_m": REST_R, "top_z": sp["rest"]["top_z"]},
          "drip_bowl": {"center_xy": sp["bowl"]["center_xy"], "r_m": BOWL_R, "top_z": sp["bowl"]["top_z"]},
          "toaster": {**o, "slot_m": [SLOT_L, SLOT_W, SLOT_D], "size_m": list(TOASTER), "slice_in_slot": 0},
          "egg_box": {"center_xy": b["center_xy"], "size_m": list(BOX), "top_z": b["top_z"], "cups_xy": b["cups_xy"], "seat_z": b["seat_z"], "posts_xyr": b["posts_xyr"], "post_top_z": b["post_top_z"],
                      "note": "posts (x, y, radius at the box) stand between the cups; the five white eggs and the box do not move"},
          "bottle": {**sp["bottle"], "neck_r_m": BNECK_R, "bead_r_m": BEAD_R, "body_r_m": BODY_R, "collar_r_m": COLLAR_R,
                     "collar_top_z": round(sp["bottle"]["mouth_z"] + CAP_T - SKIRT_H - FLARE_H - COLLAR_GAP, 5)},
          "bin": {**sp["bin"], "outside_m": [BIN[0], BIN[1]], "wall_h_m": BIN[3]},
          "carafe": {**ca, "body_r_m": CBODY_R, "inner_r_m": CBODY_R - GLASS_T, "neck_r_m": CNECK_R, "neck_inner_r_m": CNECK_R - GLASS_T, "lip_r_m": LIP_R},
          "tray": {**sp["tray"], "size_m": [TRAY[0], TRAY[1]], "rim_w_m": TRAY_RIM, "rim_top_z": round(BT + TRAY_RIM_H, 5)},
          "plate": {**sp["plate"], "r_m": PLATE_R}, "cup_place": {**sp["place"], "r_m": PLACE_R},
          "egg_cup": {**sp["eggcup"], "socket_r_h_m": [list(v) for v in SOCKET], "cup_r_m": CUP_RO, "cup_top_z": round(sp["eggcup"]["seat_z"] + SOCKET[-1][1], 5)},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21,
                         "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 6 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "tray": ((0.62, -0.62, BT + 0.55), (0.48, -0.17, BT + 0.02), 26.0),
        "teapot_top": ((0.52, 0.32, BT + 0.62), (0.48, 0.40, BT + 0.10), 24.0),        # down through the opening
        "egg_box": ((0.36, 0.05, BT + 0.50), (0.47, 0.165, BT + 0.05), 30.0),
        "toaster_top": ((0.16, 0.44, BT + 0.55), (0.03, 0.58, BT + 0.15), 24.0),
        "carafe_side": ((0.02, 0.22, BT + 0.24), (0.24, 0.43, BT + 0.10), 26.0),       # through the glass
        "bottle_side": ((0.88, -0.36, BT + 0.25), (0.715, -0.10, BT + 0.226), 30.0),   # the cap's edge from the side
        "bin": ((0.93, 0.02, BT + 0.38), (0.69, 0.105, BT + 0.02), 26.0),
    }
