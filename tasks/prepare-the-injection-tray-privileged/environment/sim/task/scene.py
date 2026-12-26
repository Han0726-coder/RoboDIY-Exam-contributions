"""Scene module of the RoboDIY Exam task prepare-the-injection-tray.

Lay out an injection tray in a hospital's medication room: eight small jobs on one bench (top z = 0.80, robot base on a
riser plate at z = 0.812; metres, Z up):
  * a low drug cabinet (static) with one drawer whose front has no handle, only a lip under its lower edge; it sticks
    (hidden); in the drawer a foam box with nine crimped vials 7 mm apart, a divider pin
    between every four of them, one with an orange cap;
  * a decapping block (static): a base plate, a stop and a steel fork that reaches over the vial's shoulder either side of
    its neck, so that a vial pushed in under it from the front cannot come up when its cap is pulled; a sharps bin;
  * a steel swab jar (static, 52 mm bore, 167 mm deep) closed by a flat lid that lies flush in the jar's rim, with a paper
    label on one side of it; on the jar's floor one swab roll, tied round its middle, lying any way (hidden); a lid mat;
  * the tray (static) with a kidney dish and a vial ring.
Everything a part or a tool can touch is a real PhysX collider; the room around is visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  DrawerArt    the drawer is the link of a fixed-base articulation: a slide 0 .. 180 mm out with a damping drive (30 N s/m,
               the runners' drag); its collisions with the cabinet are filtered (the slide guides it);
  DrawerStick  breakable D6 joint world -> drawer that holds the slide closed; breaks at the hidden break-away force;
  Crimp        fixed joint marked vial -> its cap; the runtime hook switches it off (one joint state change) once the pull
               that goes through it exceeds the hidden crimp force: the smaller of what the fork holds the vial's shoulder down
               with and what the tool lifts the cap with (means over 50 ms).
"""
import math
from collections import deque

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "prepare-the-injection-tray"
TITLE = "Injection tray: drawer, vial, crimp cap and swab jar"
GOAL = ("Lay out the injection tray: take the orange-capped vial out of the drug drawer, pull its crimp cap off into the sharps bin and "
        "stand it open in the tray's vial ring, lay the swab roll from the steel jar in the kidney dish, and leave the jar and the drawer closed.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 230000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · drawer slide, its sticking, the crimp = declared joints (forces hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: how hard the drawer sticks and the crimp holds, what the glass takes, how the swab lies."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.22, -1.15, 1.80), (0.45, 0.07, 0.87), 25.0)
PIP_OFF = (-0.14, -0.16, 0.12)
PIP_FOCAL = 42.0
PP = ROOT + "/Parts/"
ART = ROOT + "/Mech/DrawerArt"
OTHERS = tuple(f"neighbour{i}" for i in range(8))
PARTS = {"drawer": ART + "/Drawer", "vial": PP + "MarkedVial", "cap": PP + "CrimpCap", "lid": PP + "JarLid", "swab": PP + "SwabRoll",
         **{k: PP + f"Neighbour{i}" for i, k in enumerate(OTHERS)}}
SEALABLE = {k: k == "lid" for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J, STICK_J, CRIMP_J = ART + "/DrawerSlide", ROOT + "/Mech/DrawerStick", ROOT + "/Mech/Crimp"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True                       # on_contact also gets the friction (the tool on the cap)
IK_SMOOTH = True

BENCH_X0, BENCH_X1, BENCH_Y0, BENCH_Y1 = -0.34, 1.02, -0.45, 0.80
# ---- the cabinet and its drawer (heights above the bench; x from the closed front's face into the cabinet)
CAB_D, CAB_W, CAB_H, PANEL = 0.220, 0.200, 0.137, 0.010
DR_HW, FRONT_T, FRONT_Z = 0.088, 0.014, (0.034, 0.123)   # the drawer: half width; its front: thickness, bottom and top
LIP_T, LIP_Z = 0.005, 0.024                   # the lip under the front: thickness, its lower edge
DR_FLOOR, DR_BACK, DR_WALL = (0.030, 0.036), 0.195, 0.085
TRAVEL, DAMPING, DRAWER_MASS = 0.180, 30.0, 1.2
STICK_N = (12.0, 28.0)                        # the pull that frees the drawer (hidden)
# ---- the foam box in the drawer
PITCH, HOLE, CELL_X = 0.030, 0.0244, 0.067    # the cells: pitch, square hole, the middle one behind the front's face
FOAM_HALF, FOAM_Z, FOAM_TOP = 0.047, 0.039, 0.057   # the box's half size, its floor (the vials' bottoms), its top
PIN_R, PIN_TOP = 0.0065, 0.115                 # the divider pins between every four vials: radius, top (just under the caps' tops)
# ---- a vial (heights above its bottom) and its cap
VIAL_R, BODY_H, NECK_R, NECK_COL_R = 0.0115, 0.062, 0.0075, 0.0072
LIP_R, LIP_Z0, LIP_TOP, LIPTOP_R = 0.0085, 0.075, 0.080, 0.0065   # the mouth's bead (visual) and its top face
CAP_R, CAP_TOP_T, CAP_Z = 0.011, 0.001, 0.074   # the cap: radius, its disc's thickness, its curled lower edge
SKIRT_IN, CURL_IN, CURL_T = 0.0095, 0.0079, 0.001
CAP_H = LIP_TOP - CAP_Z + CAP_TOP_T
VIAL_MASS, CAP_MASS, CAP_MU = 0.055, 0.010, 0.15
CRIMP_N = (30.0, 45.0)                        # the pull that the crimp lets go of (hidden)
GLASS_N = (68.0, 92.0)                        # the glass breaks above this (N, all robot/tool contacts on one vial; hidden)
# ---- the decapping block (x from the seat's axis, + = away from the robot)
BLOCK_T, FORK_Z = 0.008, (0.0635, 0.0665)     # its base plate; the fork's under- and upper side above the vial's bottom
TINE_IN, TINE_OUT, STOP_X = 0.00825, 0.0100, 0.0120
BIN = (0.090, 0.090, 0.003, 0.070)            # the bin: outside x, y; floor; height
# ---- the jar, its lid, the swab
JAR_R, BORE_R, JAR_FLOOR, LEDGE_Z, JAR_H = 0.040, 0.026, 0.008, 0.167, 0.175
RECESS_R, LID_R, LID_T, LID_MASS = 0.0340, 0.0328, 0.008, 0.120
LABEL = (0.005, 0.026, 0.036, 0.0003)         # the paper label: from this far off the lid's middle, long, wide, thick
MAT_R, MAT_T = 0.045, 0.003
SWAB_L, SWAB_R, WAIST_L, WAIST_R, SWAB_MASS = 0.040, 0.008, 0.012, 0.0065, 0.008
# ---- the tray (relative to its middle)
TRAY = (0.240, 0.300, 0.010)
TRAY_RIM, TRAY_RIM_H = 0.008, 0.020
RING_DXY, DISH_DXY = (-0.060, -0.100), (0.025, 0.045)
RING_IN, RING_OUT, RING_Z = 0.0125, 0.018, (0.016, 0.020)   # the vial ring; its bore up to, its top (the mouth widens 3 mm)
DISH_A, DISH_B, DISH_K, DISH_T, DISH_H = 0.062, 0.030, 0.034, 0.003, 0.024   # the kidney's half length, half width, bend; floor, rim
CAPS = {"orange": (.95, .42, .05), "blue": (.12, .30, .72), "grey": (.60, .63, .66)}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    fx, fy, yaw = 0.600 + j(0.008), j(0.012), j(4.0)            # the middle of the cabinet's front face, its turn
    cell = int(rng.integers(0, 9))                              # where the orange cap is
    colours = [("blue", "grey")[int(k)] for k in rng.integers(0, 2, 8)]
    bx, by = 0.420 + j(0.010), -0.240 + j(0.008)                # the decapping block's seat
    nx, ny = 0.600 + j(0.010), -0.290 + j(0.008)                # the bin
    gx, gy = 0.240 + j(0.006), 0.430 + j(0.008)                 # the jar
    mx, my = 0.275 + j(0.006), 0.235 + j(0.006)                 # the lid mat
    tx, ty = 0.500 + j(0.008), 0.370 + j(0.008)                 # the tray
    label = float(rng.uniform(0.0, 360.0))                      # where the label is on the lid
    stick, crimp, glass = (float(rng.uniform(*v)) for v in (STICK_N, CRIMP_N, GLASS_N))   # hidden
    lie, off, az = float(rng.uniform(0.0, 180.0)), float(rng.uniform(0.0, 0.003)), float(rng.uniform(0.0, 2 * math.pi))
    cells = [[CELL_X + (r - 1) * PITCH, (c - 1) * PITCH] for r in range(3) for c in range(3)]
    world = lambda x, y: (lambda d: [fx + d[0], fy + d[1]])(_rot(yaw, x, y))   # noqa: E731
    tf = BT + TRAY[2]
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + JAR_H + 0.08, 5),
        "cabinet": {"front_xy": r5([fx, fy]), "yaw_deg": round(yaw, 3), "top_z": round(BT + CAB_H, 5)},
        "drawer": {"travel": TRAVEL, "break_away_N": round(stick, 3)},
        "box": {"cells": [r5(c) for c in cells], "cells_xy_closed": [r5(world(*c)) for c in cells], "vial_bottom_z": round(BT + FOAM_Z, 5)},
        "vial": {"cell": cell, "pos": r5([*world(*cells[cell]), BT + FOAM_Z]), "glass_N": round(glass, 3)},
        "cap": {"pull_N": round(crimp, 3)}, "neighbour_colours": colours,
        "block": {"seat_xy": r5([bx, by]), "seat_z": round(BT + BLOCK_T, 5)},
        "bin": {"center_xy": r5([nx, ny]), "floor_z": round(BT + BIN[2], 5), "rim_z": round(BT + BIN[3], 5)},
        "jar": {"center_xy": r5([gx, gy]), "floor_z": round(BT + JAR_FLOOR, 5), "ledge_z": round(BT + LEDGE_Z, 5), "rim_z": round(BT + JAR_H, 5)},
        "lid": {"label_deg": round(label, 2)},
        "swab": {"lie_deg": round(lie, 2), "xy": r5([gx + off * math.cos(az), gy + off * math.sin(az)])},
        "mat": {"center_xy": r5([mx, my]), "top_z": round(BT + MAT_T, 5)},
        "tray": {"center_xy": r5([tx, ty]), "floor_z": round(tf, 5)},
        "ring": {"center_xy": r5([tx + RING_DXY[0], ty + RING_DXY[1]]), "floor_z": round(tf, 5)},
        "dish": {"center_xy": r5([tx + DISH_DXY[0], ty + DISH_DXY[1]]), "floor_z": round(tf + DISH_T, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["drawer.break_away_N (how hard the drawer sticks)", "cap.pull_N (the pull that the crimp lets go of)",
                   "vial.glass_N (the squeeze or push that breaks a vial's glass)", "swab.lie_deg, swab.xy (how the swab roll lies in the closed jar; reported in the privileged mode)"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.85], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only medication room round the bench, out of the arm's reach: vinyl floor, pale walls, wall cabinets, a shelf
    of boxes, a window, an infusion stand, a glove box and a hand-gel bottle."""
    P = "/World/Room"; XW = BENCH_X1 + 0.10
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("WardVinyl", (.58, .66, .68), .5), .001, 3.0)
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("WardWall", (.84, .90, .88), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("WardWall2", (.90, .92, .90), .85), .002, 3.0)
    A.box(P + "/WallRail", (XW - 0.01, 0.0, BT + 0.30), (0.02, 3.0, 0.10), A.mat("WallRail", (.35, .60, .62), .5), .004)
    cab = A.mat("WardCabinet", (.94, .95, .95), .4); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.45, 0.10, 0.65)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.prism(P + "/IVPole", (-0.75, 1.25, 1.0), 0.014, 2.0, handle, 16); A.box(P + "/IVArm", (-0.75, 1.25, 1.98), (0.30, 0.012, 0.012), handle, .002)
    A.box(P + "/IVBag", (-0.63, 1.25, 1.80), (0.12, 0.03, 0.20), A.mat("IVBag", (.85, .92, .96), .15), .01)
    A.box(P + "/GloveBox", (0.94, 0.62, BT + 0.045), (0.12, 0.24, 0.09), A.mat("GloveBox", (.20, .45, .75), .6), .003)
    A.box(P + "/GloveSlot", (0.94, 0.62, BT + 0.0902), (0.04, 0.14, 0.0006), A.mat("GloveSlot", (.90, .92, .95), .8), .0001)
    A.prism(P + "/Gel", (0.93, -0.40, BT + 0.08), 0.035, 0.16, A.mat("GelBottle", (.70, .86, .92), .2), 24)
    A.prism(P + "/GelPump", (0.93, -0.40, BT + 0.18), 0.012, 0.04, cab, 16)
    lamp = A.mat("WardLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.4))
    for n, x in (("A", -0.2), ("B", 1.0)):
        A.box(P + "/Lamp" + n, (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return {"props": []}


def add_bench(A, spec):
    """The bench: a 40 mm laminate top (collider) on cabinets, the robot's riser plate."""
    x0, x1, y0, y1 = BENCH_X0, BENCH_X1, BENCH_Y0, BENCH_Y1; c = ((x0 + x1) / 2, (y0 + y1) / 2)
    A.box(ROOT + "/Bench/Top", (*c, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.mat("BenchLaminate", (.66, .70, .72), .35), .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", (*c, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", (*c, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), A.mat("BenchWhite", (.86, .89, .89), .45), .006)
    A.box(ROOT + "/Bench/Plinth", (*c, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)


# ------------------------------------------------------------------------------------------------- geometry helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _box(x0, x1, y0, y1, z0, z1):
    return [[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _solid(A, path, pts, look, pm, offset=0.0003):
    """A convex piece seen as it collides."""
    _hull(A, path + "Col", pts, pm=pm, offset=offset); return _hull(A, path, pts, look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = [[cx + r * math.cos(a), cy + r * math.sin(a), z] for ri, ro, z in (prof[m], prof[m + 1]) for a in (a0, a1)
                   for r in ((ri * c if pm is not None else ri), ro)]
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _part(A, name, pos, yaw, mass, com, inertia, ang_damp=0.5):
    """A workpiece: a rigid body with its mass properties."""
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in pos), yaw, mass); m = UsdPhysics.MassAPI(prim)
    m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com])); m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(ang_damp)
    return prim, PARTS[name]


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


# -------------------------------------------------------------------------------------------------------- the stations
def add_drawer(A, spec):
    """The cabinet (static) and its drawer: the link of a fixed-base articulation, its frame at the front's face, in its
    middle, at the bench's height; the foam box is part of the drawer."""
    st = A.stage; fx, fy = spec["cabinet"]["front_xy"]; yaw = spec["cabinet"]["yaw_deg"]; org = (float(fx), float(fy), float(BT))
    white = A.mat("CabinetWhite", (.92, .94, .94), .35, .05); front = A.mat("DrawerMint", (.50, .74, .70), .3); steel = A.mat("DrawerSteel", (.74, .76, .78), .35, .8)
    foam = A.mat("BoxFoam", (.20, .22, .26), .9); shade = A.mat("LipShade", (.12, .20, .20), .7)
    pm_cab = A.pmat("cabinet", .45, .4); pm_lac = A.pmat("lacquer", .2, .15); pm_foam = A.pmat("foam", .5, .45)
    PC = ROOT + "/Cabinet"; A.xform(PC, org, yaw); W = CAB_W / 2; cols = []
    for n, b in (("SideL", (0, CAB_D, W - PANEL, W, 0, CAB_H)), ("SideR", (0, CAB_D, -W, -W + PANEL, 0, CAB_H)), ("Top", (0, CAB_D, -W + PANEL, W - PANEL, CAB_H - PANEL, CAB_H)),
                 ("Back", (CAB_D - PANEL, CAB_D, -W + PANEL, W - PANEL, 0, CAB_H - PANEL)), ("Bottom", (0.030, CAB_D - PANEL, -W + PANEL, W - PANEL, 0, 0.018))):
        c = [(b[i] + b[i + 1]) / 2 for i in (0, 2, 4)]; sz = [b[i + 1] - b[i] for i in (0, 2, 4)]
        A.box(PC + "/" + n, c, sz, white, .0015); A.collider_box(PC + f"/{n}Col", c, sz, pm_cab, .0003); cols.append(PC + f"/{n}Col")
    art = UsdGeom.Xform.Define(st, ART); UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(ART + "/Base", org, yaw).GetPrim(); UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-3, 1e-3, 1e-3))
    fj = UsdPhysics.FixedJoint.Define(st, ART + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*org)); fj.CreateLocalRot0Attr().Set(_q(yaw))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    PD = PARTS["drawer"]; prim = S._rigid(A, PD, org, yaw, DRAWER_MASS); m = UsdPhysics.MassAPI(prim)
    m.CreateCenterOfMassAttr(Gf.Vec3f(0.09, 0.0, 0.05)); m.CreateDiagonalInertiaAttr(Gf.Vec3f(0.01, 0.01, 0.01))
    h, (z0, z1), (f0, f1) = DR_HW, FRONT_Z, DR_FLOOR
    boxes = [("Front", (0, FRONT_T, -h, h, z0, z1), front, pm_lac), ("Lip", (0, LIP_T, -h, h, LIP_Z, z0 + 0.001), front, pm_lac),
             ("Floor", (FRONT_T, DR_BACK, -h, h, f0, f1), steel, pm_cab), ("SideL", (FRONT_T, DR_BACK, h - 0.004, h, f1, DR_WALL), steel, pm_cab),
             ("SideR", (FRONT_T, DR_BACK, -h, -h + 0.004, f1, DR_WALL), steel, pm_cab), ("Back", (DR_BACK - 0.004, DR_BACK, -h + 0.004, h - 0.004, f1, DR_WALL), steel, pm_cab)]
    F = FOAM_HALF; xs = [CELL_X - F] + sum([[CELL_X + i * PITCH - HOLE / 2, CELL_X + i * PITCH + HOLE / 2] for i in (-1, 0, 1)], []) + [CELL_X + F]
    ys = [x - CELL_X for x in xs]
    boxes += [("FoamFloor", (xs[0], xs[-1], -F, F, f1, FOAM_Z), foam, pm_foam)]
    boxes += [(f"FoamX{i}", (xs[2 * i], xs[2 * i + 1], -F, F, FOAM_Z, FOAM_TOP), foam, pm_foam) for i in range(4)]      # the strips across,
    boxes += [(f"Foam{i}{k}", (xs[2 * i + 1], xs[2 * i + 2], ys[2 * k], ys[2 * k + 1], FOAM_Z, FOAM_TOP), foam, pm_foam) for i in range(3) for k in range(4)]   # between
    for n, b, look, pm in boxes:
        c = [(b[i] + b[i + 1]) / 2 for i in (0, 2, 4)]; sz = [b[i + 1] - b[i] for i in (0, 2, 4)]
        A.box(PD + "/" + n, c, sz, look, .0004); A.collider_box(PD + f"/{n}Col", c, sz, pm, .0002)
    pin = A.mat("PinGrey", (.45, .48, .52), .6)
    for k in range(16):                                                        # the pins stand at the cells' corners
        x, y = CELL_X + (k % 4 - 1.5) * PITCH, (k // 4 - 1.5) * PITCH
        x, y = min(max(x, xs[0] + 0.004), xs[-1] - 0.004), min(max(y, -F + 0.004), F - 0.004)
        _solid(A, PD + f"/Pin{k:02d}", _prism(_poly(PIN_R, 12), FOAM_TOP - 0.001, PIN_TOP, x, y), pin, pm_foam, offset=.0002)
    A.box(PD + "/FrontPlate", (-0.0002, 0.0, 0.085), (0.0004, 0.070, 0.022), A.mat("NamePlate", (.96, .96, .93), .6), .0001)
    A.box(PD + "/FrontEdge", (-0.0002, 0.0, z0), (0.0004, 2 * h, 0.0012), shade, .0001)
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets([Sdf.Path(p) for p in cols])
    js = UsdPhysics.PrismaticJoint.Define(st, SLIDE_J); js.CreateBody0Rel().SetTargets([ART + "/Base"]); js.CreateBody1Rel().SetTargets([PD])
    js.CreateAxisAttr("X"); js.CreateCollisionEnabledAttr(False)
    js.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLowerLimitAttr(float(-TRAVEL)); js.CreateUpperLimitAttr(0.0005)   # minus how far it is out
    dx = UsdPhysics.DriveAPI.Apply(js.GetPrim(), "linear")
    dx.CreateTypeAttr("force"); dx.CreateStiffnessAttr(0.0); dx.CreateDampingAttr(DAMPING); dx.CreateTargetVelocityAttr(0.0)


def _vial_look(A, P):
    """Amber glass, drawn opaque: a see-through vial would show through the closed drawer in the camera images."""
    glass = A.mat("VialAmber", (.36, .15, .03), .12); paper = A.mat("VialLabel", (.93, .93, .90), .7)
    A.prism(P + "/Body", (0, 0, BODY_H / 2), VIAL_R, BODY_H, glass, 40)
    A.prism(P + "/Band", (0, 0, 0.036), VIAL_R + 0.0002, 0.026, paper, 40)
    A.prism(P + "/Neck", (0, 0, (BODY_H + LIP_Z0) / 2), NECK_R, LIP_Z0 - BODY_H, glass, 32)
    A.prism(P + "/Mouth", (0, 0, (LIP_Z0 + LIP_TOP) / 2 - 0.0002), LIP_R, LIP_TOP - LIP_Z0 - 0.0004, glass, 32)
    A.prism(P + "/Stopper", (0, 0, LIP_TOP - 0.0003), 0.0055, 0.0008, A.mat("StopperGrey", (.35, .36, .38), .8), 24)


def _cap_look(A, P, colour, z):
    """A crimped aluminium cap (its lower edge at z) with a coloured, ribbed disc on top."""
    A.prism(P + "/Shell", (0, 0, z + (CAP_H - 0.0005) / 2), CAP_R, CAP_H - 0.0005, A.mat("CapAlu", (.78, .79, .80), .25, .95), 48)
    A.prism(P + "/Disc", (0, 0, z + CAP_H - 0.0002), CAP_R - 0.0004, 0.0008, A.mat("Cap_" + colour, CAPS[colour], .45), 40)


def add_vials(A, spec):
    """The marked vial and its cap (two rigid bodies: frames at the vial's bottom and at the cap's lower edge), and the
    eight others (each one rigid body with its cap)."""
    pg = A.pmat("vial_glass", .3, .25); pc = A.pmat("cap_alu", CAP_MU, CAP_MU - .02, "min"); x, y, z = spec["vial"]["pos"]
    body = lambda P: (_hull(A, P + "/BodyCol", _prism(_poly(VIAL_R, 32), 0.0, BODY_H), pm=pg), _hull(A, P + "/NeckCol", _prism(_poly(NECK_COL_R, 24), BODY_H, LIP_TOP - 0.0002), pm=pg))   # noqa: E731
    _, V = _part(A, "vial", (x, y, z), 0.0, VIAL_MASS, (0, 0, 0.028), (3e-5, 3e-5, 8e-6), 1.0)
    body(V); _hull(A, V + "/MouthCol", _prism(_poly(LIPTOP_R, 24), LIP_TOP - 0.0002, LIP_TOP), pm=pg)
    _vial_look(A, V)
    _, C = _part(A, "cap", (x, y, z + CAP_Z), 0.0, CAP_MASS, (0, 0, 0.004), (4e-6, 4e-6, 6e-6))
    H = CAP_H - CAP_TOP_T
    _hull(A, C + "/TopCol", _prism(_poly(CAP_R, 32), H, CAP_H), pm=pc)
    _shell(A, C + "/SkirtCol", [(SKIRT_IN, CAP_R, CURL_T), (SKIRT_IN, CAP_R, H)], 24, pm=pc)
    _shell(A, C + "/CurlCol", [(CURL_IN, CAP_R, 0.0), (CURL_IN, CAP_R, CURL_T)], 24, pm=pc)
    _cap_look(A, C, "orange", 0.0)
    cells = [c for k, c in enumerate(spec["box"]["cells_xy_closed"]) if k != spec["vial"]["cell"]]
    for i, (k, c) in enumerate(zip(OTHERS, cells)):
        _, N = _part(A, k, (*c, z), 0.0, VIAL_MASS + CAP_MASS, (0, 0, 0.034), (4e-5, 4e-5, 9e-6), 1.0)
        body(N); _hull(A, N + "/CapCol", _prism(_poly(CAP_R, 24), CAP_Z, CAP_Z + CAP_H), pm=pc)
        _vial_look(A, N); _cap_look(A, N, spec["neighbour_colours"][i], CAP_Z)


def add_block(A, spec):
    """The decapping block (static; its front toward the robot): the base plate the vial stands on, the stop behind it, and
    the fork over its shoulder: two tines either side of the neck, their front ends flared. The sharps bin (static)."""
    x, y = spec["block"]["seat_xy"]; P = ROOT + "/Block"; A.xform(P, (x, y, BT), 0.0)
    alu = A.mat("BlockAlu", (.36, .42, .48), .4, .7); steel = A.mat("ForkSteel", (.80, .81, .83), .2, .95)
    pm = A.pmat("block_alu", .3, .25); z0, z1 = BLOCK_T + FORK_Z[0], BLOCK_T + FORK_Z[1]
    _solid(A, P + "/Base", _box(-0.045, 0.040, -0.024, 0.024, 0.0, BLOCK_T), alu, pm)
    _solid(A, P + "/Stop", _box(STOP_X, 0.040, -0.020, 0.020, BLOCK_T, z1), alu, pm)
    _solid(A, P + "/TineRoot", _box(TINE_IN, STOP_X, -TINE_OUT, TINE_OUT, z0, z1), steel, pm)
    for s in (-1, 1):
        t = lambda xx, a, b: [[xx, s * a, z] for z in (z0, z1)] + [[xx, s * b, z] for z in (z0, z1)]   # noqa: E731
        _solid(A, P + f"/Tine{'NP'[s > 0]}", t(-0.012, TINE_IN, TINE_OUT) + t(TINE_IN, TINE_IN, TINE_OUT), steel, pm)
        _solid(A, P + f"/TineTip{'NP'[s > 0]}", t(-0.020, TINE_OUT - 0.0006, TINE_OUT) + t(-0.012, TINE_IN, TINE_OUT), steel, pm)
    A.prism(P + "/SeatMark", (0.0, 0.0, BLOCK_T + 0.0001), VIAL_R, 0.0002, A.mat("SeatMark", (.75, .78, .80), .5), 32)
    x, y = spec["bin"]["center_xy"]; Bx, By, Bf, Bh = BIN; Q = ROOT + "/Bin"; A.xform(Q, (x, y, BT), 0.0)
    yel = A.mat("SharpsYellow", (.95, .78, .08), .45); pb = A.pmat("bin", .6, .5); t = 0.003
    for n, b in (("Floor", (-Bx / 2, Bx / 2, -By / 2, By / 2, 0, Bf)), ("N", (-Bx / 2, Bx / 2, By / 2 - t, By / 2, Bf, Bh)), ("S", (-Bx / 2, Bx / 2, -By / 2, -By / 2 + t, Bf, Bh)),
                 ("E", (Bx / 2 - t, Bx / 2, -By / 2 + t, By / 2 - t, Bf, Bh)), ("W", (-Bx / 2, -Bx / 2 + t, -By / 2 + t, By / 2 - t, Bf, Bh))):
        _solid(A, Q + "/" + n, _box(*b), yel, pb)
    # the floor is only 3 mm thick, and a cap that falls in moves 4 mm in a physics step: contacts are found 6 mm ahead, and the solid goes on into the bench
    A.collider_box(Q + "/FloorSolid", (0.0, 0.0, Bf / 2 - 0.015), (Bx, By, Bf + 0.030), pb, .005)
    A.box(Q + "/Sign", (0.0, -By / 2 - 0.0002, 0.040), (0.040, 0.0004, 0.026), A.mat("SharpsRed", (.80, .08, .06), .5), .0001)


def swab_pieces():
    """The swab roll's convex pieces, its axis along x, its middle at the origin: two ends (radius 8 mm), a waist (6.5 mm)."""
    ring = lambda x, r: [[x, r * math.cos(2 * math.pi * k / 16 + math.pi / 16), r * math.sin(2 * math.pi * k / 16 + math.pi / 16)] for k in range(16)]   # noqa: E731
    w, e = WAIST_L / 2, SWAB_L / 2
    return [("EndA", ring(-e, SWAB_R) + ring(-w, SWAB_R)), ("Waist", ring(-w, WAIST_R) + ring(w, WAIST_R)), ("EndB", ring(w, SWAB_R) + ring(e, SWAB_R))]


def add_jar(A, spec):
    """The steel jar and the lid mat (static); the lid (its frame at its underside's middle) flush in the jar's rim, its paper
    label a thin collider of its own that no cup seals on; the swab roll on the jar's floor."""
    x, y = spec["jar"]["center_xy"]; P = ROOT + "/Jar"; A.xform(P, (x, y, BT), 0.0)
    steel = A.mat("JarSteel", (.78, .80, .82), .22, .95); inside = A.mat("JarInside", (.60, .62, .64), .4, .8); pm = A.pmat("jar_steel", .3, .25)
    _hull(A, P + "/FloorCol", _prism(_poly(JAR_R, 32), 0.0, JAR_FLOOR), pm=pm); _hull(A, P + "/Floor", _prism(_poly(JAR_R - 0.0005, 48), 0.0, JAR_FLOOR), inside)
    wall = [(BORE_R, JAR_R, JAR_FLOOR), (BORE_R, JAR_R, LEDGE_Z)]; rim = [(RECESS_R, JAR_R, LEDGE_Z), (RECESS_R, JAR_R, JAR_H - 0.002), (RECESS_R + 0.002, JAR_R, JAR_H)]
    for n, prof in (("Wall", wall), ("Rim", rim)):
        _shell(A, P + f"/{n}Col", prof, 32, pm=pm); _shell(A, P + "/" + n, prof, 64, look=steel)
    A.prism(P + "/Foot", (0, 0, 0.004), JAR_R + 0.001, 0.008, A.mat("JarFoot", (.15, .16, .18), .6), 48)
    x2, y2 = spec["mat"]["center_xy"]
    _solid(A, ROOT + "/Mat/Disc", _prism(_poly(MAT_R, 48), BT, BT + MAT_T, x2, y2), A.mat("MatTeal", (.10, .48, .50), .8), A.pmat("silicone", .7, .6))
    i = LID_MASS * LID_R ** 2
    _, L = _part(A, "lid", (x, y, BT + LEDGE_Z), float(spec["lid"]["label_deg"]), LID_MASS, (0, 0, LID_T / 2), (i / 4, i / 4, i / 2))
    pl = A.pmat("lid_steel", .3, .25); e = 0.001
    pts = lambda n: _prism(_poly(LID_R - e, n), 0.0, LID_T) + _prism(_poly(LID_R, n), e, LID_T - e)   # noqa: E731
    _hull(A, L + "/Col", pts(32), pm=pl, offset=.0002); _hull(A, L + "/Body", pts(64), A.mat("LidSteel", (.86, .87, .89), .28, .9))
    x0, ll, lw, lt = LABEL
    A.collider_box(L + "/PaperLabelCol", (x0 + ll / 2, 0.0, LID_T + lt / 2), (ll, lw, lt), pl, .0001)
    A.box(L + "/PaperLabel", (x0 + ll / 2, 0.0, LID_T + lt / 2), (ll, lw, lt), A.mat("Paper", (.97, .96, .90), .9), .0001)
    for k, u in enumerate((0.25, 0.5, 0.75)):                                  # print on the label (visual)
        A.box(L + f"/Print{k}", (x0 + ll * u, 0.0, LID_T + lt + 0.00005), (0.0022, lw * (0.8 - 0.15 * k), 0.0001), A.mat("Ink", (.10, .15, .35), .8), .00001)
    s = spec["swab"]
    _, W = _part(A, "swab", (*s["xy"], BT + JAR_FLOOR + SWAB_R + 0.0002), float(s["lie_deg"]), SWAB_MASS, (0, 0, 0), (3e-6, 4e-6, 4e-6), 2.0)
    # a faint glow of its own: hardly any light reaches the jar's floor in the camera images, and the roll was black on black there
    cotton = A.mat("Cotton", (.97, .97, .95), .95, emissive=(.20, .20, .19)); thread = A.mat("Thread", (.15, .45, .70), .8, emissive=(.03, .10, .16)); ps = A.pmat("cotton", .6, .55)
    for n, p in swab_pieces():
        _solid(A, W + "/" + n, p, thread if n == "Waist" else cotton, ps, offset=.0004)


def kidney(scale=0.0, n=28):
    """The kidney dish's outline in its own frame (its length along y, its hollow side toward -x), grown by `scale` metres."""
    out = []
    for k in range(n):
        t = 2 * math.pi * k / n; u, v = (DISH_A + scale) * math.sin(t), (DISH_B + scale) * math.cos(t)
        out.append([v - DISH_K * (u / DISH_A) ** 2 + DISH_K / 2, u])
    return out


def in_dish(x, y):
    """Is a point (in the dish's frame) inside the dish's floor outline?"""
    u = y / DISH_A
    return bool(abs(u) < 1.0 and abs(x + DISH_K * u * u - DISH_K / 2) < DISH_B * math.sqrt(1.0 - u * u))


def add_tray(A, spec):
    """The tray (static): a steel slab with a rim, on it the vial ring and the kidney dish."""
    x, y = spec["tray"]["center_xy"]; X, Y, T = TRAY; w, h = TRAY_RIM, TRAY_RIM_H; P = ROOT + "/Tray"; A.xform(P, (x, y, BT), 0.0)
    steel = A.mat("TraySteel", (.80, .82, .84), .3, .85); pm = A.pmat("tray_steel", .4, .35); blue = A.mat("DishBlue", (.25, .52, .78), .35); ring = A.mat("RingWhite", (.93, .95, .96), .4)
    for n, b in (("Slab", (-X / 2, X / 2, -Y / 2, Y / 2, 0, T)), ("RimS", (-X / 2, X / 2, -Y / 2, -Y / 2 + w, T, h)), ("RimN", (-X / 2, X / 2, Y / 2 - w, Y / 2, T, h)),
                 ("RimW", (-X / 2, -X / 2 + w, -Y / 2 + w, Y / 2 - w, T, h)), ("RimE", (X / 2 - w, X / 2, -Y / 2 + w, Y / 2 - w, T, h))):
        _solid(A, P + "/" + n, _box(*b), steel, pm)
    R = ROOT + "/VialRing"; A.xform(R, (*spec["ring"]["center_xy"], spec["ring"]["floor_z"]), 0.0)
    prof = [(RING_IN, RING_OUT, 0.0), (RING_IN, RING_OUT, RING_Z[0]), (RING_IN + 0.003, RING_OUT, RING_Z[1])]
    _shell(A, R + "/WallCol", prof, 24, pm=pm); _shell(A, R + "/Wall", prof, 48, look=ring)
    D = ROOT + "/Dish"; A.xform(D, (*spec["dish"]["center_xy"], spec["tray"]["floor_z"]), 0.0)
    a, b, c = kidney(), kidney(0.002), kidney(0.004); n = len(a)
    for k in range(n // 2):                                                     # the floor: convex strips across the kidney
        q = [b[(n // 4 + k) % n], b[(n // 4 + k + 1) % n], b[(n // 4 - k) % n], b[(n // 4 - k - 1) % n]]
        _solid(A, D + f"/Floor{k:02d}", _prism(q, 0.0, DISH_T), blue, pm)
    H = DISH_H - TRAY[2] + 0.010
    for k in range(n):                                                          # the wall, leaning out 2 mm
        m = (k + 1) % n
        _solid(A, D + f"/Wall{k:02d}", [[*a[k], 0], [*a[m], 0], [*b[k], 0], [*b[m], 0], [*b[k], H], [*b[m], H], [*c[k], H], [*c[m], H]], blue, pm)


def build_scene(A, spec, backdrop=True):
    if backdrop:
        add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("WardVinyl", (.58, .66, .68), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_bench(A, spec)
    info = {"station": S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)}
    for f in (add_drawer, add_vials, add_block, add_jar, add_tray):
        f(A, spec)
    return info


def post_build(H, spec):
    """The declared joints on the parts: the drawer's sticking (world -> drawer, breaks at its hidden force) and the crimp
    (marked vial -> cap, switched off by on_contact)."""
    st = H["stage"]; fx, fy = spec["cabinet"]["front_xy"]
    k = UsdPhysics.Joint.Define(st, STICK_J); k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["drawer"])]); kp = k.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(kp, "transX"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0); PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(fx), float(fy), float(BT))); k.CreateLocalRot0Attr(_q(spec["cabinet"]["yaw_deg"]))
    k.CreateBreakForceAttr(float(spec["drawer"]["break_away_N"])); k.CreateBreakTorqueAttr(1.0e4); k.CreateExcludeFromArticulationAttr(True)
    c = UsdPhysics.FixedJoint.Define(st, CRIMP_J); c.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["vial"])]); c.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["cap"])])
    c.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, CAP_Z)); c.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    for jt in (k, c):
        jt.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); jt.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0)); jt.CreateJointEnabledAttr(True)
    k.CreateCollisionEnabledAttr(False); c.CreateCollisionEnabledAttr(False)
    return {"drawer_slide": SLIDE_J, "drawer_stick": STICK_J, "crimp": CRIMP_J}


def add_lights(A, spec):
    rects = [("WardA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1500., 5000.), ("WardB", (1.0, 0.3, 2.9), (1.2, 0.3), 1300., 5000.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 600., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.42, 0.08, 0.9), dome=(HDRI, 400., 60.0))


# ------------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/Cabinet/", "cabinet"), ("/Block/Tine", "fork"), ("/Block/", "block"), ("/Bin/", "bin"), ("/Jar/", "jar"), ("/Mat/", "mat"),
          ("/VialRing/", "ring"), ("/Dish/", "dish"), ("/Tray/", "tray"), ("/Bench/", "bench"))


def name_of(p):
    return next((n for key, n in STATIC if key in p), None)


def _state(env):
    st = getattr(env, "_it", None)
    if st is None:
        st = env._it = {"latched": {}, "pull": deque([0.0] * 12, maxlen=12), "lift": deque([0.0] * 12, maxlen=12), "step": None, "pull_max": 0.0}
    return st


def on_contact_wants(n0, n1):
    return (n0 == "fork" and n1 == "vial") or (n0 == "cap" and n1.startswith(("tool:", "robot:")))


def crimp_pull(st):
    return min(sum(st["pull"]), sum(st["lift"])) / 12.0


def on_contact(env, n0, n1, points, friction=()):
    """Every step: the pull through the crimp = the smaller of the vertical force of the fork's underside on the vial's
    shoulder and that of the tool on the cap (on its lower half, or by friction): neither a press on the cap of a vial that
    stands on the fork nor a vial wedged under the fork by its glass counts. Its mean over 12 steps (50 ms) above the
    hidden force switches the crimp's joint off."""
    st = _state(env); k = env.world.current_time_step_index
    if st["latched"].get("cap_freed"):
        return
    if st["step"] != k:
        gap = 1 if st["step"] is None else min(12, k - st["step"])
        st["pull"].extend([0.0] * gap); st["lift"].extend([0.0] * gap); st["step"] = k
    if n0 == "fork":
        top = env.spec["block"]["seat_z"] + sum(FORK_Z) / 2
        st["pull"][-1] += sum(abs(i[2]) for p, i in points if p[2] < top) * 240.0
    else:
        mid = env.part_state("cap")["pos"][2] + CAP_H / 2
        st["lift"][-1] += (sum(abs(i[2]) for p, i in points if p[2] < mid) + sum(abs(i[2]) for _, i in friction)) * 240.0
    pull = crimp_pull(st); st["pull_max"] = max(st["pull_max"], pull)
    if pull > env.spec["cap"]["pull_N"]:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(CRIMP_J)).GetJointEnabledAttr().Set(False)
        st["latched"]["cap_freed"] = True
        env.event("cap_freed", pull_N=round(pull, 2), label="declared: the crimp let go")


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
    sp = env.spec; g = {}; U = np.array([0.0, 0.0, 1.0])
    pose = {k: (np.asarray(s["pos"], float), _R(s["quat_wxyz"])) for k, s in ((k, env.part_state(k)) for k in PARTS)}
    pd, Rd = pose["drawer"]; f = np.array([*sp["cabinet"]["front_xy"], BT])
    g["drawer"] = {"open": float(Rd[:, 0] @ (f - pd)), "face": pd}
    cells = [c for k, c in enumerate(sp["box"]["cells"]) if k != sp["vial"]["cell"]]; w = [0.0, 0.0, 0.0]
    for k, c in zip(OTHERS, cells):
        p, R = pose[k]; q = Rd.T @ (p - pd)
        w = [max(w[0], math.hypot(q[0] - c[0], q[1] - c[1])), max(w[1], abs(q[2] - FOAM_Z)), max(w[2], _tilt(R))]
    g["others"] = {"off": w[0], "up": w[1], "tilt": w[2]}
    p, R = pose["vial"]; b = sp["block"]; r = sp["ring"]; q = Rd.T @ (p - pd)
    g["vial"] = {"tilt": _tilt(R), "mouth": p + R @ (U * LIP_TOP), "seat_off": _off(p, b["seat_xy"]), "seat_up": float(p[2] - b["seat_z"]),
                 "ring_off": _off(p, r["center_xy"]), "ring_up": float(p[2] - r["floor_z"]),
                 "in_drawer": bool(0.0 < q[0] < DR_BACK and abs(q[1]) < DR_HW and q[2] < FOAM_TOP - 0.004)}
    pc, Rc = pose["cap"]; n = sp["bin"]; m = pc + Rc @ (U * CAP_H / 2); d = R.T @ (pc - p)
    g["cap"] = {"lift": float(d[2] - CAP_Z), "off": bool(d[2] > LIP_TOP or math.hypot(d[0], d[1]) > 0.012), "tilt": _tilt(Rc),
                "bin": (float(m[0] - n["center_xy"][0]), float(m[1] - n["center_xy"][1]), float(m[2] - n["floor_z"]))}
    p, R = pose["lid"]; o = sp["jar"]
    g["lid"] = {"above_ledge": float(p[2] - o["ledge_z"]), "off": _off(p, o["center_xy"]), "tilt": _tilt(R), "top": p + R @ (U * LID_T), "label": R[:, 0],
                "above_mat": float(p[2] - sp["mat"]["top_z"])}
    p, R = pose["swab"]; h = sp["dish"]; q = p - np.array([*h["center_xy"], h["floor_z"]])
    g["swab"] = {"axis": R[:, 0], "in_jar": bool(_off(p, o["center_xy"]) < JAR_R and p[2] < o["ledge_z"]), "dish": (float(q[0]), float(q[1]), float(q[2])),
                 "in_dish": in_dish(q[0], q[1])}
    return g


def extra_state(env):
    """30 Hz, for verify.py (mm, deg, N). Latched: drawer_freed (out 1 mm), cap_freed (the crimp let go), cap_off (it left the
    vial), lid_off (its underside rose 5 mm above the jar's rim), swab_out. The rest is where each part is now."""
    st = _state(env); L = st["latched"]; g = geometry(env); mm = lambda v: round(1000 * v, 2)   # noqa: E731
    d, o, v, c, l, s = (g[k] for k in ("drawer", "others", "vial", "cap", "lid", "swab"))
    for key, on, text in (("drawer_freed", d["open"] > 0.001, "the drawer stops sticking"), ("cap_off", bool(L.get("cap_freed")) and c["off"], "the cap is off the vial"),
                          ("lid_off", l["above_ledge"] > JAR_H - LEDGE_Z + 0.005, "the lid is off the jar"), ("swab_out", not s["in_jar"], "the swab is out of the jar")):
        if on and not L.get(key):
            env.event(key, label=text)
        L[key] = bool(on or L.get(key))
    L.setdefault("cap_freed", False)
    return {**L, "drawer_open_mm": mm(d["open"]), "others_off_mm": mm(o["off"]), "others_up_mm": mm(o["up"]), "others_tilt_deg": round(o["tilt"], 2),
            "vial_tilt_deg": round(v["tilt"], 2), "vial_seat_off_mm": mm(v["seat_off"]), "vial_seat_up_mm": mm(v["seat_up"]),
            "vial_ring_off_mm": mm(v["ring_off"]), "vial_ring_up_mm": mm(v["ring_up"]), "crimp_pull_N": round(crimp_pull(st), 2),
            "cap_lift_mm": mm(c["lift"]), "cap_bin_dx_mm": mm(c["bin"][0]), "cap_bin_dy_mm": mm(c["bin"][1]), "cap_bin_up_mm": mm(c["bin"][2]),
            "lid_above_seat_mm": mm(l["above_ledge"]), "lid_axis_off_mm": mm(l["off"]), "lid_tilt_deg": round(l["tilt"], 2),
            "swab_in_dish_outline": s["in_dish"], "swab_dish_up_mm": mm(s["dish"][2])}


def hud(env):
    try:
        g = geometry(env)
        return f"Measured: drawer {1000 * g['drawer']['open']:.0f} mm out · vial tilted {g['vial']['tilt']:.1f} deg · lid {1000 * g['lid']['above_ledge']:+.0f} mm above its seat"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); N = lambda v, n=5: np.round(np.asarray(v, float), n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": N(s["pos"]), "quat_wxyz": N(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    d, v, c, l, s = (g[k] for k in ("drawer", "vial", "cap", "lid", "swab"))
    objs = {
        "drawer": {**pose("drawer"), "open_m": round(d["open"], 5), "travel_m": TRAVEL, "front_z": N([BT + z for z in FRONT_Z]), "front_thickness_m": FRONT_T,
                   "lip_z": N([BT + LIP_Z, BT + FRONT_Z[0]]), "lip_thickness_m": LIP_T, "floor_underside_z": round(BT + DR_FLOOR[0], 5), "half_width_m": DR_HW,
                   "note": "pos = the middle of its front's face at the bench's height; it slides out along minus the cabinet's x; the lip hangs down along the "
                           "face's lower edge, open behind it; how hard it sticks is not reported"},
        "vial": {**pose("vial"), "body_r_m": VIAL_R, "shoulder_above_bottom_m": BODY_H, "neck_r_m": NECK_R, "height_m": LIP_TOP, "mass_kg": VIAL_MASS, "tilt_deg": round(v["tilt"], 2),
                 "in_drawer": v["in_drawer"], "note": "the vial with the orange cap; pos = the middle of its bottom; what its glass takes is not reported"},
        "cap": {**pose("cap"), "r_m": CAP_R, "height_m": CAP_H, "curl_inner_r_m": CURL_IN, "mass_kg": CAP_MASS, "lift_m": round(c["lift"], 5), "off_the_vial": bool(c["off"]),
                "note": "pos = the middle of its curled lower edge, 12 mm above the vial's shoulder while it is on; smooth (mu 0.15), its top ribbed (no cup seals on it); how hard the crimp holds is not reported"},
        "lid": {**pose("lid"), "top_center_xyz": N(l["top"]), "r_m": LID_R, "thickness_m": LID_T, "mass_kg": LID_MASS, "tilt_deg": round(l["tilt"], 2),
                "label_dir_xy": N(l["label"][:2], 4), "label_from_center_m": [LABEL[0], LABEL[0] + LABEL[1]], "label_width_m": LABEL[2],
                "underside_above_seat_m": round(l["above_ledge"], 5), "underside_above_mat_m": round(l["above_mat"], 5), "off_jar_axis_m": round(l["off"], 5),
                "note": "pos = its underside's middle; flat, flush with the jar's rim while it is on; the paper label lies on the side label_dir_xy points to"},
        "swab": {**pose("swab"), "axis_xyz": N(s["axis"], 4), "length_m": SWAB_L, "end_r_m": SWAB_R, "waist_r_m": WAIST_R, "waist_length_m": WAIST_L, "mass_kg": SWAB_MASS,
                 "in_jar": s["in_jar"], "note": "pos = its middle (the waist); it lies along axis_xyz"},
        **{k: pose(k) for k in OTHERS}}
    b, j, r = sp["block"], sp["jar"], sp["ring"]
    fx = {"cabinet": {**sp["cabinet"], "note": "front_xy = the middle of the closed front's face; its front faces minus its local x"},
          "foam_box": {"cells_xy_with_drawer_closed": sp["box"]["cells_xy_closed"], "pitch_m": PITCH, "top_z": round(BT + FOAM_TOP, 5), "pin_r_m": PIN_R, "pin_top_z": round(BT + PIN_TOP, 5), "vial_bottom_z": sp["box"]["vial_bottom_z"],
                       "note": "divider pins stand at the corners of the cells, between every four vials"},
          "decapping_block": {**b, "fork_z": N([b["seat_z"] + z for z in FORK_Z]), "fork_gap_half_m": TINE_IN, "fork_outer_half_m": TINE_OUT, "fork_front_x": round(b["seat_xy"][0] - 0.020, 5),
                              "base_front_x": round(b["seat_xy"][0] - 0.045, 5), "note": "the vial goes in along +x under the fork, its neck between the tines, until it stands at seat_xy"},
          "sharps_bin": {**sp["bin"], "outside_m": [BIN[0], BIN[1]]},
          "jar": {**j, "bore_r_m": BORE_R, "outer_r_m": JAR_R, "recess_r_m": RECESS_R}, "lid_mat": {**sp["mat"], "r_m": MAT_R},
          "tray": {**sp["tray"], "size_m": [TRAY[0], TRAY[1]], "rim_top_z": round(BT + TRAY_RIM_H, 5)},
          "vial_ring": {**r, "bore_r_m": RING_IN, "top_z": round(r["floor_z"] + RING_Z[1], 5)},
          "kidney_dish": {**sp["dish"], "half_length_y_m": DISH_A, "half_width_x_m": DISH_B, "rim_z": round(sp["tray"]["floor_z"] + DISH_H, 5)},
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
    """The room's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "drawer_front": ((0.24, -0.16, BT + 0.10), (0.60, 0.00, BT + 0.05), 30.0),     # low: the lip under the front
        "drawer_top": ((0.36, 0.00, BT + 0.55), (0.52, 0.00, BT + 0.06), 28.0),        # down into the open drawer
        "block_side": ((0.30, -0.42, BT + 0.16), (0.42, -0.24, BT + 0.07), 27.0),      # the fork, the slot under the cap, the round mark (for every seed)
        "bin": ((0.80, -0.44, BT + 0.38), (0.60, -0.29, BT + 0.02), 28.0),
        "jar_top": ((0.27, 0.40, BT + 0.72), (0.24, 0.43, BT + 0.08), 34.0),           # down the jar's bore
        "tray": ((0.70, 0.12, BT + 0.45), (0.50, 0.37, BT + 0.02), 28.0),
    }
