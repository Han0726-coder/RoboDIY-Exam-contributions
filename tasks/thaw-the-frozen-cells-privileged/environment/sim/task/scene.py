"""Scene module of the RoboDIY Exam task thaw-the-frozen-cells.

Thaw the frozen cells and make their dish ready: six small jobs at one cell-culture bench. Every station is the mechanism
of an earlier laboratory task, on one bench (top z = 0.80, robot base on a riser plate at z = 0.812; metres, Z up):
  * a liquid-nitrogen dewar (static, 250 mm tall) closed by a heavy flush stopper whose only handle is a T-slot; its seal
    and its weight are hidden; beside it a rubber mat for the stopper;
  * in the dewar, 105 mm under its rim, three snap-cap cryo tubes in a ring in an aluminium insert; one, at a random place
    and turned some way, has a red lid (the marked one); frost holds it in its well (hidden);
  * a thaw block (static): 4 x 5 wells, all full but one in the back column; the marked tube goes there, and its lid is
    opened there: a thin tab, a 4 mm gap in front of it, a latch that pops at a hidden force;
  * a covered water bath (static): three flasks of medium in spring clamps (hold hidden) under a cover with one opening
    over the middle one; a cork mat for it;
  * a glass petri dish on a silicone mat, its lid stuck (pull and twist hidden); a free place on the bench beside it.
Everything a part or a tool can touch is a real PhysX collider; the room, the water, the medium and the agar are visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  Seal       D6 world -> stopper: rotations locked, a capped velocity drive along z (cap = the hidden seal); 20 mm up the
             runtime hook lowers its break force and torque: the stopper is free (and lies loose when it is put back);
  Frost      D6 world -> tube: height and uprightness locked, breaks at the hidden force;
  LidHinge   revolute tube -> tube lid at the rim's back edge, 0 to 110 deg;
  LidLatch   D6 tube -> tube lid that locks only the turn about the hinge; the runtime hook switches it off once a tool
             has pushed the tab up with more than the hidden pop force for 4 steps (17 ms) running;
  SnugN      D6 world -> tube (turns locked, z free down only, so that only a pull up loads it), off until the runtime hook
             places it at the tube's pose and switches it on when the tube stands seated and still in the block's free well
             (a snug fit); breaks at 20 N (four of them: the tube can be taken out and seated again);
  Clamp      D6 world -> flask: all locked but the height, which is a spring that only a pull up loads (10 N/mm); breaks at the
             hidden hold (on top of the flask's weight, 3.4 N; no torque limit);
  DishSeal   D6 dish -> dish lid, which lies on the dish's rim: all locked but the turn (0.3 mm of play sideways; z free
             down only, so that a press loads the dish and only a pull up loads the joint), breaks at the hidden pull; switched off by the hook once
             the lid has turned 2 deg;
  DishTwist  D6 dish -> dish lid: only the turn locked, breaks at the hidden twist.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "thaw-the-frozen-cells"
TITLE = "Thaw the frozen cells: dewar, cryo tube, warm medium and dish"
GOAL = ("Get the frozen cells ready for plating: move the red-lidded cryo tube from the dewar into the thaw block and open its lid there, "
        "close the dewar again, stand the middle flask of warm medium on the cork mat, and lay the petri dish's lid beside the dish.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 230000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · seal, frost, latch, snug fit, clamp, stuck lid = declared joints (holds hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: the stopper's weight and seal, the frost, the lid's latch, the clamp, how the dish lid sticks."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.12, -0.95, 1.66), (0.38, 0.05, 0.90), 28.0)
PIP_OFF = (0.12, -0.15, 0.10)
PIP_FOCAL = 42.0
PP = ROOT + "/Parts/"
PARTS = {k: PP + n for k, n in (("stopper", "Stopper"), ("cryotube", "CryoTube"), ("snaplid", "SnapLid"), ("flask", "Flask"),
                                ("dish", "Dish"), ("platelid", "PlateLid"))}
SEALABLE = {k: k == "platelid" for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SEAL_J, FROST_J, HINGE_J, LATCH_J, SNUG_J, CLAMP_J, DSEAL_J, DTWIST_J = (
    ROOT + "/Mech/" + n for n in ("Seal", "Frost", "LidHinge", "LidLatch", "Snug", "Clamp", "DishSeal", "DishTwist"))
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# ---- the dewar and its stopper
DEWAR_R, DEWAR_H, COLLAR_R, DEWAR_TOP = 0.100, 0.220, 0.075, 0.250   # the body: radius, height; the collar's radius; the rim
RECESS_R, RECESS_D, BORE_R = 0.062, 0.015, 0.0515                    # the recess the cap sits in; the bore under it
CAP_R, CAP_H, PLUG_R, PLUG_H, PLUG_TIP = 0.060, 0.015, 0.050, 0.040, (0.040, 0.015)   # cap (flush), plug, its tapered end: radius, tall
PLATE_T, SLOT, CHAMBER_R, CHAMBER_D = 0.004, (0.012, 0.030), 0.017, 0.009   # the T-slot (across, along), the chamber under it
STOP_MU, STOP_MASS, SEAL = 0.4, (0.8, 1.1), (10.0, 16.0)              # mass (kg; hidden), the seal on top of it (N; hidden)
SEAL_FREE = 0.020                             # the seal lets go this far up
RUBBER = (0.160, 0.160, 0.005)                # the rubber mat
INSERT_Z = 0.145                              # the insert's top above the bench
RING_R = 0.026                                # its three wells round the dewar's axis
# ---- the cryo tubes (frame: the middle of the bottom) and their lids (frame: the middle of the underside)
TUBE_R, TIP_R, TIP_H, TUBE_L = 0.0045, 0.0025, 0.005, 0.043          # body radius; the tapered bottom; bottom to the rim's underside
RIM_R, RIM_T = 0.0060, 0.0010
LID_R, LID_T, TAB = 0.0060, 0.0020, (0.003, 0.005, 0.0008)           # a lid; its tab: beyond the lid's edge (-x), wide (y), thick
NECK_UP = 0.010                               # seated, the rim's underside this far above the well's mouth
WELL_R = 0.0051                               # the wells of the insert and of the block
OPEN_MAX = 110.0                              # the hinge's stop (deg)
TUBE_MASS, SLID_MASS, TUBE_MU = 0.030, 0.005, 0.35
FROST, POP = (1.5, 4.0), (2.0, 5.0)           # the frost's hold, the latch's pop force at the tab's middle (N; hidden)
R_TAB = 2 * LID_R + TAB[0] / 2                # the tab's middle from the hinge
SNUG_N, SNUGS = 20.0, 4                       # the snug fit in the block (N); how many times it can be made
# ---- the thaw block
COLS, ROWS, PX, PY = 4, 5, 0.016, 0.020       # columns along x, rows along y; pitches (gaps between rims: 4 mm and 8 mm)
BLOCK_H = 0.040
# ---- the bath and the flasks
TANK = (0.160, 0.270, 0.250, 0.012, 0.020)    # inside x, y, deep; walls; the base under the floor
COVER_T, OPENING = 0.004, (0.130, 0.105)      # the cover on the rim; its opening over the middle flask (x, y)
WATER, FPITCH = 0.050, 0.085                  # the water's depth; the flasks along y
FB_R, F_CONE, F_NECK_R, F_TOP, F_LIP = 0.040, 0.085, 0.016, 0.126, (0.019, 0.004)
F_MASS, F_MU = 0.35, 0.30
HOLD = (6.0, 10.0)                            # the clamp's hold (N; hidden)
CLAMP_K = 1.0e4                               # the clamp's spring (N/m): it gives 0.6 to 1 mm before it lets go
CORK = (0.060, 0.008)                         # the cork mat: radius, thick
# ---- the petri dish
DISH_R, DISH_WALL, DISH_H, DISH_BASE, DISH_MASS = 0.045, 0.0015, 0.014, 0.002, 0.15
PL_R, PL_SKIRT_T, PL_TOP_T, PL_SKIRT, PL_MASS = 0.0475, 0.001, 0.0015, 0.010, 0.025
SILICONE = (0.150, 0.003)                     # the mat under the dish: side, thick
PULL, TWIST = (8.0, 14.0), (0.035, 0.055)     # how the lid sticks (N, N m; hidden)
SLIP = 0.0003                                 # the stuck lid gives this much sideways: a hand that turns it is never quite centred
TURN_FREE = 2.0                               # turned this far on the dish (deg), the lid has let go


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    at = lambda x, y, s: (x + j(s), y + j(s))   # noqa: E731
    u = lambda r: float(rng.uniform(*r))      # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    dx, dy = at(0.57, 0.07, 0.010); slot = j(25.0)                    # the dewar, the way its slot points
    rx, ry = at(0.33, 0.17, 0.008)                                    # the rubber mat
    ring, k, turn = u((0.0, 120.0)), int(rng.integers(0, 3)), j(40.0)   # the insert's turn, the marked tube's place and turn
    bx, by = at(0.42, -0.17, 0.010); row = int(rng.integers(1, ROWS - 1))   # the block, its free well (back column)
    wx, wy = at(0.33, 0.47, 0.008)                                    # the bath
    cx, cy = at(0.55, 0.34, 0.010)                                    # the cork mat
    px, py = at(0.55, -0.33, 0.010)                                   # the petri dish
    mass, seal, frost, pop, hold, pull, twist = (u(r) for r in (STOP_MASS, SEAL, FROST, POP, HOLD, PULL, TWIST))   # hidden
    top = BT + DEWAR_TOP; mouth = BT + INSERT_Z; bmouth = BT + BLOCK_H; floor = BT + TANK[4]; rim = floor + TANK[2]
    ins = [[dx + RING_R * math.cos(math.radians(ring + 120 * i)), dy + RING_R * math.sin(math.radians(ring + 120 * i))] for i in range(3)]
    wells = [[bx + (c - (COLS - 1) / 2) * PX, by + (r - (ROWS - 1) / 2) * PY] for r in range(ROWS) for c in range(COLS)]
    free = row * COLS + COLS - 1; bottom = NECK_UP - TUBE_L          # a seated tube's bottom, from its well's mouth
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(rim + COVER_T + 0.02, 5),
        "dewar": {"center_xy": r5([dx, dy]), "top_z": round(top, 5), "insert_top_z": round(mouth, 5)},
        "stopper": {"yaw_deg": round(slot, 3), "mass": round(mass, 4), "seal_N": round(seal, 3)},
        "rubber_mat": {"center_xy": r5([rx, ry]), "size": list(RUBBER), "top_z": round(BT + RUBBER[2], 5)},
        "insert": {"wells_xy": [r5(w) for w in ins], "marked": k, "turns_deg": [round(ring + 120 * i, 2) for i in range(3)]},
        "tube": {"pos": r5([*ins[k], mouth + bottom]), "yaw_deg": round(turn, 3), "frost_N": round(frost, 3), "pop_N": round(pop, 3)},
        "block": {"center_xy": r5([bx, by]), "wells_xy": [r5(w) for w in wells], "free": free, "free_xy": r5(wells[free]), "row": row,
                  "top_z": round(bmouth, 5), "seat_z": round(bmouth + bottom, 5), "size": [round(COLS * PX + 0.012, 4), round(ROWS * PY + 0.012, 4), BLOCK_H]},
        "bath": {"center_xy": r5([wx, wy]), "floor_z": round(floor, 5), "rim_z": round(rim, 5), "cover_top_z": round(rim + COVER_T, 5), "water_z": round(floor + WATER, 5)},
        "flask": {"pos": r5([wx, wy, floor]), "hold_N": round(hold, 3)}, "others_xy": [r5([wx, wy - FPITCH]), r5([wx, wy + FPITCH])],
        "cork_mat": {"center_xy": r5([cx, cy]), "r": CORK[0], "top_z": round(BT + CORK[1], 5)},
        "dish": {"center_xy": r5([px, py]), "mat_top_z": round(BT + SILICONE[1], 5)},
        "platelid": {"pull_N": round(pull, 3), "twist_Nm": round(twist, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["stopper.mass (how heavy the dewar's stopper is)", "stopper.seal_N (how hard its seal holds)", "tube.frost_N (how hard the frost holds the marked tube)",
                   "tube.pop_N (how hard the tab must be pushed up for the tube's lid to pop)", "flask.hold_N (how hard the clamp holds the flask)",
                   "platelid.pull_N, platelid.twist_Nm (how hard the petri dish's lid sticks, pulled and turned)"],
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- geometry helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _cone(prof, n, cx=0.0, cy=0.0):
    """The points of a convex solid of revolution: prof = [(r, z), ...]."""
    return [[cx + x, cy + y, z] for r, z in prof for x, y in _poly(r, n)]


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
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top.
    Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            _hull(A, path + f"{k:02d}_{m}", [[cx + r * math.cos(a), cy + r * math.sin(a), z] for ri, ro, z in (prof[m], prof[m + 1])
                                             for a in (a0, a1) for r in ((ri * c if pm is not None else ri), ro)], look=look, pm=pm, offset=offset)


def _ring(A, path, ri, ro, z0, z1, n, pm, look, cx=0.0, cy=0.0, offset=0.0003):
    """A plain ring, seen as it collides."""
    prof = [(ri, ro, z0), (ri, ro, z1)]
    _shell(A, path + "Col", prof, n, pm=pm, cx=cx, cy=cy, offset=offset); _shell(A, path, prof, 48, look=look, cx=cx, cy=cy)


def _slab(A, path, c, sz, look, pm, bevel=.002):
    A.box(path, c, sz, look, bevel); A.collider_box(path + "Col", c, sz, pm, .0004)


def _part(A, name, pos, yaw, mass, com=None, inertia=None, ang_damp=None):
    """A workpiece: a rigid body with its mass properties."""
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in pos), yaw, mass); m = UsdPhysics.MassAPI(prim)
    if com is not None:
        m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com]))
    if inertia is not None:
        m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    if ang_damp is not None:
        PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(ang_damp)
    return PARTS[name]


# ------------------------------------------------------------------------------------------------------ the stations
def tube_pieces():
    """A cryo tube's convex pieces (frame: the middle of its bottom): the body with its tapered bottom, the rim."""
    return [("Body", _cone([(TIP_R, 0.0), (TUBE_R, TIP_H), (TUBE_R, TUBE_L)], 20)), ("Rim", _prism(_poly(RIM_R, 20), TUBE_L, TUBE_L + RIM_T))]


def lid_pieces():
    """A lid's convex pieces (frame: the middle of its underside; its tab toward -x)."""
    x0, x1, w = -LID_R - TAB[0], -LID_R + 0.0006, TAB[1] / 2
    return [("Disc", _prism(_poly(LID_R, 20), 0.0, LID_T)), ("Tab", [[x, y, z] for x in (x0, x1) for y in (-w, w) for z in (0.0, TAB[2])])]


def add_static_tube(A, P, xy, bottom_z, yaw, lid_look, pm):
    """A neighbour: a closed tube that does not move."""
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw)); pp = A.mat("TubePP", (.88, .90, .88), .25)
    for dz, look, pieces in ((bottom_z, pp, tube_pieces()), (bottom_z + TUBE_L + RIM_T, lid_look, lid_pieces())):
        for n, pts in pieces:
            _solid(A, P + "/" + n, [[xy[0] + c * x - s * y, xy[1] + s * x + c * y, dz + z] for x, y, z in pts], look, pm, .0002)


def add_dewar(A, spec):
    """The dewar (static: its body, the bore, the collar's recess, the insert with its three wells and two of its tubes), the
    rubber mat (static), the stopper (a rigid body, its frame at the middle of its cap's top)."""
    dx, dy = spec["dewar"]["center_xy"]; P = ROOT + "/Dewar"
    alu = A.mat("DewarAluminium", (.78, .80, .82), .3, .9); dark = A.mat("DewarDarkGrey", (.18, .19, .21), .45, .3)
    inner = A.mat("DewarInside", (.62, .66, .70), .5, .4); ins = A.mat("InsertAlu", (.55, .60, .68), .45, .7)
    pm = A.pmat("dewar_alu", .4, .35); at = dict(cx=dx, cy=dy); seat = BT + INSERT_Z + NECK_UP - TUBE_L
    _solid(A, P + "/Base", _prism(_poly(DEWAR_R, 32), BT, seat, dx, dy), alu, pm)
    _ring(A, P + "/Wall", BORE_R, DEWAR_R, seat, BT + DEWAR_H, 32, pm, alu, **at)
    _ring(A, P + "/Neck", BORE_R, COLLAR_R, BT + DEWAR_H, BT + DEWAR_TOP - RECESS_D, 32, pm, dark, **at)
    _ring(A, P + "/Collar", RECESS_R, COLLAR_R, BT + DEWAR_TOP - RECESS_D, BT + DEWAR_TOP, 32, pm, dark, **at)
    _shell(A, P + "/Lining", [(BORE_R - 0.0003, BORE_R, BT + INSERT_Z), (BORE_R - 0.0003, BORE_R, BT + DEWAR_TOP - RECESS_D)], 48, look=inner, **at)
    A.box(P + "/Label", (dx - DEWAR_R + 0.001, dy, BT + 0.15), (0.002, 0.08, 0.05), A.mat("LN2Label", (.95, .85, .10), .5), .0005)
    # the insert: the marked tube's well is open, the two others are filled by their (static) tubes
    I = ROOT + "/Insert"; m = spec["insert"]["marked"]; mx, my = spec["insert"]["wells_xy"][m]; blue = A.mat("LidBlue", (.15, .32, .72), .4)
    _shell(A, I + "/WellCol", [(WELL_R, 0.070, seat), (WELL_R, 0.070, BT + INSERT_Z)], 16, pm=pm, cx=mx, cy=my, offset=.0002)
    A.prism(I + "/Plate", (dx, dy, BT + INSERT_Z - 0.002), BORE_R - 0.0002, 0.004, ins, 48)
    for i, (x, y) in enumerate(spec["insert"]["wells_xy"]):
        A.prism(I + f"/Mouth{i}", (x, y, BT + INSERT_Z + 0.0001), WELL_R, 0.0003, A.mat("WellDark", (.05, .06, .08), .7), 24)
        if i != m:
            add_static_tube(A, ROOT + f"/DewarTubes/T{i}", (x, y), seat, spec["insert"]["turns_deg"][i], blue, A.pmat("tube_pp", TUBE_MU, TUBE_MU - .05))
    x, y = spec["rubber_mat"]["center_xy"]
    _slab(A, ROOT + "/RubberMat/Pad", (x, y, BT + RUBBER[2] / 2), RUBBER, A.mat("RubberMat", (.12, .13, .14), .9), A.pmat("rubber_mat", .8, .7))
    # the stopper: the plate round the slot (four pieces), the ring round the chamber, the cap's floor, the plug
    s = spec["stopper"]; cap = A.mat("StopperBlue", (.12, .22, .45), .6, .1); ps = A.pmat("stopper_pp", STOP_MU, STOP_MU)
    L = _part(A, "stopper", (dx, dy, BT + DEWAR_TOP), float(s["yaw_deg"]), float(s["mass"]))
    sx, sy = SLOT[0] / 2, SLOT[1] / 2; ring = _poly(CAP_R, 48); cx_, cy_ = math.sqrt(CAP_R ** 2 - sy ** 2), sy + 0.004
    for sg, n in ((1, "P"), (-1, "N")):
        end = [[x, sg * abs(y)] for x, y in ring if y >= sy] + [[-cx_, sg * sy], [cx_, sg * sy]]
        side = [[sg * abs(x), y] for x, y in ring if x >= sx and abs(y) <= cy_] + [[sg * sx, -cy_], [sg * sx, cy_]]
        for k, poly in (("End", end), ("Side", side)):
            h = A.hull(L + f"/Plate{k}{n}", _prism(poly, -PLATE_T, 0.0), cap); A.make_collider(h, ps, .0004)
    zc = -PLATE_T - CHAMBER_D
    _shell(A, L + "/ChamberCol", [(CHAMBER_R, CAP_R, zc), (CHAMBER_R, CAP_R, -PLATE_T)], 20, pm=ps, offset=.0004)
    _shell(A, L + "/Chamber", [(CHAMBER_R, CAP_R, zc), (CHAMBER_R, CAP_R, -PLATE_T)], 48, look=cap)
    _solid(A, L + "/Floor", _prism(_poly(CAP_R, 32), -CAP_H, zc), A.mat("ChamberFloor", (.05, .06, .09), .6), ps, .0004)
    _solid(A, L + "/Plug", _cone([(PLUG_R, -CAP_H), (PLUG_R, -CAP_H - PLUG_H + PLUG_TIP[1]), (PLUG_TIP[0], -CAP_H - PLUG_H)], 32), A.mat("PlugFoam", (.85, .86, .84), .7), ps, .0004)
    A.box(L + "/GripMark", (0.0, sy + 0.012, 0.0002), (0.004, 0.010, 0.0004), A.mat("MarkWhite", (.9, .9, .9), .5), .0001)


def add_tube(A, spec):
    """The marked tube (a rigid body, its frame at the middle of its bottom) and its red lid (a rigid body, its frame at the
    middle of its underside), on the declared hinge and latch (post_build)."""
    t = spec["tube"]; x, y, z = t["pos"]; yaw = float(t["yaw_deg"]); pm = A.pmat("tube_pp", TUBE_MU, TUBE_MU - .05)
    pp = A.mat("TubeMarked", (.94, .88, .82), .25); red = A.mat("LidRed", (.80, .10, .08), .4)
    T = _part(A, "cryotube", (x, y, z), yaw, TUBE_MASS, (0, 0, 0.022), (1e-5, 1e-5, 2e-6), 1.0)
    for n, pts in tube_pieces():
        _solid(A, T + "/" + n, pts, pp, pm, .0002)
    A.box(T + "/Strap", (RIM_R + 0.0006, 0.0, TUBE_L + RIM_T - 0.0015), (0.0012, 0.0030, 0.0035), red, .0002)
    L = _part(A, "snaplid", (x, y, z + TUBE_L + RIM_T), yaw, SLID_MASS, (0, 0, LID_T / 2), (1e-6, 1e-6, 1e-6))
    for n, pts in lid_pieces():
        _solid(A, L + "/" + n, pts, red, pm, .0002)


def add_block(A, spec):
    """The thaw block (static) with 19 closed tubes that do not move and one free well in its back column."""
    b = spec["block"]; bx, by = b["center_xy"]; W, D, H = b["size"]; fx, fy = b["free_xy"]; P = ROOT + "/ThawBlock"
    alu = A.mat("BlockAlu", (.70, .72, .74), .35, .85); dark = A.mat("WellDark", (.05, .06, .08), .7); white = A.mat("LidWhite", (.90, .90, .86), .35)
    pm = A.pmat("block_alu", .3, .25); q = 0.0078; ps = b["seat_z"]; top = b["top_z"]   # q: half the square hole round the free well
    x0, x1, y0, y1 = bx - W / 2, bx + W / 2, by - D / 2, by + D / 2
    for n, (xa, xb, ya, yb, za) in {"Front": (x0, fx - q, y0, y1, BT), "Back": (fx + q, x1, y0, y1, BT), "Right": (fx - q, fx + q, y0, fy - q, BT),
                                    "Left": (fx - q, fx + q, fy + q, y1, BT), "Under": (fx - q, fx + q, fy - q, fy + q, None)}.items():
        zb = ps if za is None else top
        _slab(A, P + "/" + n, ((xa + xb) / 2, (ya + yb) / 2, (BT + zb) / 2), (xb - xa, yb - ya, zb - BT), alu, pm, .0)
    prof = [(WELL_R, 0.0112, ps), (WELL_R, 0.0112, top - 0.0004)]
    _shell(A, P + "/WellCol", prof, 16, pm=pm, cx=fx, cy=fy, offset=.0002)
    _shell(A, P + "/WellVis", [(WELL_R, 0.0079, ps), (WELL_R, 0.0079, top + 0.0001)], 32, look=dark, cx=fx, cy=fy)
    A.box(P + "/Display", (x0 - 0.0004, by, BT + 0.024), (0.001, 0.050, 0.018), A.mat("BlockLED", (.05, .4, .2), .3, 0, emissive=(.4, 5., 1.5)), .0002)
    for k, xy in enumerate(b["wells_xy"]):
        if k != b["free"]:
            A.prism(P + f"/Mouth{k:02d}", (*xy, top + 0.0001), WELL_R + 0.0008, 0.0003, dark, 20)
            add_static_tube(A, ROOT + f"/BlockTubes/T{k:02d}", xy, ps, 0.0, white, A.pmat("tube_pp", TUBE_MU, TUBE_MU - .05))


def flask_pieces():
    """A flask's convex pieces (frame: the middle of its base): the cone, the neck, the lip."""
    return [("Cone", _cone([(FB_R, 0.0), (F_NECK_R, F_CONE)], 32)), ("Neck", _prism(_poly(F_NECK_R, 24), F_CONE, F_TOP)),
            ("Lip", _prism(_poly(F_LIP[0], 24), F_TOP, F_TOP + F_LIP[1]))]


def add_bath(A, spec):
    """The water bath (static: base, walls, the cover round its opening, two flasks), the cork mat (static), the middle flask
    (a rigid body)."""
    b = spec["bath"]; bx, by = b["center_xy"]; floor, rim = b["floor_z"], b["rim_z"]; X, Y, D, W, Bh = TANK; P = ROOT + "/Bath"
    shell = A.mat("BathShell", (.86, .87, .88), .4, .3); steel = A.mat("BathSteel", (.74, .75, .77), .25, .9); pm = A.pmat("bath_steel", .45, .4)
    _slab(A, P + "/Base", (bx, by, BT + Bh / 2), (X + 2 * W, Y + 2 * W, Bh), shell, pm)
    ox, oy = OPENING; ex, ey = X / 2 + W, Y / 2 + W; zc = rim + COVER_T / 2
    for n, c, sz, m in (("WallXm", (bx - X / 2 - W / 2, by, floor + D / 2), (W, Y + 2 * W, D), shell), ("WallXp", (bx + X / 2 + W / 2, by, floor + D / 2), (W, Y + 2 * W, D), shell),
                        ("WallYm", (bx, by - Y / 2 - W / 2, floor + D / 2), (X, W, D), shell), ("WallYp", (bx, by + Y / 2 + W / 2, floor + D / 2), (X, W, D), shell),
                        ("CoverXm", (bx - (ex + ox / 2) / 2, by, zc), (ex - ox / 2, 2 * ey, COVER_T), steel), ("CoverXp", (bx + (ex + ox / 2) / 2, by, zc), (ex - ox / 2, 2 * ey, COVER_T), steel),
                        ("CoverYm", (bx, by - (ey + oy / 2) / 2, zc), (ox, ey - oy / 2, COVER_T), steel), ("CoverYp", (bx, by + (ey + oy / 2) / 2, zc), (ox, ey - oy / 2, COVER_T), steel)):
        _slab(A, P + "/" + n, c, sz, m, pm, .001)
    A.box(P + "/Water", (bx, by, b["water_z"] - 0.001), (X - 0.002, Y - 0.002, 0.002), A.mat("BathWater", (.45, .68, .80), .06), .0005)
    A.box(P + "/Display", (bx - ex - 0.0005, by - 0.03, BT + 0.14), (0.001, 0.05, 0.022), A.mat("BathLED", (.05, .4, .2), .3, 0, emissive=(.4, 5., 1.5)), .0005)
    glass = A.mat("FlaskGlass", (.80, .88, .90), .12); medium = A.mat("Medium", (.90, .34, .36), .15)
    clamp = A.mat("ClampSteel", (.70, .71, .73), .3, .9)
    # the medium shows as a band just outside the cone
    fill = lambda Q, x, y, z: A.prism(Q + "/Medium", (x, y, z + 0.030), FB_R + 0.0003, 0.060, medium, 48, r_top=FB_R + 0.0003 - 0.060 * (FB_R - F_NECK_R) / F_CONE)   # noqa: E731
    for k, (x, y) in enumerate(spec["others_xy"]):
        Q = ROOT + f"/BathFlasks/F{k}"; fill(Q, x, y, floor)
        for n, pts in flask_pieces():
            _solid(A, Q + "/" + n, [[x + p[0], y + p[1], floor + p[2]] for p in pts], glass, pm)
    for k, (x, y) in enumerate([b["center_xy"]] + list(spec["others_xy"])):
        _shell(A, P + f"/Clamp{k}", [(FB_R + 0.0005, FB_R + 0.002, floor), (FB_R - 0.004, FB_R - 0.0025, floor + 0.012)], 24, look=clamp, cx=x, cy=y)
    x, y = spec["cork_mat"]["center_xy"]
    _solid(A, ROOT + "/CorkMat/Disc", _prism(_poly(CORK[0], 48), BT, BT + CORK[1], x, y), A.mat("CorkMat", (.62, .45, .28), .9), A.pmat("cork", .7, .6))
    F = _part(A, "flask", spec["flask"]["pos"], 0.0, F_MASS, ang_damp=0.5); fill(F, 0.0, 0.0, 0.0)
    for n, pts in flask_pieces():
        _solid(A, F + "/" + n, pts, glass, A.pmat("flask_glass", F_MU, F_MU - 0.05))
    A.prism(F + "/Band", (0.0, 0.0, F_TOP - 0.006), F_NECK_R + 0.0006, 0.008, A.mat("FlaskBand", (.95, .45, .05), .5), 24)


def add_dish(A, spec):
    """The silicone mat (static), the petri dish and its lid (rigid bodies; the lid lies on the dish's rim, stuck by the declared joints)."""
    dx, dy = spec["dish"]["center_xy"]; z0 = spec["dish"]["mat_top_z"]
    glass = A.mat("DishGlass", (.86, .92, .94), .05, opacity=0.35); lidglass = A.mat("LidGlass", (.88, .93, .95), .05, opacity=0.28)
    pg = A.pmat("dish_glass", .5, .45)
    _slab(A, ROOT + "/SiliconeMat/Pad", (dx, dy, BT + SILICONE[1] / 2), (SILICONE[0], SILICONE[0], SILICONE[1]), A.mat("SiliconeMat", (.30, .55, .62), .8), A.pmat("silicone", 1.2, 1.1), .001)
    D = _part(A, "dish", (dx, dy, z0), 0.0, DISH_MASS)
    _solid(A, D + "/Base", _prism(_poly(DISH_R, 32), 0.0, DISH_BASE), glass, A.pmat("dish_on_silicone", 1.2, 1.1))
    _ring(A, D + "/Wall", DISH_R - DISH_WALL, DISH_R, DISH_BASE, DISH_H, 24, pg, glass)
    A.prism(D + "/Agar", (0, 0, DISH_BASE + 0.003), DISH_R - DISH_WALL - 0.0002, 0.006, A.mat("Agar", (.86, .62, .22), .25), 48)
    L = _part(A, "platelid", (dx, dy, z0 + DISH_H), 0.0, PL_MASS)
    _solid(A, L + "/Top", _prism(_poly(PL_R, 32), 0.0, PL_TOP_T), lidglass, pg)
    _ring(A, L + "/Skirt", PL_R - PL_SKIRT_T, PL_R, PL_TOP_T - PL_SKIRT, 0.0, 24, pg, lidglass)
    A.box(L + "/WriteOn", (0.030, 0.0, PL_TOP_T + 0.0001), (0.014, 0.012, 0.0002), A.mat("PlateNote", (.97, .97, .95), .6), .0001)


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    for f in (add_dewar, add_tube, add_block, add_bath, add_dish):
        f(A, spec)
    return info


def _joint(stage, path, part, pos0, yaw0=0.0, body0=None, pos1=(0.0, 0.0, 0.0), kind=UsdPhysics.Joint, locked_t=(), locked_r=(), force=1.0e4, torque=1.0e4, collide=False, on=True):
    """A declared joint body0 (or the world) -> part; locked_t / locked_r: the axes a D6 joint locks (low > high locks a turn)."""
    k = kind.Define(stage, path); a = math.radians(yaw0) / 2; p = k.GetPrim()
    if body0:
        k.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[body0])])
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos0])); k.CreateLocalRot0Attr().Set(Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a)))
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(*[float(v) for v in pos1])); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    for axes, lo, hi in ((locked_t, 0.0, 0.0), (locked_r, 1.0, -1.0)):
        for ax in axes:
            la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(lo); la.CreateHighAttr(hi)
    PhysxSchema.PhysxJointAPI.Apply(p)
    k.CreateBreakForceAttr(float(force)); k.CreateBreakTorqueAttr(float(torque)); k.CreateCollisionEnabledAttr(bool(collide)); k.CreateJointEnabledAttr(bool(on))
    return k


def post_build(H, spec):
    """The declared mechanisms (see the module's first lines)."""
    st = H["stage"]; UsdGeom.Scope.Define(st, ROOT + "/Mech"); RXY = ("rotX", "rotY")
    k = _joint(st, SEAL_J, "stopper", (*spec["dewar"]["center_xy"], spec["dewar"]["top_z"]), spec["stopper"]["yaw_deg"], locked_r=("rotX", "rotY", "rotZ"))
    dr = UsdPhysics.DriveAPI.Apply(k.GetPrim(), "transZ")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(1.0e4); dr.CreateTargetVelocityAttr(0.0); dr.CreateMaxForceAttr(float(spec["stopper"]["seal_N"]))
    t = spec["tube"]
    _joint(st, FROST_J, "cryotube", t["pos"], t["yaw_deg"], locked_t=("transZ",), locked_r=RXY, force=t["frost_N"])
    hinge = (LID_R, 0.0, TUBE_L + RIM_T)
    h = _joint(st, HINGE_J, "snaplid", hinge, body0="cryotube", pos1=(LID_R, 0.0, 0.0), kind=UsdPhysics.RevoluteJoint)
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(OPEN_MAX)
    _joint(st, LATCH_J, "snaplid", hinge, body0="cryotube", pos1=(LID_R, 0.0, 0.0), locked_r=("rotY",))
    f = spec["flask"]
    # No torque limit: PhysX takes the torque of a joint to the world about the world's origin; hold x 50 mm broke it before the start.
    # z is a spring that only a pull up loads: rigid, the joint pushes against the bath's floor or breaks at the first knock.
    k = _joint(st, CLAMP_J, "flask", f["pos"], locked_t=("transX", "transY"), locked_r=("rotX", "rotY", "rotZ"), force=f["hold_N"], torque=1.0e6)
    la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
    sp = PhysxSchema.PhysxLimitAPI.Apply(k.GetPrim(), "transZ"); sp.CreateStiffnessAttr(CLAMP_K); sp.CreateDampingAttr(30.0)
    p = spec["platelid"]; seat = (0.0, 0.0, DISH_H)
    k = _joint(st, DSEAL_J, "platelid", seat, body0="dish", locked_r=RXY, force=PL_MASS * 9.81 + p["pull_N"], collide=True)
    for ax, lo, hi in (("transX", -SLIP, SLIP), ("transY", -SLIP, SLIP), ("transZ", -0.010, 0.0)):                      # only a pull up loads it: the rim carries a press
        la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), ax); la.CreateLowAttr(lo); la.CreateHighAttr(hi)
    _joint(st, DTWIST_J, "platelid", seat, body0="dish", locked_r=("rotZ",), torque=p["twist_Nm"], collide=True)
    for i in range(SNUGS):                                           # idle until the hook places and enables one
        k = _joint(st, f"{SNUG_J}{i}", "cryotube", (*spec["block"]["free_xy"], spec["block"]["seat_z"]), locked_r=("rotX", "rotY", "rotZ"), force=SNUG_N, on=False)
        la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)      # only a pull up loads it
    return {"declared": ROOT + "/Mech"}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/Dewar/", "dewar"), ("/Insert/", "insert"), ("/DewarTubes/", "dewar neighbour"), ("/RubberMat/", "rubber mat"), ("/ThawBlock/", "thaw block"),
          ("/BlockTubes/", "block neighbour"), ("/Bath/", "bath"), ("/BathFlasks/", "bath neighbour"), ("/CorkMat/", "cork mat"),
          ("/SiliconeMat/", "silicone mat"), ("/Bench/", "bench"))


def name_of(p):
    """The neighbours are named one by one ("block neighbour T07"): the pushes of two jaws on two of them must not cancel in N."""
    return next((n + (" " + p.split(key)[1].split("/")[0] if n.endswith("neighbour") else "") for key, n in STATIC if key in p), None)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _off(p, xy):
    return float(math.hypot(p[0] - xy[0], p[1] - xy[1]))


def _pose(env, k):
    s = env.part_state(k); return np.asarray(s["pos"], float), _R(s["quat_wxyz"])


def _state(env):
    if getattr(env, "_tc", None) is None:
        env._tc = {"latched": {}, "tau": 0.0, "step": -1.0, "run": 0, "peak": 0.0, "snug": None, "snugs": 0, "still": 0, "changes": []}
    return env._tc


def _change(env, st, joint, text):
    st["changes"].append({"joint": joint, "change": text, "t": round(float(env.world.current_time), 4)})


def on_contact_wants(n0, n1):
    return "snaplid" in (n0, n1) and (n0.startswith("tool:") or n1.startswith("tool:"))


def on_contact(env, n0, n1, points, friction=()):
    """The latch: the moment about the hinge of a tool's push on the lid's underside (the tab), summed over a physics step;
    above the pop force x its arm for 4 steps running, the latch lets go."""
    st = _state(env)
    if st["latched"].get("tube_lid_popped"):
        return
    now = float(env.world.current_time); dt = 1.0 / 240.0
    if abs(now - st["step"]) > 0.25 * dt:                           # a new step: judge the one before
        st["run"] = st["run"] + 1 if st["tau"] > float(env.spec["tube"]["pop_N"]) * R_TAB and now - st["step"] < 1.5 * dt else 0
        st["peak"] = max(st["peak"], st["tau"] / R_TAB); st["tau"], st["step"] = 0.0, now
        if st["run"] >= 4:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(LATCH_J)).GetJointEnabledAttr().Set(False)
            st["latched"]["tube_lid_popped"] = True; _change(env, st, LATCH_J, "jointEnabled -> False (the tab pushed up harder than the latch holds)")
            env.event("tube_lid_popped", label="the tube's lid pops"); return
    p, R = _pose(env, "snaplid")
    for c, imp in points:
        q = R.T @ (np.asarray(c, float) - p)
        if q[2] < 0.0004:                                            # on the underside: it pushes the lid open
            st["tau"] += abs(float(np.dot(imp, R[:, 2]))) / dt * max(0.0, LID_R - float(q[0]))


def geometry(env):
    """Where every part is, relative to where it belongs (m, deg)."""
    sp = env.spec; g = {}
    p, R = _pose(env, "stopper"); d, m = sp["dewar"], sp["rubber_mat"]; low = p + R @ np.array([0.0, 0.0, -CAP_H - PLUG_H])
    g["stopper"] = {"pos": p, "R": R, "lift": float(p[2] - d["top_z"]), "off": _off(p, d["center_xy"]), "tilt": _tilt(R), "mat_off": _off(p, m["center_xy"]), "above_mat": float(low[2] - m["top_z"])}
    p, R = _pose(env, "cryotube"); b = sp["block"]; pl, Rl = _pose(env, "snaplid"); a = R.T @ Rl @ np.array([-1.0, 0.0, 0.0])
    g["tube"] = {"pos": p, "R": R, "neck": p + R @ np.array([0.0, 0.0, TUBE_L - NECK_UP / 2]), "tilt": _tilt(R), "well_off": _off(p, b["free_xy"]), "above_seat": float(p[2] - b["seat_z"]),
                 "above_dewar": float(p[2] - d["top_z"]), "in_dewar": bool(_off(p, d["center_xy"]) < BORE_R and p[2] < d["top_z"]),
                 "lift": float(p[2] - sp["tube"]["pos"][2]), "lid_deg": math.degrees(math.atan2(float(a[2]), float(-a[0]))),
                 "tab": pl + Rl @ np.array([-LID_R - TAB[0] / 2, 0.0, 0.0]), "hinge": pl + Rl @ np.array([LID_R, 0.0, 0.0])}
    p, R = _pose(env, "flask"); w, c = sp["bath"], sp["cork_mat"]
    g["flask"] = {"pos": p, "tilt": _tilt(R), "in_bath": bool(abs(p[0] - w["center_xy"][0]) < TANK[0] / 2 and abs(p[1] - w["center_xy"][1]) < TANK[1] / 2 and p[2] < w["rim_z"]),
                  "above_mat": float(p[2] - c["top_z"]), "off": _off(p, c["center_xy"]), "lift": float(p[2] - w["floor_z"])}
    p, R = _pose(env, "dish"); pl, Rl = _pose(env, "platelid"); ds = sp["dish"]; ring = [np.array([x, y, 0.0]) for x, y in _poly(1.0, 16)]
    rel = R.T @ (pl - p) - np.array([0.0, 0.0, DISH_H])
    g["dish"] = {"pos": p, "lift": min(float((p + R @ (DISH_R * u))[2]) for u in ring) - ds["mat_top_z"], "tilt": _tilt(R), "moved": _off(p, ds["center_xy"])}
    g["platelid"] = {"pos": pl, "off": _off(pl, p), "above_bench": min(float((pl + Rl @ (PL_R * u + np.array([0.0, 0.0, z])))[2]) for u in ring for z in (PL_TOP_T - PL_SKIRT, PL_TOP_T)) - BT,
                     "left_seat": float(np.linalg.norm(rel)), "turn": math.degrees(math.acos(max(-1.0, min(1.0, (float(np.trace(R.T @ Rl)) - 1) / 2))))}
    return g


def extra_state(env):
    """30 Hz, for verify.py (mm, deg): where each part is now; latched events; and the runtime changes of the declared
    joints (each once, logged): the stopper's seal, the snug fit in the block, the dish lid's seal."""
    st = _state(env); L = st["latched"]; g = geometry(env); s, t, f, d, p = (g[k] for k in ("stopper", "tube", "flask", "dish", "platelid"))
    if not L.get("stopper_free") and s["lift"] > SEAL_FREE:
        j = UsdPhysics.Joint(env.stage.GetPrimAtPath(SEAL_J)); j.GetBreakForceAttr().Set(0.01); j.GetBreakTorqueAttr().Set(0.0001)
        _change(env, st, SEAL_J, "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (20 mm up: the seal lets go)")
    if not L.get("dish_lid_freed") and (p["left_seat"] > 0.0005 or p["turn"] > TURN_FREE):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(DSEAL_J)).GetJointEnabledAttr().Set(False)
        _change(env, st, DSEAL_J, "jointEnabled -> False (turned on the dish, or off its seat: the lid lets go)")
    # the snug fit: seated and still in the free well for 0.3 s; gone when it has broken (the tube 1.5 mm up)
    v = float(np.linalg.norm(t["pos"] - st.get("p_prev", t["pos"]))); st["p_prev"] = t["pos"]
    seated = t["well_off"] < 0.0012 and abs(t["above_seat"]) < 0.0008 and t["tilt"] < 3.0
    st["still"] = st["still"] + 1 if seated and v < 5e-5 else 0
    if st["snug"] is None and st["still"] >= 9 and st["snugs"] < SNUGS:
        path = f"{SNUG_J}{st['snugs']}"; k = UsdPhysics.Joint(env.stage.GetPrimAtPath(path)); q = env.part_state("cryotube")["quat_wxyz"]
        k.GetLocalPos0Attr().Set(Gf.Vec3f(*[float(x) for x in t["pos"]])); k.GetLocalRot0Attr().Set(Gf.Quatf(*[float(x) for x in q])); k.GetJointEnabledAttr().Set(True)
        st["snug"] = path; st["snugs"] += 1; _change(env, st, path, "placed at the seated tube's pose, jointEnabled -> True (seated in the block's free well: a snug fit)")
        env.event("tube_seated", label="the tube sits snugly in the block")
    elif st["snug"] is not None and t["above_seat"] > 0.0015:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["snug"])).GetJointEnabledAttr().Set(False); st["snug"] = None
    for key, on, text in (("stopper_free", s["lift"] > SEAL_FREE, "the dewar's seal lets go"), ("stopper_off", s["lift"] > CAP_H + PLUG_H + 0.005, "the stopper is out of the dewar"),
                          ("tube_free", t["lift"] > 0.001, "the frost lets the tube go"), ("tube_out", t["above_dewar"] > 0.0, "the marked tube is out of the dewar"),
                          ("flask_free", f["lift"] > 0.003, "the clamp lets the flask go"), ("flask_out", f["above_mat"] + CORK[1] + BT > env.spec["bath"]["cover_top_z"], "the flask is out of the bath"),
                          ("dish_lid_freed", p["left_seat"] > 0.0005 or p["turn"] > TURN_FREE, "the dish's lid lets go")):
        if on and not L.get(key):
            L[key] = True; env.event(key, label=text)
    mm = lambda v: round(1000 * v, 2)   # noqa: E731
    return {**{k: bool(L.get(k)) for k in ("stopper_off", "tube_out", "tube_lid_popped", "flask_out", "dish_lid_freed")},
            "stopper_lift_mm": mm(s["lift"]), "stopper_off_mm": mm(s["off"]), "stopper_tilt_deg": round(s["tilt"], 2), "stopper_mat_mm": mm(s["mat_off"]), "stopper_above_mat_mm": mm(s["above_mat"]),
            "tube_well_mm": mm(t["well_off"]), "tube_above_seat_mm": mm(t["above_seat"]), "tube_tilt_deg": round(t["tilt"], 2), "tube_lid_deg": round(t["lid_deg"], 2), "tube_snug": st["snug"] is not None,
            "tab_push_N": round(st["peak"], 2), "flask_above_mat_mm": mm(f["above_mat"]), "flask_off_mm": mm(f["off"]), "flask_tilt_deg": round(f["tilt"], 2),
            "dish_lift_mm": mm(d["lift"]), "dish_tilt_deg": round(d["tilt"], 2), "dish_moved_mm": mm(d["moved"]), "platelid_off_mm": mm(p["off"]), "platelid_above_bench_mm": mm(p["above_bench"])}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "every change of a declared joint at run time, as described in card.md. No pose writes to parts."}


def hud(env):
    try:
        g = geometry(env)
        return (f"Measured: stopper {1000 * g['stopper']['lift']:+.0f} mm · tube {'in the dewar' if g['tube']['in_dewar'] else 'out'}, lid {g['tube']['lid_deg']:.0f}° · "
                f"flask {'in the bath' if g['flask']['in_bath'] else 'out'} · dish lid {1000 * g['platelid']['off']:.0f} mm off")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); L = lambda v, n=5: np.round(v, n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": L(s["pos"]), "quat_wxyz": L(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    s, t, f, d, p = (g[k] for k in ("stopper", "tube", "flask", "dish", "platelid")); ax = s["R"][:, 1]; tb = -t["R"][:, 0]
    objs = {
        "stopper": {**pose("stopper"), "slot_along_xy": L(ax[:2] / max(1e-9, float(np.linalg.norm(ax[:2])))), "slot_m": list(SLOT), "plate_t_m": PLATE_T, "chamber_m": [CHAMBER_R, CHAMBER_D],
                    "cap_m": [CAP_R, CAP_H], "plug_m": [PLUG_R, PLUG_H], "above_dewar_top_m": round(s["lift"], 5), "off_dewar_axis_m": round(s["off"], 5), "underside_above_mat_m": round(s["above_mat"], 5), "tilt_deg": round(s["tilt"], 3),
                    "note": "pos = the middle of its cap's top; the T-slot (12 x 30 mm) is centred there, slot_along_xy = its long direction; under the 4 mm plate a round chamber 34 mm across, 9 mm deep; "
                            "how heavy it is and how hard its seal holds are not reported"},
        "cryotube": {**pose("cryotube"), "neck_mid_xyz": L(t["neck"]), "tab_dir_xy": L(tb[:2] / max(1e-9, float(np.linalg.norm(tb[:2])))), "body_r_m": TUBE_R, "length_to_rim_m": TUBE_L, "rim_r_m": RIM_R, "rim_t_m": RIM_T,
                     "mass_kg": TUBE_MASS, "tilt_deg": round(t["tilt"], 2), "above_seat_m": round(t["above_seat"], 5), "off_free_well_m": round(t["well_off"], 5), "in_dewar": t["in_dewar"],
                     "note": "the marked tube; pos = the middle of its bottom; seated in a well its neck stands 10 mm clear of the mouth under a rim 1.5 mm wider all round; held by frost in the dewar (how hard is not reported)"},
        "snaplid": {**pose("snaplid"), "open_deg": round(t["lid_deg"], 2), "tab_mid_underside_xyz": L(t["tab"]), "hinge_xyz": L(t["hinge"]), "r_m": LID_R, "thickness_m": LID_T, "tab_m": list(TAB), "open_max_deg": OPEN_MAX,
                    "note": "the marked tube's red lid; pos = the middle of its underside; it turns about hinge_xyz, opening lifts the tab; how hard its latch holds is not reported"},
        "flask": {**pose("flask"), "tilt_deg": round(f["tilt"], 2), "in_bath": f["in_bath"], "base_r_m": FB_R, "neck_r_m": F_NECK_R, "cone_tall_m": F_CONE, "neck_top_m": F_TOP, "lip": list(F_LIP), "mass_kg": F_MASS, "friction": F_MU,
                  "note": "pos = the middle of its base; held in its clamp until pulled up harder than the clamp holds (not reported)"},
        "dish": {**pose("dish"), "r_m": DISH_R, "height_m": DISH_H, "mass_kg": DISH_MASS, "lift_m": round(d["lift"], 5), "note": "pos = the middle of its underside; standing loose on the silicone mat"},
        "platelid": {**pose("platelid"), "r_m": PL_R, "top_t_m": PL_TOP_T, "skirt_m": PL_SKIRT, "mass_kg": PL_MASS, "freed": bool(_state(env)["latched"].get("dish_lid_freed")), "above_bench_m": round(p["above_bench"], 5), "off_dish_m": round(p["off"], 5),
                     "note": "pos = the middle of the underside of its top (its flat top face 1.5 mm above); its skirt reaches 8.5 mm below; how hard it sticks to the dish, pulled or turned, is not reported"}}
    b, w = sp["block"], sp["bath"]
    fx = {"dewar": {**sp["dewar"], "radius_m": DEWAR_R, "collar_r_m": COLLAR_R, "recess_m": [RECESS_R, RECESS_D], "bore_r_m": BORE_R, "tubes_xy": sp["insert"]["wells_xy"], "marked": sp["insert"]["marked"]},
          "rubber_mat": sp["rubber_mat"],
          "thaw_block": {**b, "pitch_xy_m": [PX, PY], "well_r_m": WELL_R, "rim_r_m": RIM_R, "note": "columns along x, rows along y; every well but the free one holds a closed tube that does not move, its tab toward -x; "
                         "seat_z = the free well's floor"},
          "bath": {**w, "inside_m": list(TANK[:3]), "wall_m": TANK[3], "opening_m": list(OPENING), "other_flasks_xy": sp["others_xy"]}, "cork_mat": sp["cork_mat"],
          "silicone_mat": {"center_xy": sp["dish"]["center_xy"], "side_m": SILICONE[0], "top_z": sp["dish"]["mat_top_z"]},
          "worktop_z": BT, "bench_xy": [-0.34, 0.80, -0.48, 0.78], "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21, "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added
    by the platform."""
    return {
        "overview": MAIN_CAM,
        "dewar_top": ((0.50, 0.07, BT + 0.75), (0.57, 0.07, BT + 0.20), 30.0),        # down onto the stopper, into the open dewar
        "block_top": ((0.33, -0.17, BT + 0.35), (0.42, -0.17, BT + 0.045), 35.0),
        "block_side": ((0.42, -0.46, BT + 0.12), (0.42, -0.17, BT + 0.045), 40.0),    # low, along the gaps
        "bath_top": ((0.22, 0.40, BT + 0.72), (0.33, 0.47, BT + 0.20), 28.0),         # down through the cover's opening
        "mats": ((0.72, 0.56, BT + 0.60), (0.43, 0.25, BT + 0.01), 26.0),             # the rubber and the cork mat
        "dish": ((0.36, -0.55, BT + 0.40), (0.47, -0.35, BT + 0.01), 26.0),           # the petri dish and the bench beside it
    }
