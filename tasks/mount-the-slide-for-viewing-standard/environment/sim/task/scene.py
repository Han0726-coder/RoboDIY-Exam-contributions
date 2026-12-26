"""Scene module of the RoboDIY Exam task mount-the-slide-for-viewing.

Get the marked slide out of the staining dish and onto the microscope, under a coverslip, and leave the bench in order.

A microscopy lab, one bench. A flat enamel staining dish is clamped to the bench; its lid (100 x 90 mm, smooth, no handle)
sticks on the ground rim. In the dish five slides stand on their long edges in the slots of a narrow rack, 7 mm of
room between them; one of the three inner ones is marked. Beside it: a mat for the lid, a shallow mounting jig, a block
with a capped vial of immersion oil, a cap tray, a magazine with a stack of four coverslips at the bottom of its well,
and an upright microscope with two sprung clips and a stop on its stage.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part or a tool can
touch is a real PhysX collider; the room is visual only. The dish, rack, jig, block, vial, magazine, trays and microscope
are static; the lid, the five slides, the four coverslips and the vial's cap are free rigid bodies.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/), both world -> part (the other side is static):
  * LidSeal: the lid sticks on the dish's ground rim: a breakable D6 joint that resists only lifting (transZ limited to
    -10 .. 0 mm); PhysX breaks it above the hidden pull (27-30 N).
  * CapSnap: the vial's snap-on cap, the same kind of joint, its rotations locked too; PhysX breaks it above the hidden pull (30-45 N).
The stage clips' springs are the compliant contact of their tips' material (stiffness hidden).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "mount-the-slide-for-viewing"
TITLE = "Microscope preparation: vial, coverslip, slide and stage"
GOAL = ("Prepare the marked slide for viewing: take it out of the staining dish, lay a coverslip on it, put it under the "
        "microscope's stage clips, open the oil vial, and close the dish again.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 131000
FOOTER = ("Tool change and 3D print = assumed black-box service (print time charged) · stuck lid, snap cap = declared breakable joints · "
          "clip springs = compliant contacts")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: how hard the lid, the cap and the stage clips hold."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.12, -0.62, 1.42), (0.44, 0.03, 0.86), 27.0)
PIP_OFF = (0.10, -0.15, 0.11)
PIP_FOCAL = 42.0
NEIGHBOURS = ("slide_n1", "slide_n2", "slide_n3", "slide_n4")
COVERS = ("cover_a", "cover_b", "cover_c", "cover_d")          # from the bottom of the stack to its top
PARTS = {"dish_lid": ROOT + "/DishLid", "marked_slide": ROOT + "/MarkedSlide", "oil_cap": ROOT + "/OilCap",
         **{n: ROOT + "/" + n.title().replace("_", "") for n in NEIGHBOURS + COVERS}}
SEALABLE = {k: True for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
LID_J, CAP_J = ROOT + "/Mech/LidSeal", ROOT + "/Mech/CapSnap"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# the slides and the coverslips
SLIDE = (0.075, 0.025, 0.001)                 # long (its x), wide (its y), thick (its z; the sample on its +z face)
LABEL = 0.020                                 # the frosted field: this long at its +x end
SLIDE_MASS, SLIDE_MU = 0.020, 0.30
FRAME = 0.022                                 # the printed frame round the sample: a square in the slide's middle
COVER = (0.018, 0.018, 0.0005)
COVER_MASS, COVER_I, COVER_MU = 0.002, 2e-7, 1.2      # mass and inertia raised for solver stability; damp: 0.75 on the slide
MAX_FORCE_N = 4.0                             # the coverslip breaks above this (median over 0.1 s)
# the staining dish (static), its lid, its rack
DISH = (0.094, 0.084, 0.036)                  # outside: x, y, the rim above the bench
DISH_WALL, DISH_FLOOR = 0.003, 0.003
LID_GAP, LID_SKIRT_T, LID_TOP_T, LID_SKIRT = 0.002, 0.001, 0.003, 0.010
LID = (DISH[0] + 2 * (LID_GAP + LID_SKIRT_T), DISH[1] + 2 * (LID_GAP + LID_SKIRT_T))   # 100 x 90 mm: wider than the stock jaws open
LID_MASS = 0.100
PITCH, SLOT_W, SLOT_IN, SLOT_H = 0.008, 0.0016, 0.0030, 0.018   # slots: pitch, width, how far they hold a slide's end, height
RACK_Z = 0.005                                # the slides' lower edges above the bench
MAT = (0.120, 0.105, 0.002)
# the mounting jig
JIG = (0.100, 0.050, 0.010)
JIG_REC = (0.0775, 0.0275, 0.0006)            # its recess: long, wide, deep (less than the slide is thick)
# the vial, its block and cap (as in uncap-the-crimped-vial)
BLOCK = (0.080, 0.060, 0.040)
WELL_DEPTH = 0.035
VIAL_R, BODY_H = 0.0115, 0.062
NECK_R, LIP_R, LIP_Z0, LIP_TOP = 0.0075, 0.0085, 0.070, 0.075
LIPTOP_R = 0.0065
CAP_R, CAP_TOP_T = 0.011, 0.001
SKIRT_IN, CURL_IN, CURL_Z0, CURL_T = 0.0095, 0.0079, 0.069, 0.001
CAP_H = LIP_TOP - CURL_Z0 + CAP_TOP_T
CAP_MASS = 0.010
TRAY = (0.080, 0.060, 0.012, 0.003)           # the cap tray: x, y, rim height, floor and wall thickness
# the coverslip magazine
MAG = (0.044, 0.044)
MAG_WELL = 0.020                              # its square well
MAG_ABOVE = 0.012                             # the rim above the top coverslip
# the microscope (as in slide-under-the-stage-clips, with a stop)
ZS = 0.115                                    # the stage's top above the bench
STAGE = (0.140, 0.140, 0.010)
OBJ = (0.013, 0.016, 0.065)                   # the objective: radius, its tip above the stage, its top above the stage
NOSE = (0.040, 0.065, 0.085, 0.010)           # the nosepiece: radius, bottom, top above the stage, its centre behind the axis (+x)
HEAD = (-0.045, 0.105, 0.035, 0.085, 0.140)   # the head over the stage: x from, x to (from the axis), half wide, bottom, top
PILLAR = (0.085, 0.125, 0.040)                # the pillar: x from, x to, half wide
CLIP_Y, CLIP_W = 0.028, 0.006                 # the clips: off the axis (y), wide
CLIP_X = (-0.004, 0.004, 0.030, 0.036)        # the curl's front, the flat part's start, its end, the post (from the axis, +x)
CLIP_GAP, CLIP_T = 0.0005, 0.0010             # the flat part's underside above the stage, the clip's thickness
CLIP_K = (2000.0, 5000.0)                     # the clips' spring: compliant contact stiffness (N/m; hidden)
STOP = (0.0125, 0.004, 0.014, 0.006, 0.003)   # the stop's two pins: front face (+x from the axis), deep, off the axis (y), wide, high


def _rz(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    mx, my = 0.51 + j(0.010), 0.30 + j(0.012)                    # the optical axis
    dx, dy, dyaw = 0.46 + j(0.008), -0.015 + j(0.008), j(4.0)    # the dish
    lx, ly = 0.45 + j(0.006), -0.155 + j(0.005)                  # the lid's mat
    gx, gy, gyaw = 0.345 + j(0.006), 0.075 + j(0.008), 90.0 + j(5.0)   # the jig, its length along y
    vx, vy = 0.60 + j(0.008), -0.09 + j(0.010)                   # the vial
    kx, ky = 0.59 + j(0.008), -0.24 + j(0.010)                   # the cap tray
    cx, cy, cyaw = 0.335 + j(0.008), -0.265 + j(0.010), j(12.0)  # the coverslip magazine
    slot = int(rng.integers(1, 4))                               # the marked slide's slot (of 0..4; never an outer one)
    faces = [bool(rng.uniform() < 0.5) for _ in range(5)]        # each slide's sample toward the rack's -y (else +y)
    ends = [bool(rng.uniform() < 0.5) for _ in range(5)]         # its label toward the rack's +x (else -x)
    well = float(rng.uniform(0.004, 0.010))                      # the stack's height in the magazine
    lid_N, cap_N, clip_k = float(rng.uniform(27.0, 30.0)), float(rng.uniform(30.0, 45.0)), float(rng.uniform(*CLIP_K))   # hidden
    vb = BT + BLOCK[2] - WELL_DEPTH
    mag_top = BT + well + len(COVERS) * COVER[2] + MAG_ABOVE
    names = [n for n in NEIGHBOURS]; names.insert(slot, "marked_slide")
    slides = {}
    for i, n in enumerate(names):
        ox, oy = _rz(dyaw, 0.0, (i - 2) * PITCH)
        slides[n] = {"slot": i, "center": r5([dx + ox, dy + oy, BT + RACK_Z + SLIDE[1] / 2 + 0.0002]),
                     "roll_deg": 90.0 if faces[i] == ends[i] else -90.0, "yaw_deg": round(dyaw + (0.0 if ends[i] else 180.0), 3)}
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + 0.30,
        "dish": {"center_xy": r5([dx, dy]), "yaw_deg": round(dyaw, 3), "size": list(DISH), "rim_z": round(BT + DISH[2], 5)},
        "lid": {"size": [LID[0], LID[1]], "seat_z": round(BT + DISH[2], 5), "pull_N": round(lid_N, 3)},
        "mat": {"center_xy": r5([lx, ly]), "size": list(MAT), "top_z": round(BT + MAT[2], 5)},
        "slides": slides, "slide": {"size": list(SLIDE), "frame": FRAME},
        "jig": {"center_xy": r5([gx, gy]), "yaw_deg": round(gyaw, 3), "floor_z": round(BT + JIG[2] - JIG_REC[2], 5), "recess": list(JIG_REC)},
        "vial": {"center_xy": r5([vx, vy]), "bottom_z": round(vb, 5), "shoulder_z": round(vb + BODY_H, 5), "lip_top_z": round(vb + LIP_TOP, 5)},
        "cap": {"r": CAP_R, "height": round(CAP_H, 5), "bottom_z": round(vb + CURL_Z0, 5), "pull_N": round(cap_N, 3)},
        "tray": {"center_xy": r5([kx, ky]), "size": list(TRAY[:3]), "floor_z": round(BT + TRAY[3], 5), "rim_z": round(BT + TRAY[2], 5)},
        "magazine": {"center_xy": r5([cx, cy]), "yaw_deg": round(cyaw, 3), "floor_z": round(BT + well, 5), "rim_z": round(mag_top, 5)},
        "coverslip": {"size": list(COVER), "max_force_N": MAX_FORCE_N},
        "microscope": {"axis_xy": r5([mx, my]), "stage_top_z": round(BT + ZS, 5), "stop_x": round(mx + STOP[0], 5),
                       "clips_y": r5([my - CLIP_Y, my + CLIP_Y]), "clip_x": r5([mx + v for v in CLIP_X]), "clip_k": round(clip_k, 1)},
        # the opening is 0.20 m deep (0.15 in most tasks): a tool that reaches 90 mm to the side passes it
        "station": {"center_xy": [-0.02, -0.64], "top_z": BT + 0.32, "opening": [0.25, 0.20], "depth": 0.27},
        "hidden": ["lid.pull_N (how hard the lid sticks on the dish)", "cap.pull_N (how hard the vial's cap holds)",
                   "microscope.clip_k (how hard the stage clips press)"],
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, pm, offset=.0003):
    """An invisible convex collider: the polygon poly_xy from z0 to z1."""
    h = A.hull(path, [[x, y, z] for x, y in poly_xy for z in (z0, z1)])
    A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring(A, path, r_in, r_out, z0, z1, pm, n=24, offset=.0003):
    """A ring of n convex sectors about the parent's z axis, inner faces tangent to r_in."""
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n
        _prism_hull(A, f"{path}/Seg{k:02d}", [[rr * math.cos(a + da) / math.cos(half), rr * math.sin(a + da) / math.cos(half)]
                                              for da in (-half, half) for rr in (r_in, r_out)], z0, z1, pm, offset)


def _block(A, path, c, s, mat, pm, bevel=.001, offset=.0003):
    """A box: visual and collider."""
    A.box(path, c, s, mat, bevel); A.collider_box(path + "Col", c, s, pm, offset)


def _frame(A, path, inner, wall, z0, z1, mat, pm, bevel=.0005):
    """Four walls round an inner footprint (x, y), in the parent's frame."""
    ix, iy = inner; zc, h = (z0 + z1) / 2, z1 - z0
    for k, sg in enumerate((-1, 1)):
        _block(A, f"{path}/WallX{k}", (sg * (ix + wall) / 2, 0, zc), (wall, iy + 2 * wall, h), mat, pm, bevel)
        _block(A, f"{path}/WallY{k}", (0, sg * (iy + wall) / 2, zc), (ix, wall, h), mat, pm, bevel)


def add_dish(A, spec):
    """The staining dish (static) with its rack, the lid on it (a rigid body, origin = the middle of its plate's
    underside, which rests on the rim) and the lid's mat."""
    d = spec["dish"]; (dx, dy), yaw = d["center_xy"], d["yaw_deg"]; P = ROOT + "/Dish"
    enamel = A.mat("DishEnamel", (.36, .52, .62), .35); steel = A.mat("RackGrey", (.30, .31, .33), .6)
    pm = A.pmat("dish_glass", .4, .35); ps = A.pmat("rack_steel", .25, .2)
    A.xform(P, (dx, dy, BT), yaw)
    X, Y, H = DISH; ix, iy = X - 2 * DISH_WALL, Y - 2 * DISH_WALL
    _block(A, P + "/Floor", (0, 0, DISH_FLOOR / 2), (X, Y, DISH_FLOOR), enamel, pm)
    A.xform(P + "/Walls"); _frame(A, P + "/Walls", (ix, iy), DISH_WALL, DISH_FLOOR, H, enamel, pm)
    for k, (sx, sy) in enumerate(((-1, -1), (-1, 1), (1, -1), (1, 1))):      # the clamps that hold it on the bench
        _block(A, P + f"/Clamp{k}", (sx * (X / 2 + 0.006), sy * 0.022, 0.006), (0.012, 0.010, 0.012), steel, pm)
    R = P + "/Rack"; A.xform(R); half = SLIDE[0] / 2
    for k, sg in enumerate((-1, 1)):
        _block(A, R + f"/Bar{k}", (sg * 0.026, 0, (DISH_FLOOR + RACK_Z) / 2), (0.006, 5 * PITCH + 0.004, RACK_Z - DISH_FLOOR), steel, ps, .0003)
        x0, x1 = half - SLOT_IN, half + 0.0008                                 # the teeth, then the end plate
        _block(A, R + f"/End{k}", (sg * (x1 + 0.0010), 0, (DISH_FLOOR + RACK_Z + SLOT_H) / 2), (0.0020, 5 * PITCH + 0.004, RACK_Z + SLOT_H - DISH_FLOOR), steel, ps, .0003)
        for t in range(6):
            _block(A, R + f"/Tooth{k}{t}", (sg * (x0 + x1) / 2, (t - 2.5) * PITCH, RACK_Z + SLOT_H / 2), (x1 - x0, PITCH - SLOT_W, SLOT_H), steel, ps, .0003, .0002)
    L = PARTS["dish_lid"]; lid = A.mat("LidEnamel", (.80, .83, .82), .25)
    S.rigid(A, L, (dx, dy, spec["lid"]["seat_z"]), yaw, LID_MASS)
    pl = A.pmat("lid_glass", .4, .35)
    _block(A, L + "/Plate", (0, 0, LID_TOP_T / 2), (LID[0], LID[1], LID_TOP_T), lid, pl, .0008)
    _frame(A, L + "/Skirt", (LID[0] - 2 * LID_SKIRT_T, LID[1] - 2 * LID_SKIRT_T), LID_SKIRT_T, -LID_SKIRT, 0.0, lid, pl, .0002)
    m = spec["mat"]
    _block(A, ROOT + "/LidMat/Pad", (*m["center_xy"], BT + MAT[2] / 2), MAT, A.mat("SiliconeMat", (.30, .55, .62), .8), A.pmat("silicone", .9, .8))


def add_slides(A, spec):
    """The five slides (rigid bodies, origin = the middle of the underside; x toward the label, z out of the sample's
    face), standing on their long edges in the rack. The marked one: an orange label field, all the way round."""
    # opaque and slightly self-lit: on translucent glass, or 1 mm wide in the rack's shade, the renderer loses the marks
    glass = A.mat("SlideGlass", (.62, .74, .76), .15); frost = A.mat("FrostedLabel", (.93, .93, .91), .9, emissive=(.25, .25, .25))
    orange = A.mat("MarkOrange", (.95, .30, .02), .6, emissive=(.60, .16, .01)); ink = A.mat("FrameInk", (.05, .10, .45), .6)
    pg = A.pmat("slide_glass", SLIDE_MU, SLIDE_MU - 0.05); L, W, T = SLIDE; f = FRAME / 2
    for n, s in spec["slides"].items():
        G = PARTS[n]; nx, ny = _rz(s["yaw_deg"], 0.0, -math.sin(math.radians(s["roll_deg"])))     # its z axis in the world
        c = s["center"]
        S.rigid(A, G, (c[0] - nx * T / 2, c[1] - ny * T / 2, c[2]), 0.0, SLIDE_MASS)
        UsdGeom.XformCommonAPI(A.stage.GetPrimAtPath(G)).SetRotate(Gf.Vec3f(float(s["roll_deg"]), 0.0, float(s["yaw_deg"])))
        A.collider_box(G + "/GlassCol", (0, 0, T / 2), SLIDE, pg, .0002)
        A.box(G + "/Glass", (-LABEL / 2, 0, T / 2), (L - LABEL, W, T), glass, .0001)      # beside the field: glass drawn over it would hide it
        marked = n == "marked_slide"
        A.box(G + "/Field", (L / 2 - LABEL / 2, 0, T / 2), (LABEL, W, T), orange if marked else frost, .0001)
        for k, sg in enumerate((-1, 1)):                                     # the printed frame, the sample in it
            A.box(G + f"/FrameX{k}", (sg * (f + 0.0004), 0, T + 0.0001), (0.0008, FRAME + 0.0016, 0.0002), ink, .00001)
            A.box(G + f"/FrameY{k}", (0, sg * (f + 0.0004), T + 0.0001), (FRAME, 0.0008, 0.0002), ink, .00001)
        A.prism(G + "/Sample", (0, 0, T + 0.00005), 0.0055, 0.0001, A.mat("SampleStain", (.62, .15, .50), .6), 24)


def add_jig(A, spec):
    """The shallow mounting jig (static): a block with a recess for one slide lying flat."""
    g = spec["jig"]; P = ROOT + "/Jig"; mat = A.mat("JigBlack", (.07, .07, .08), .55); pm = A.pmat("jig", .4, .35)
    A.xform(P, (*g["center_xy"], BT), g["yaw_deg"])
    (X, Y, H), (rx, ry, rd) = JIG, JIG_REC
    _block(A, P + "/Base", (0, 0, (H - rd) / 2), (X, Y, H - rd), mat, pm)
    for k, sg in enumerate((-1, 1)):
        _block(A, P + f"/RimX{k}", (sg * (X + rx) / 4, 0, H - rd / 2), ((X - rx) / 2, Y, rd), mat, pm, .0001, .0002)
        _block(A, P + f"/RimY{k}", (0, sg * (Y + ry) / 4, H - rd / 2), (rx, (Y - ry) / 2, rd), mat, pm, .0001, .0002)


def add_vial(A, spec):
    """The oil vial in its block (static), its cap (a rigid body, origin = the middle of its lower edge) and the tray."""
    v = spec["vial"]; bx, by = v["center_xy"]; vb = v["bottom_z"] - BT
    alu = A.mat("BlockAlu", (.70, .72, .74), .35, .9); glass = A.mat("VialAmber", (.42, .20, .05), .12)
    pg = A.pmat("vial_glass", .3, .25)
    A.xform(ROOT + "/VialBlock", (bx, by, BT)); A.xform(ROOT + "/Vial", (bx, by, BT))
    _block(A, ROOT + "/VialBlock/Body", (0, 0, BLOCK[2] / 2), BLOCK, alu, A.pmat("block_alu", .4, .35), .003)
    V = ROOT + "/Vial"
    A.prism(V + "/Body", (0, 0, vb + BODY_H / 2), VIAL_R, BODY_H, glass, 40)
    A.prism(V + "/Neck", (0, 0, vb + (BODY_H + LIP_Z0) / 2), NECK_R, LIP_Z0 - BODY_H, glass, 32)
    A.prism(V + "/Lip", (0, 0, vb + (LIP_Z0 + LIP_TOP) / 2), LIP_R, LIP_TOP - LIP_Z0, glass, 32)
    _prism_hull(A, V + "/BodyCol", _poly(VIAL_R, 32), vb, vb + BODY_H, pg)
    # the lip's bead under the cap is visual only (the joint stands in for the snap round it); its top carries the cap and, 2 mm
    # deep, holds it sideways (more than a fast hit travels in one step)
    _prism_hull(A, V + "/NeckCol", _poly(NECK_R, 32), vb + BODY_H, vb + LIP_TOP - 0.0002, pg)
    _prism_hull(A, V + "/LipTopCol", _poly(LIPTOP_R, 32), vb + LIP_TOP - 0.002, vb + LIP_TOP, pg, .0002)
    C = PARTS["oil_cap"]; pc = A.pmat("cap_smooth", .15, .12); H = LIP_TOP - CURL_Z0
    cp = S.rigid(A, C, (bx, by, spec["cap"]["bottom_z"]), 0.0, CAP_MASS)
    _prism_hull(A, C + "/TopCol", _poly(CAP_R, 32), H, H + CAP_TOP_T, pc)
    _ring(A, C + "/Skirt", SKIRT_IN, CAP_R, CURL_T, H, pc); _ring(A, C + "/Curl", CURL_IN, CAP_R, 0.0, CURL_T, pc)
    A.prism(C + "/Shell", (0, 0, CAP_H / 2), CAP_R, CAP_H, A.mat("CapRed", (.70, .10, .10), .25, .3), 48)
    UsdPhysics.FilteredPairsAPI.Apply(cp).CreateFilteredPairsRel().SetTargets([Sdf.Path(V + "/NeckCol")])
    t = spec["tray"]; T = ROOT + "/CapTray"; X, Y, H, w = TRAY; mat = A.mat("TrayWhite", (.90, .90, .88), .5); pt = A.pmat("tray", .4, .35)
    A.xform(T, (*t["center_xy"], BT))
    _block(A, T + "/Floor", (0, 0, w / 2), (X, Y, w), mat, pt); _frame(A, T, (X - 2 * w, Y - 2 * w), w, w, H, mat, pt)


def add_magazine(A, spec):
    """The coverslip magazine (static): a block with a square well, the stack of four coverslips at its bottom (rigid
    bodies, origin = the middle of the underside)."""
    m = spec["magazine"]; P = ROOT + "/Magazine"; mat = A.mat("MagazineBlue", (.12, .28, .50), .5); pm = A.pmat("magazine", .3, .25)
    A.xform(P, (*m["center_xy"], BT), m["yaw_deg"]); fz, rz = m["floor_z"] - BT, m["rim_z"] - BT
    _block(A, P + "/Floor", (0, 0, fz / 2), (*MAG, fz), mat, pm)
    _frame(A, P, (MAG_WELL, MAG_WELL), (MAG[0] - MAG_WELL) / 2, fz, rz, mat, pm)
    glass = A.mat("CoverGlass", (.75, .90, .97), .03, opacity=0.45); pg = A.pmat("cover_glass", COVER_MU, COVER_MU - .1)
    for i, n in enumerate(COVERS):
        c = S.rigid(A, PARTS[n], (*m["center_xy"], m["floor_z"] + i * COVER[2]), m["yaw_deg"], COVER_MASS)
        UsdPhysics.MassAPI(c).CreateDiagonalInertiaAttr(Gf.Vec3f(COVER_I, COVER_I, COVER_I))
        PhysxSchema.PhysxRigidBodyAPI(c).CreateEnableSpeculativeCCDAttr(True)      # so thin that, dropped from 4 mm, it could pass through the slide
        _block(A, PARTS[n] + "/Glass", (0, 0, COVER[2] / 2), COVER, glass, pg, .0001, .0002)


def _wedge(x0, x1, z0a, z0b, t, y0, y1):
    """A clip piece from x0 to x1: its underside rising from z0a (at x0) to z0b (at x1), t thick, y0..y1 (convex)."""
    return [[x, y, z] for x, zb in ((x0, z0a), (x1, z0b)) for y in (y0, y1) for z in (zb, zb + t)]


def add_microscope(A, spec):
    """The microscope (static: base, pillar, stage, head, nosepiece, objective; eyepieces, knobs and lamp visual), its two
    stage clips (static, their springy tips a compliant contact) and the stop behind the slide."""
    m = spec["microscope"]; ax, ay = m["axis_xy"]; zs = m["stage_top_z"]
    P = ROOT + "/Microscope"; pm = A.pmat("microscope", .35, .3)
    body = A.mat("ScopeIvory", (.86, .85, .80), .45); dark = A.mat("ScopeBlack", (.06, .06, .07), .5, .2)
    chrome = A.mat("ScopeChrome", (.80, .81, .83), .2, .95)

    def blk(name, c, s, mat, coll=True):
        A.box(P + "/" + name, c, s, mat, .003)
        if coll:
            A.collider_box(P + "/" + name + "Col", c, s, pm, .0004)
    blk("Base", (ax + 0.035, ay, BT + 0.015), (0.200, 0.170, 0.030), body)
    blk("Pillar", (ax + (PILLAR[0] + PILLAR[1]) / 2, ay, (BT + zs + HEAD[4]) / 2 + 0.015), (PILLAR[1] - PILLAR[0], 2 * PILLAR[2], zs + HEAD[4] - BT - 0.030), body)
    blk("Stage", (ax, ay, zs - STAGE[2] / 2), STAGE, dark)
    blk("StageArm", (ax + 0.075, ay, zs - 0.020), (0.030, 0.060, 0.020), dark)
    blk("Condenser", (ax, ay, (BT + 0.030 + zs - STAGE[2]) / 2), (0.040, 0.040, zs - STAGE[2] - BT - 0.030), dark)
    A.prism(P + "/Aperture", (ax, ay, zs + 0.0001), 0.010, 0.0002, A.mat("ApertureLight", (.9, .9, .85), .3, 0, emissive=(1.5, 1.5, 1.3)), 32)
    hx0, hx1, hw, hz0, hz1 = HEAD
    blk("Head", (ax + (hx0 + hx1) / 2, ay, zs + (hz0 + hz1) / 2), (hx1 - hx0, 2 * hw, hz1 - hz0), body)
    nr, nz0, nz1, ndx = NOSE
    A.prism(P + "/Nosepiece", (ax + ndx, ay, zs + (nz0 + nz1) / 2), nr, nz1 - nz0, chrome, 32)
    h = A.hull(P + "/NosepieceCol", [[ax + ndx + nr * math.cos(2 * math.pi * k / 16), ay + nr * math.sin(2 * math.pi * k / 16), zs + z]
                                    for k in range(16) for z in (nz0, nz1)])
    A.make_collider(h, pm, .0004); UsdGeom.Imageable(h).MakeInvisible()
    orad, otip, otop = OBJ
    A.prism(P + "/Objective", (ax, ay, zs + (otip + otop) / 2), orad, otop - otip, chrome, 32)
    A.prism(P + "/ObjectiveRing", (ax, ay, zs + otip + 0.012), orad + 0.0003, 0.003, A.mat("ObjRingRed", (.75, .12, .10), .4), 32)
    A.prism(P + "/ObjectiveLens", (ax, ay, zs + otip - 0.0005), 0.004, 0.001, A.mat("LensGlass", (.2, .25, .3), .05, .1), 24)
    h = A.hull(P + "/ObjectiveCol", [[ax + orad * math.cos(2 * math.pi * k / 16), ay + orad * math.sin(2 * math.pi * k / 16), zs + z]
                                     for k in range(16) for z in (otip, otop)])
    A.make_collider(h, pm, .0004); UsdGeom.Imageable(h).MakeInvisible()
    for k, s_ in enumerate((-1, 1)):                                    # the other objectives on the nosepiece (visual)
        A.prism(P + f"/Objective{k}", (ax + ndx + 0.026, ay + s_ * 0.022, zs + nz0 - 0.018), 0.010, 0.036, chrome, 24)
    for k, s_ in enumerate((-1, 1)):                                    # eyepieces (visual), up and toward the robot
        A.hull(P + f"/Eyepiece{k}", [[ax + hx0 + dx, ay + s_ * 0.016 + r * math.cos(a), zs + hz1 + dz + r * math.sin(a)]
                                     for (dx, dz) in ((0.010, -0.010), (-0.035, 0.045)) for a in np.linspace(0, 2 * math.pi, 12, endpoint=False)
                                     for r in (0.011,)], dark)
    for s_ in (-1, 1):                                                  # focus knobs (visual)
        A.prism(P + f"/Knob{'P' if s_ > 0 else 'M'}", (ax + 0.10, ay + s_ * 0.050, BT + 0.075), 0.022, 0.012, dark, 32, axis="Y")
    # the stage clips (static; their springy tips: a compliant contact whose stiffness is hidden)
    pc = A.pmat("clip_spring", .30, .25)
    cx = PhysxSchema.PhysxMaterialAPI(pc.GetPrim())
    cx.CreateCompliantContactStiffnessAttr(float(m["clip_k"])); cx.CreateCompliantContactDampingAttr(20.0)
    steel = A.mat("ClipSteel", (.72, .73, .75), .25, .9)
    xf, xs, xe, xp = CLIP_X
    for s_, yy in zip(("R", "L"), m["clips_y"]):
        C = P + "/Clip" + s_; y0, y1 = yy - CLIP_W / 2, yy + CLIP_W / 2
        for n_, pts in (("Curl", _wedge(ax + xf, ax + xs, zs + CLIP_GAP + 0.0020, zs + CLIP_GAP, CLIP_T, y0, y1)),
                        ("Bar", _wedge(ax + xs, ax + xe, zs + CLIP_GAP, zs + CLIP_GAP, CLIP_T, y0, y1)),
                        ("Rise", _wedge(ax + xe, ax + xp, zs + CLIP_GAP, zs + 0.0030, CLIP_T, y0, y1))):
            A.hull(C + "/" + n_, pts, steel)
            h = A.hull(C + "/" + n_ + "Col", pts); A.make_collider(h, pc, .0002); UsdGeom.Imageable(h).MakeInvisible()
        A.prism(C + "/Post", (ax + xp, yy, zs + 0.003), 0.003, 0.006, steel, 16)
        A.collider_box(C + "/PostCol", (ax + xp, yy, zs + 0.003), (0.006, 0.006, 0.006), pm, .0003)
    sx, sd, sy, sw, sh = STOP
    for k, sg in enumerate((-1, 1)):
        blk(f"Stop{k}", (ax + sx + sd / 2, ay + sg * sy, zs + sh / 2), (sd, sw, sh), steel)


def add_task(A, spec):
    for f in (add_dish, add_slides, add_jig, add_vial, add_magazine, add_microscope):
        f(A, spec)
    return dict(PARTS)


def post_build(H, spec):
    """Declared mechanisms: the stuck lid and the snap cap, each a breakable D6 joint world -> part that only a pull up
    loads (transZ limited to [-10, 0] mm; the rim or the vial's lip carries the weight; the cap's rotations locked)."""
    stage = H["stage"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    d, v = spec["dish"], spec["vial"]
    for path, part, xy, z, yaw, force, locked in (
            (LID_J, "dish_lid", d["center_xy"], spec["lid"]["seat_z"], d["yaw_deg"], spec["lid"]["pull_N"], ()),
            (CAP_J, "oil_cap", v["center_xy"], spec["cap"]["bottom_z"], 0.0, spec["cap"]["pull_N"], ("rotX", "rotY", "rotZ"))):
        k = UsdPhysics.Joint.Define(stage, path); k.GetBody1Rel().SetTargets([Sdf.Path(PARTS[part])]); kp = k.GetPrim()
        la = UsdPhysics.LimitAPI.Apply(kp, "transZ"); la.CreateLowAttr(-0.010); la.CreateHighAttr(0.0)
        for ax in locked:                                              # low > high: the axis is locked
            la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
        PhysxSchema.PhysxJointAPI.Apply(kp)
        h = math.radians(yaw) / 2
        k.CreateLocalPos0Attr(Gf.Vec3f(float(xy[0]), float(xy[1]), float(z))); k.CreateLocalRot0Attr(Gf.Quatf(math.cos(h), 0.0, 0.0, math.sin(h)))
        k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateBreakForceAttr(float(force)); k.CreateBreakTorqueAttr(1.0e4)
        k.CreateCollisionEnabledAttr(True); k.CreateJointEnabledAttr(True)
    return {"lid_seal": LID_J, "cap_snap": CAP_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (-0.4, -1.4, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.40, -0.10, BT + 0.55), (0.30, 0.30), 220., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
NAMES = (("/Microscope/ClipL", "clip_l"), ("/Microscope/ClipR", "clip_r"), ("/Microscope/Objective", "objective"), ("/Microscope/Stop", "stop"),
         ("/Microscope/Stage", "stage"), ("/Microscope", "microscope"), ("/Dish/Rack", "rack"), ("/Dish/", "dish"), ("/LidMat", "mat"),
         ("/Jig", "jig"), ("/VialBlock", "vial_block"), ("/Vial/", "vial"), ("/CapTray", "tray"), ("/Magazine", "magazine"), ("/Bench/", "bench"))


def name_of(p):
    return next((n for k, n in NAMES if k in p), None)


def extra_state(env):
    """No extra numbers: the verifier works on the parts' poses and the contacts. Events (once each): the lid and the cap
    came loose (2 mm up), the marked slide left the dish."""
    st = getattr(env, "_ev", None)
    if st is None:
        st = env._ev = set()
    sp = env.spec; z = lambda n: float(env.parts[n].get_world_pose()[0][2])   # noqa: E731
    for ev, part, lim in (("lid_loose", "dish_lid", sp["lid"]["seat_z"] + 0.002), ("cap_loose", "oil_cap", sp["cap"]["bottom_z"] + 0.002),
                          ("slide_out", "marked_slide", sp["dish"]["rim_z"] + 0.0125)):
        if ev not in st and z(part) > lim:
            st.add(ev); env.event(ev, part=part)
    return {}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def privileged_observation(env):
    """Exact poses and sizes; never the hidden forces."""
    sp = env.spec; m = sp["microscope"]; d = sp["dish"]; g = sp["jig"]
    def pose(n):
        s = env.part_state(n)
        return {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()}
    objs = {"dish_lid": {**pose("dish_lid"), "size_m": [*LID, LID_TOP_T], "skirt_m": LID_SKIRT, "mass_kg": LID_MASS,
                         "note": "pos = the middle of its plate's underside (on the dish's rim), the skirt hangs below it; it sticks on the dish"},
            "oil_cap": {**pose("oil_cap"), "r_m": CAP_R, "h_m": round(CAP_H, 5), "mass_kg": CAP_MASS,
                        "note": "pos = the middle of its lower edge; smooth (mu 0.15); it holds on the vial"}}
    for n, s in sp["slides"].items():
        objs[n] = {**pose(n), "size_m": list(SLIDE), "mass_kg": SLIDE_MASS, "slot": s["slot"]}
    objs["marked_slide"].update(label_m=LABEL, frame_m=FRAME, note="pos = the middle of its underside; its x toward its label, its z out of the "
                                "face with the sample and the printed frame (a square round its middle)")
    for n in COVERS:
        objs[n] = {**pose(n), "size_m": list(COVER), "note": "pos = the middle of its underside; it breaks above 4 N"}
    fx = {"dish": {"center_xy": d["center_xy"], "yaw_deg": d["yaw_deg"], "size_m": list(DISH), "rim_z": d["rim_z"],
                   "rack": {"slides_along": "the dish's x", "pitch_m": PITCH, "slots": 5, "slides_bottom_z": round(BT + RACK_Z, 5)}},
          "mat": sp["mat"], "tray": sp["tray"], "magazine": {**sp["magazine"], "well_m": MAG_WELL, "size_m": list(MAG)},
          "jig": {**g, "size_m": list(JIG)}, "vial": {**sp["vial"], "r_m": VIAL_R, "neck_r_m": NECK_R, "block_m": list(BLOCK)},
          "microscope": {k: m[k] for k in ("axis_xy", "stage_top_z", "stop_x", "clips_y", "clip_x")} | {
              "stage_m": list(STAGE), "objective_r_m": OBJ[0], "objective_tip_z": round(m["stage_top_z"] + OBJ[1], 5),
              "nosepiece_bottom_z": round(m["stage_top_z"] + NOSE[1], 5),
              "note": "the clips' tips and the stop's two pins face -x: a slide pushed in along +x goes under the clips to the stop"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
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
         "spec": "see printer.md (mounts finger_pair / flange_tool / vacuum_cup, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    zs = BT + ZS
    return {
        "overview": MAIN_CAM,
        "bench_top": ((0.30, -0.06, BT + 0.62), (0.45, -0.06, BT), 22.0),
        "stage": ((0.33, 0.14, zs + 0.09), (0.51, 0.30, zs + 0.003), 30.0),
        "stage_side": ((0.51, 0.08, zs + 0.02), (0.51, 0.30, zs + 0.004), 30.0),
        "dish_top": ((0.36, -0.015, BT + 0.34), (0.46, -0.015, BT + 0.02), 30.0),
        "jig": ((0.24, -0.06, BT + 0.22), (0.345, 0.075, BT + 0.01), 30.0),
        "vial": ((0.75, -0.37, BT + 0.10), (0.60, -0.09, BT + 0.072), 30.0),       # low from the side: the gap under the cap
        "magazine": ((0.24, -0.36, BT + 0.22), (0.335, -0.265, BT + 0.01), 30.0),
    }
