"""Scene module of the RoboDIY Exam task slide-under-the-stage-clips.

Put the slide on the microscope's stage under its two clips, its sample under the objective.

A molecular-biology lab. A glass microscope slide (75 x 25 x 1 mm, a frosted label at one end, a stained sample under
a 22 mm cover glass in its middle) lies flat in the recess of a tray on the bench, flush with its rim, its length along y. Beside it stands an
upright microscope facing the robot: its stage (140 x 140 mm) 115 mm above the bench, the objective 16 mm above the
stage's middle under a nosepiece 80 mm across, the head and the arm above and behind. Two spring clips stand on the
stage behind the optical axis, 56 mm apart, their tips pointing toward the robot: a slide pushed in from the front
(toward +x) slides under them and they press it down onto the stage (hidden: how hard; a slide 1 mm thick goes 0.5 mm into
each clip's springy tip, a compliant contact). The slide is too thin to pinch from the tray, and nothing but a reach
under the nosepiece gets to the stage's middle.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the slide
can touch is a real PhysX collider (the bench, the tray, the microscope's base, stage, nosepiece, objective, head and
arm, the clips: static; the slide: a rigid body); the room around is visual only. No declared mechanisms.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "slide-under-the-stage-clips"
TITLE = "Slide under the stage clips"
GOAL = "Put the slide on the microscope's stage under its two clips, its sample under the objective."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 89000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · clip springs = compliant contacts (their stiffness hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the stage clips press."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.15, 0.80, 1.25), (0.48, 0.0, 0.90), 30.0)
PIP_OFF = (-0.12, 0.10, 0.06)
PIP_FOCAL = 40.0
PARTS = {"slide": ROOT + "/Slide"}
SEALABLE = {"slide": True}
DECLARED_JOINTS = []
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

SLIDE = (0.075, 0.025, 0.001)                 # the slide: long (its x), wide, thick
LABEL = 0.020                                 # its frosted label: this long at its +x end
COVER = (0.022, 0.00017)                      # the cover glass in its middle: square, thick
SLIDE_MASS, SLIDE_MU = 0.020, 0.30
TRAY = (0.060, 0.110, 0.0065, 0.0010)         # the slide tray: x, y, height, its recess's depth (the slide's thickness: no edge to pinch)
RIM = (0.013, 0.016)                          # its rims' width at the x and the y sides: the recess is 34 x 78 mm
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
CENTRE_TOL = 0.002


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    mx, my = 0.52 + j(0.012), 0.00 + j(0.015)                    # the optical axis
    tx, ty = 0.38 + j(0.010), -0.22 + j(0.010)                   # the tray
    label_py = bool(rng.uniform() < 0.5)                         # the slide's label toward +y (else -y)
    syaw = (90.0 if label_py else -90.0) + j(5.0)                # the slide's x (toward its label) in the world
    k = float(rng.uniform(*CLIP_K))                              # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + 0.30,
        "microscope": {"axis_xy": r5([mx, my]), "stage_top_z": round(BT + ZS, 5), "stage": list(STAGE),
                       "objective_tip_z": round(BT + ZS + OBJ[1], 5), "objective_r": OBJ[0], "nosepiece": list(NOSE), "head": list(HEAD),
                       "clips_y": r5([my - CLIP_Y, my + CLIP_Y]), "clip_x": r5([mx + v for v in CLIP_X]), "clip_k": round(k, 1)},
        "tray": {"center_xy": r5([tx, ty]), "size": list(TRAY[:3]), "floor_z": round(BT + TRAY[2] - TRAY[3], 5)},
        "slide": {"xy": r5([tx, ty]), "yaw_deg": round(syaw, 3), "size": list(SLIDE), "mass": SLIDE_MASS},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["microscope.clip_k (how hard the stage clips press: their springy tips' contact stiffness)"],
    }
    return spec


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
def _wedge(x0, x1, z0a, z0b, t, y0, y1):
    """A clip piece from x0 to x1: its underside rising from z0a (at x0) to z0b (at x1), t thick, y0..y1 (convex)."""
    return [[x, y, z] for x, zb in ((x0, z0a), (x1, z0b)) for y in (y0, y1) for z in (zb, zb + t)]


def add_task(A, spec):
    """The slide tray (static), the microscope (static: base, pillar, stage, head, nosepiece, objective; eyepieces,
    knobs and lamp visual), the two stage clips (static, their springy tips a compliant contact), the slide (a rigid
    body, origin = the middle of its underside, its x toward its label)."""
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
    # the slide tray
    t = spec["tray"]; tx, ty = t["center_xy"]; Tx, Ty, Th, Td = TRAY
    Tr = ROOT + "/Tray"; tm = A.mat("TrayGrey", (.30, .32, .35), .6); pt = A.pmat("tray", .4, .35)
    A.box(Tr + "/Base", (tx, ty, BT + (Th - Td) / 2), (Tx, Ty, Th - Td), tm, .001)
    A.collider_box(Tr + "/BaseCol", (tx, ty, BT + (Th - Td) / 2), (Tx, Ty, Th - Td), pt, .0003)
    rx, ry = RIM; zr = BT + Th - Td / 2
    for k, (c_, s_) in enumerate((((tx, ty - Ty / 2 + ry / 2, zr), (Tx, ry, Td)), ((tx, ty + Ty / 2 - ry / 2, zr), (Tx, ry, Td)),
                                  ((tx - Tx / 2 + rx / 2, ty, zr), (rx, Ty - 2 * ry, Td)), ((tx + Tx / 2 - rx / 2, ty, zr), (rx, Ty - 2 * ry, Td)))):
        A.box(Tr + f"/Rim{k}", c_, s_, tm, .0002)
        A.collider_box(Tr + f"/Rim{k}Col", c_, s_, pt, .0002)
    # the slide
    sl = spec["slide"]; G = PARTS["slide"]; L, W, T = SLIDE
    S._rigid(A, G, (sl["xy"][0], sl["xy"][1], t["floor_z"]), float(sl["yaw_deg"]), SLIDE_MASS)
    glass = A.mat("SlideGlass", (.80, .88, .90), .05, 0.0, opacity=0.45)
    # clear glass up to the label, an opaque block under it: the renderer shows nothing opaque that lies on the clear glass
    A.box(G + "/Glass", (-LABEL / 2, 0.0, T / 2), (L - LABEL, W, T), glass, .0002)
    A.collider_box(G + "/GlassCol", (0.0, 0.0, T / 2), SLIDE, A.pmat("slide_glass", SLIDE_MU, SLIDE_MU - 0.05), .0002)
    A.box(G + "/Label", (L / 2 - LABEL / 2, 0.0, T / 2), (LABEL, W, T), A.mat("FrostedLabel", (.93, .93, .91), .9), .0002)
    A.box(G + "/LabelInk", (L / 2 - LABEL / 2, 0.0, T + 0.00002), (0.010, 0.014, 0.00004), A.mat("LabelInk", (.15, .15, .55), .6), .00001)
    A.box(G + "/Cover", (0.0, 0.0, T + COVER[1] / 2), (COVER[0], COVER[0], COVER[1]), A.mat("CoverGlass", (.85, .92, .95), .05, 0.0, opacity=0.35), .00002)
    A.prism(G + "/Sample", (0.0, 0.0, T + 0.00003), 0.007, 0.00005, A.mat("SampleStain", (.62, .25, .55), .6), 24)
    return {"microscope": P, "tray": Tr, "slide": G}


def post_build(H, spec):
    """No declared mechanisms (the clips' springs are the compliant contact of their tips' material)."""
    return {}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (-0.4, -1.4, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.40, -0.10, BT + 0.55), (0.30, 0.30), 220., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Microscope/ClipL" in p: return "clip_l"
    if "/Microscope/ClipR" in p: return "clip_r"
    if "/Microscope/Objective" in p: return "objective"
    if "/Microscope/Stage" in p: return "stage"
    if "/Microscope" in p: return "microscope"
    if "/Tray" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def slide_geom(spec, st):
    """The slide from the optical axis: its middle's offset (x, y), its underside above the stage, its yaw (deg, its x
    toward its label), its tilt; how far its back (+x) edge reaches under the clips' flat parts."""
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"]); m = spec["microscope"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    yaw = math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))
    L, W, T = SLIDE
    corners = [p + R @ np.array([sx * L / 2, sy * W / 2, 0.0]) for sx in (-1, 1) for sy in (-1, 1)]
    back = max(float(c[0]) for c in corners)
    return {"dx": float(p[0] - m["axis_xy"][0]), "dy": float(p[1] - m["axis_xy"][1]), "up": float(p[2] - m["stage_top_z"]),
            "yaw": yaw, "tilt": tilt, "under": float(back - m["clip_x"][1]), "z": float(p[2])}


def _clip_force(env, name):
    for k, v in (getattr(env, "contact_tick", None) or {}).items():
        n = k.split("|")
        if name in n and "slide" in n:
            return float(v.get("force_max_N", 0.0))
    return 0.0


def extra_state(env):
    """30 Hz: slide_dx_mm, slide_dy_mm (its middle from the optical axis), slide_up_mm (its underside above the stage),
    slide_yaw_deg, slide_tilt_deg, slide_under_mm (its back edge beyond the clips' tips' flat parts, +x),
    clip_l_N, clip_r_N (the clips' push on the slide over the last 1/30 s). Events: slide_lifted, slide_on_stage,
    slide_clipped."""
    st = getattr(env, "_sc", None)
    if st is None:
        st = env._sc = {"lifted": False, "on": False, "clipped": False}
    sp = env.spec; g = slide_geom(sp, env.part_state("slide")); fl, fr = _clip_force(env, "clip_l"), _clip_force(env, "clip_r")
    if not st["lifted"] and g["z"] > sp["tray"]["floor_z"] + 0.010:
        st["lifted"] = True
        env.event("slide_lifted", label="the slide is out of its tray")
    if not st["on"] and abs(g["up"]) < 0.0005 and abs(g["dx"]) < 0.06 and abs(g["dy"]) < 0.06:
        st["on"] = True
        env.event("slide_on_stage", label="the slide is on the stage")
    if not st["clipped"] and fl > 0.2 and fr > 0.2:
        st["clipped"] = True
        env.event("slide_clipped", label="both clips are on the slide")
    return {"slide_dx_mm": round(1000 * g["dx"], 2), "slide_dy_mm": round(1000 * g["dy"], 2), "slide_up_mm": round(1000 * g["up"], 2),
            "slide_yaw_deg": round(g["yaw"], 2), "slide_tilt_deg": round(g["tilt"], 2), "slide_under_mm": round(1000 * g["under"], 2),
            "clip_l_N": round(fl, 3), "clip_r_N": round(fr, 3)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "no joints; the stage clips are static, their springs the compliant contact of their tips' material (stiffness hidden); "
                    "no pose writes"}


def hud(env):
    try:
        g = slide_geom(env.spec, env.part_state("slide"))
        return f"Measured: slide {1000 * math.hypot(g['dx'], g['dy']):.1f} mm off the axis · {1000 * g['under']:.0f} mm under the clips"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    m = env.spec["microscope"]
    return np.array([m["axis_xy"][0] - 0.01, m["axis_xy"][1], m["stage_top_z"] + 0.005])


def privileged_observation(env):
    sp = env.spec; m = sp["microscope"]; t = sp["tray"]
    ss = env.part_state("slide"); g = slide_geom(sp, ss)
    objs = {"slide": {"pos": np.round(ss["pos"], 5).tolist(), "quat_wxyz": np.round(ss["quat_wxyz"], 5).tolist(), "yaw_deg": round(g["yaw"], 3),
                      "size_m": list(SLIDE), "label_m": LABEL, "cover_glass_m": COVER[0], "mass_kg": SLIDE_MASS, "friction": SLIDE_MU,
                      "under_clips_m": round(g["under"], 5),
                      "note": "pos = the middle of its underside; its x (yaw) toward its frosted label (the last 20 mm at its +x end); "
                              "the cover glass over the sample in its middle; how hard the clips press it is not reported"}}
    fx = {"microscope": {"axis_xy": m["axis_xy"], "stage_top_z": m["stage_top_z"], "stage_m": list(STAGE),
                         "objective_tip_z": m["objective_tip_z"], "objective_r_m": m["objective_r"],
                         "nosepiece": {"r_m": NOSE[0], "bottom_z": round(m["stage_top_z"] + NOSE[1], 5), "top_z": round(m["stage_top_z"] + NOSE[2], 5),
                                       "center_xy": [round(m["axis_xy"][0] + NOSE[3], 5), m["axis_xy"][1]]},
                         "head": {"x_range": [round(m["axis_xy"][0] + HEAD[0], 5), round(m["axis_xy"][0] + HEAD[1], 5)],
                                  "half_width_m": HEAD[2], "bottom_z": round(m["stage_top_z"] + HEAD[3], 5)},
                         "clips": {"y": m["clips_y"], "curl_x": [m["clip_x"][0], m["clip_x"][1]], "flat_x": [m["clip_x"][1], m["clip_x"][2]],
                                   "post_x": m["clip_x"][3], "width_m": CLIP_W, "gap_m": CLIP_GAP,
                                   "note": "static, their tips pointing toward -x; a slide pushed in along +x goes under them; their "
                                           "tips' springs (stiffness) are not reported"}},
          "tray": {"center_xy": t["center_xy"], "floor_z": t["floor_z"], "size_m": list(TRAY[:3]),
                   "recess_m": [round(TRAY[0] - 2 * RIM[0], 4), round(TRAY[1] - 2 * RIM[1], 4), TRAY[3]]},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "further_up": "21 wide, 24 thick from 35 mm above the tip on",
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool / vacuum_cup, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    zs = BT + ZS
    return {
        "overview": MAIN_CAM,
        "stage": ((0.36, -0.14, zs + 0.06), (0.52, 0.0, zs + 0.003), 30.0),
        "stage_side": ((0.52, -0.22, zs + 0.02), (0.52, 0.0, zs + 0.004), 30.0),
        "tray": ((0.30, -0.36, BT + 0.25), (0.38, -0.22, BT + 0.01), 30.0),
    }
