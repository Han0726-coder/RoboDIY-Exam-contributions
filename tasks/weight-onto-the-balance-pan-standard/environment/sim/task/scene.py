"""Scene module of the RoboDIY Exam task weight-onto-the-balance-pan.

Put the 100 g calibration weight on the balance's pan, gently, and close the draft shield.

A molecular-biology lab. On the bench stands an analytical balance: its weighing pan (90 mm across) sits inside a glass
draft shield (170 x 170 mm inside, 150 mm tall) whose only way in is its top: a glass lid that slides back in rails
(up to 130 mm). A 100 g calibration weight (26 mm across, 37 mm tall with its knob) stands on a felt pad on the bench.
The opening is far smaller than the hand (about 200 x 63 mm) and the pan 140 mm below the lid: the stock fingers reach
only 46 mm below the hand. A dropped weight is a damaged balance: it must be set down on the pan, not let fall.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool, the lid or
the weight can touch is a real PhysX collider (the bench, the balance's housing, its glass walls, the rails, the pan,
the felt pad: static; the lid and the weight: rigid bodies); the room around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the lid's slide, a D6 joint world -> lid: along x 0 to 130 mm
(back, away from the robot), every other axis locked, with a capped linear drive along x (velocity target 0, damping
1e4, force cap = the hidden sliding friction, 3-8 N): the lid slides only while pushed with more than that, and stays
where it is let go.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "weight-onto-the-balance-pan"
TITLE = "Weight onto the balance pan"
GOAL = "Put the 100 g calibration weight on the balance's pan, gently, and close the draft shield."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 73000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the lid's slide = declared joint (its friction hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the draft shield's lid slides."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.80, 1.50), (0.45, -0.02, 0.95), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"weight": ROOT + "/Weight", "lid": ROOT + "/Lid"}
SEALABLE = {"weight": False, "lid": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J = ROOT + "/Mech/LidSlide"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

BASE = (0.25, 0.22, 0.090)                    # the balance's housing: x (deep), y (wide), height; its pan 30 mm behind its middle
PAN_R, PAN_UP = 0.045, 0.015                  # the pan: radius; its top above the housing's top
PAN_T = 0.003
INNER, WALL, SHIELD_H = 0.170, 0.004, 0.150   # the draft shield: inside (square), glass, height above the housing
LID_T, LID_GAP = 0.005, 0.0005                # the lid: glass thickness; above the walls' top
SLIDE_MAX = 0.130                             # how far back the lid slides
HANDLE = (0.010, 0.080, 0.012)                # the lid's handle bar near its front edge: x, y, z
LID_BAND = 0.030                              # the metal front edge of the lid (visual): the renderer does not show a part that stands close in front of glass
LID_MASS = 0.30
FRICTION = (3.0, 8.0)                         # the lid's sliding friction (N; hidden)
W_R, W_H = 0.013, 0.024                       # the weight: body radius, height
NECK = (0.006, 0.004)                         # its neck: radius, height
KNOB = (0.008, 0.009)                         # its knob: radius, height
W_MASS, W_MU = 0.100, 0.35
FELT = (0.060, 0.060, 0.003)                  # the felt pad


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.50 + j(0.012), 0.10 + j(0.015)                    # the pan's middle
    fx, fy = 0.38 + j(0.010), -0.20 + j(0.010)                   # the felt pad's middle
    fric = float(rng.uniform(*FRICTION))                         # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    htop = BT + BASE[2]; wall_top = htop + SHIELD_H; lid_z = wall_top + LID_GAP
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": lid_z + LID_T + HANDLE[2] + 0.03,
        "balance": {"pan_xy": r5([bx, by]), "pan_r": PAN_R, "pan_top_z": round(htop + PAN_UP, 5), "housing_top_z": round(htop, 5),
                    "housing": list(BASE), "shield_inner": INNER, "shield_top_z": round(wall_top, 5)},
        "lid": {"size": [INNER + 2 * WALL, INNER + 2 * WALL, LID_T], "bottom_z": round(lid_z, 5), "slide_max": SLIDE_MAX,
                "handle": list(HANDLE), "mass": LID_MASS, "friction_N": round(fric, 3)},
        "weight": {"xy": r5([fx, fy]), "bottom_z": round(BT + FELT[2], 5), "body": [W_R, W_H], "neck": list(NECK), "knob": list(KNOB),
                   "mass": W_MASS, "mu": W_MU},
        "felt": {"center_xy": r5([fx, fy]), "size": list(FELT)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lid.friction_N (how hard the draft shield's lid slides)"],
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
def _circle(n, r, z, x=0.0, y=0.0, phase=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n + phase), y + r * math.sin(2 * math.pi * k / n + phase), z] for k in range(n)]


def add_task(A, spec):
    """The balance (housing, display, pan on its post, the glass draft shield, the rails), the lid (a rigid body: glass
    plate, front frame and handle bar; origin = the middle of its underside, closed), the felt pad and the weight (a
    rigid body: body, neck, knob; origin = the middle of its underside)."""
    b = spec["balance"]; bx, by = b["pan_xy"]; htop = b["housing_top_z"]; wt = b["shield_top_z"]; ptop = b["pan_top_z"]
    white = A.mat("BalanceWhite", (.90, .91, .90), .35, .1); grey = A.mat("BalanceGrey", (.30, .31, .33), .5)
    glass = A.mat("ShieldGlass", (.80, .88, .92), .05, 0.0, opacity=0.22); alu = A.mat("RailAlu", (.72, .74, .76), .3, .9)
    steel = A.mat("PanSteel", (.80, .81, .83), .2, .95); pm = A.pmat("balance", .5, .45); pg = A.pmat("glass", .3, .25)
    P = ROOT + "/Balance"; X, Y, H = BASE; cx = bx - 0.030                       # the housing's middle
    A.box(P + "/Housing", (cx, by, BT + H / 2), (X, Y, H), white, .006)
    A.collider_box(P + "/HousingCol", (cx, by, BT + H / 2), (X, Y, H), pm, .0005)
    A.box(P + "/Display", (cx - X / 2 + 0.005, by, BT + 0.045), (0.010, 0.12, 0.040), A.mat("DisplayGlass", (.05, .10, .08), .1, emissive=(.1, .6, .3)), .002)
    A.box(P + "/Feet", (cx, by, BT + 0.003), (X - 0.02, Y - 0.02, 0.006), grey, .002)
    A.prism(P + "/PanPost", (bx, by, htop + (PAN_UP - PAN_T) / 2), 0.008, PAN_UP - PAN_T, grey, 16)
    h = A.hull(P + "/Pan", _circle(32, PAN_R, ptop - PAN_T, bx, by) + _circle(32, PAN_R, ptop, bx, by), steel)
    A.make_collider(h, A.pmat("pan", .4, .35), .0004)
    A.box(P + "/PanRing", (bx, by, htop + 0.0015), (0.12, 0.12, 0.003), grey, .002)
    s0, s1 = INNER / 2, INNER / 2 + WALL; zc = htop + SHIELD_H / 2
    for n_, c_, sz in (("Front", (bx - s0 - WALL / 2, by), (WALL, INNER + 2 * WALL)), ("Back", (bx + s0 + WALL / 2, by), (WALL, INNER + 2 * WALL)),
                       ("Left", (bx, by + s0 + WALL / 2), (INNER, WALL)), ("Right", (bx, by - s0 - WALL / 2), (INNER, WALL))):
        A.box(P + f"/Wall{n_}", (c_[0], c_[1], zc), (sz[0], sz[1], SHIELD_H), glass, .001)
        A.collider_box(P + f"/Wall{n_}Col", (c_[0], c_[1], zc), (sz[0], sz[1], SHIELD_H), pg, .0004)
    for k, cy in enumerate((by - s1 - 0.005, by + s1 + 0.005)):              # rails: beside the lid, out behind the shield
        x0r, x1r = bx - s1 - 0.004, bx + s1 + SLIDE_MAX + 0.012
        A.box(P + f"/Rail{k}", ((x0r + x1r) / 2, cy, wt + 0.006), (x1r - x0r, 0.008, 0.012), alu, .001)
        A.collider_box(P + f"/Rail{k}Col", ((x0r + x1r) / 2, cy, wt + 0.006), (x1r - x0r, 0.008, 0.012), pm, .0004)
    A.box(P + "/RailStop", (bx + s1 + SLIDE_MAX + 0.008, by, wt + 0.006), (0.008, INNER + 2 * WALL + 0.016, 0.012), alu, .001)
    A.box(P + "/Mast", (bx + s1 + SLIDE_MAX + 0.008, by, (htop + wt) / 2), (0.008, 0.02, wt - htop), alu, .001)
    # the lid
    ld = spec["lid"]; L = PARTS["lid"]; Lx, Ly, Lt = ld["size"]
    S._rigid(A, L, (bx, by, ld["bottom_z"]), 0.0, LID_MASS)
    A.box(L + "/Glass", (LID_BAND / 2, 0.0, Lt / 2), (Lx - LID_BAND, Ly, Lt), glass, .001)
    A.box(L + "/FrontBand", (-Lx / 2 + LID_BAND / 2, 0.0, Lt / 2), (LID_BAND, Ly, Lt), alu, .001)
    A.collider_box(L + "/GlassCol", (0.0, 0.0, Lt / 2), (Lx, Ly, Lt), pg, .0004)
    A.box(L + "/FrontFrame", (-Lx / 2 + 0.006, 0.0, Lt + 0.002), (0.012, Ly - 0.004, 0.004), alu, .001)
    hx = -Lx / 2 + 0.006
    A.box(L + "/Handle", (hx, 0.0, Lt + HANDLE[2] / 2), HANDLE, grey, .002)
    A.collider_box(L + "/HandleCol", (hx, 0.0, Lt + HANDLE[2] / 2), HANDLE, pm, .0004)
    # the felt pad and the weight
    f = spec["felt"]; fx, fy = f["center_xy"]
    A.box(ROOT + "/Felt", (fx, fy, BT + FELT[2] / 2), FELT, A.mat("FeltGreen", (.10, .30, .18), .95), .001)
    A.collider_box(ROOT + "/FeltCol", (fx, fy, BT + FELT[2] / 2), FELT, A.pmat("felt", .7, .6), .0004)
    w = spec["weight"]; W = PARTS["weight"]
    S._rigid(A, W, (fx, fy, w["bottom_z"]), 0.0, W_MASS)
    shiny = A.mat("WeightSteel", (.86, .87, .88), .12, 1.0); pw = A.pmat("weight_steel", W_MU, W_MU - 0.05)
    h = A.hull(W + "/Body", _circle(32, W_R, 0.0) + _circle(32, W_R, W_H), shiny); A.make_collider(h, pw, .0004)
    h = A.hull(W + "/Neck", _circle(16, NECK[0], W_H - 0.0005) + _circle(16, NECK[0], W_H + NECK[1]), shiny); A.make_collider(h, pw, .0003)
    z0 = W_H + NECK[1]
    h = A.hull(W + "/Knob", _circle(24, KNOB[0], z0) + _circle(24, KNOB[0], z0 + KNOB[1] - 0.003) + _circle(16, KNOB[0] - 0.003, z0 + KNOB[1]), shiny)
    A.make_collider(h, pw, .0003)
    return {"balance": P, "lid": L, "weight": W}


def post_build(H, spec):
    """Declared mechanism: the lid's slide = a D6 joint world -> lid: along x 0 to 130 mm, every other axis locked, a
    capped linear drive along x (velocity target 0, damping 1e4, force cap = the hidden sliding friction)."""
    stage = H["stage"]; b = spec["balance"]; bx, by = b["pan_xy"]; ld = spec["lid"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, SLIDE_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    kp = k.GetPrim()
    for ax in ("transY", "transZ", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "transX"); la.CreateLowAttr(0.0); la.CreateHighAttr(SLIDE_MAX)
    dr = UsdPhysics.DriveAPI.Apply(kp, "transX")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(1.0e4); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(ld["friction_N"]))
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(bx), float(by), float(ld["bottom_z"]))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"slide": SLIDE_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Balance/Pan" in p: return "pan"
    if "/Balance" in p: return "balance"
    if "/Felt" in p: return "felt"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def weight_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    b = spec["balance"]
    return {"p": p, "tilt": tilt, "lift": float(p[2] - spec["weight"]["bottom_z"]),
            "pan_r": float(np.hypot(p[0] - b["pan_xy"][0], p[1] - b["pan_xy"][1])), "pan_up": float(p[2] - b["pan_top_z"])}


def lid_open(spec, st):
    return float(np.asarray(st["pos"], float)[0] - spec["balance"]["pan_xy"][0])


def extra_state(env):
    """30 Hz: lid_open_mm (how far the draft shield's lid is slid back), weight_lift_mm (the weight's underside above the
    felt pad), pan_r_mm (its middle from the pan's middle), pan_up_mm (its underside above the pan's top),
    weight_tilt_deg. Events: lid_open (100 mm), weight_on_pan."""
    st = getattr(env, "_bl", None)
    if st is None:
        st = env._bl = {"open": False, "on": False}
    sp = env.spec; g = weight_geom(sp, env.part_state("weight")); lo = lid_open(sp, env.part_state("lid"))
    if not st["open"] and lo > 0.100:
        st["open"] = True
        env.event("lid_open", label="the draft shield is open")
    if not st["on"] and g["pan_r"] < 0.03 and abs(g["pan_up"]) < 0.002:
        st["on"] = True
        env.event("weight_on_pan", label="the weight is on the pan")
    return {"lid_open_mm": round(1000 * lo, 2), "weight_lift_mm": round(1000 * g["lift"], 2), "pan_r_mm": round(1000 * g["pan_r"], 2),
            "pan_up_mm": round(1000 * g["pan_up"], 2), "weight_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "the lid's slide is a D6 joint world -> lid (along x 0..130 mm) with a capped linear drive along x (the "
                    "hidden sliding friction); nothing changes it at run time. No pose writes to parts."}


def hud(env):
    try:
        sp = env.spec; g = weight_geom(sp, env.part_state("weight")); lo = lid_open(sp, env.part_state("lid"))
        return f"Measured: lid {1000 * lo:.0f} mm open · weight {1000 * g['pan_r']:.0f} mm from the pan's middle, {1000 * g['pan_up']:.0f} mm above it"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["balance"]; ld = sp["lid"]; f = sp["felt"]
    ws = env.part_state("weight"); ls = env.part_state("lid"); lo = lid_open(sp, ls)
    hx = float(ls["pos"][0]) - ld["size"][0] / 2 + 0.006
    objs = {"weight": {"pos": np.round(ws["pos"], 5).tolist(), "quat_wxyz": np.round(ws["quat_wxyz"], 5).tolist(),
                       "body_m": [W_R, W_H], "neck_m": list(NECK), "knob_m": list(KNOB), "mass_kg": W_MASS, "friction": W_MU,
                       "note": "pos = the middle of its underside; body 26 mm across and 24 mm tall, a neck, a knob 16 mm across on top"},
            "lid": {"pos": np.round(ls["pos"], 5).tolist(), "open_m": round(lo, 5), "size_m": ld["size"], "slide_max_m": SLIDE_MAX,
                    "handle_center_xyz": [round(hx, 5), round(float(ls["pos"][1]), 5), round(float(ls["pos"][2]) + LID_T + HANDLE[2] / 2, 5)],
                    "handle_m": list(HANDLE),
                    "note": "pos = the middle of its underside; it slides back along +x (open_m from 0, closed, to 0.13); how hard "
                            "it slides is not reported"}}
    fx = {"balance": {"pan_xy": b["pan_xy"], "pan_r_m": PAN_R, "pan_top_z": b["pan_top_z"], "housing_top_z": b["housing_top_z"],
                      "shield_inner_m": INNER, "shield_wall_m": WALL, "shield_top_z": b["shield_top_z"],
                      "opening_note": "when the lid is open by d, the way in is x from pan_x - 0.085 to pan_x - 0.085 + d, y = pan_y +- 0.085"},
          "felt": {"center_xy": f["center_xy"], "size_m": list(FELT), "top_z": round(BT + FELT[2], 5)},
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
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]




def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("weight")["pos"], float) + np.array([0.0, 0.0, 0.02])


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "balance": ((0.15, 0.10, BT + 0.45), (0.50, 0.10, BT + 0.15), 30.0),
        "balance_side": ((0.50, -0.35, BT + 0.25), (0.50, 0.10, BT + 0.15), 28.0),
        "felt": ((0.25, -0.40, BT + 0.30), (0.38, -0.20, BT + 0.02), 28.0),
    }
