"""Scene module of the RoboDIY Exam task lens-off-the-camera-body.

Take the lens off the camera body and stand it, mount down, on the lens pad.

An electronics service bench in a maintenance bay, two arms (right arm /World/Franka at y = -0.32, left arm
/World/Franka2 at y = +0.32, both facing +x; each with its own tool station). A mirrorless camera body lies on its back
on a foam cradle, a lens (62 mm across, 86 mm long, 0.4 kg) mounted on it, its front up. The lens is locked on its
bayonet: it turns (60 deg counter-clockwise seen from above) only while the release button beside the mount is held
down, and once turned 8 deg the button can be let go; at 60 deg it lifts off. The button sits 4 mm down an 8 mm square
hole in the body's top, 50 mm from the lens's axis toward the left arm: the fingertips (15 x 18 mm) do not enter it.
Turning takes some torque (hidden: 0.20-0.40 N m) and the button a firm press (hidden spring: 2-4 N per mm, 3 mm of
travel). A lens pad (a cork ring) stands on the bench in front of the right arm.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything a tool or the
lens can touch is a real PhysX collider (the bench, the cradle, the body and its top round the button's hole, the
mount's ring, the pad: static; the lens and the button: rigid bodies); the bay around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the bayonet: a D6 joint world -> lens whose twist axis is the lens's axis (world z): turning 0..60 deg, every other
    axis locked; an angular drive on the twist (velocity target 0, damping 1e4) whose force cap the runtime hook sets to
    1000 N m (locked) or to the hidden turning torque (unlocked: while the button is down at least 2 mm, or once the lens
    has turned 8 deg); at 58 deg the hook lowers the joint's break force and torque: the lens lifts off;
  * the button: a D6 joint world -> button: 3 mm of travel down, a linear spring drive (hidden stiffness) back up,
    every other axis locked; its collisions with the body are filtered (the joint guides it).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "lens-off-the-camera-body"
TITLE = "Lens off the camera body"
GOAL = "Take the lens off the camera body and stand it, mount down, on the lens pad."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 72000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · bayonet lock and button = declared joints (torque and spring hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: the bayonet's torque and the button's spring."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.40, -0.65, 1.40), (0.45, 0.0, 0.90), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"lens": ROOT + "/Lens", "button": ROOT + "/Button"}
SEALABLE = {"lens": False, "button": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
BAYONET_J = ROOT + "/Mech/Bayonet"
BUTTON_J = ROOT + "/Mech/Button"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

CRADLE = (0.13, 0.17, 0.020)                  # the foam cradle
BODY = (0.095, 0.135, 0.070)                  # the camera body lying on its back: x, y, height
TOP_T = 0.012                                 # its top plate round the button's hole (the hole goes through it)
FLANGE_R, FLANGE_H = 0.029, 0.006             # the lens: its mount flange
BARREL_R, BARREL_H = 0.031, 0.080             # and its barrel
RING = (0.030, 0.034, 0.003)                  # the mount's ring on the body's top: inner, outer radius, height
LENS_MASS, LENS_MU = 0.40, 0.8
TURN_DEG, FREE_DEG, UNLOCK_DEG = 60.0, 58.0, 8.0
LOCK_NM = 1000.0
BTN_DY, BTN_HOLE = 0.050, 0.008               # the button: from the lens's axis toward +y; its square hole
BTN_R, BTN_H = 0.0028, 0.006                  # the button: radius, height
BTN_DEPTH, BTN_TRAVEL = 0.004, 0.003          # its top below the body's top; how far it goes down
BTN_MASS = 0.010
RELEASE_MM = 2.0
TORQUE = (0.20, 0.40)                         # the bayonet's turning torque (N m; hidden)
SPRING = (2000.0, 4000.0)                     # the button's spring (N/m; hidden)
PAD = (0.050, 0.036, 0.003, 0.006)            # the lens pad: outer, inner radius of its rim; its floor's thickness; the rim above it
BTN_MAX_N = 25.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    cx, cy = 0.48 + j(0.012), 0.0 + j(0.015)
    px, py = 0.40 + j(0.010), -0.20 + j(0.010)
    torque = float(rng.uniform(*TORQUE)); spring = float(rng.uniform(*SPRING))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + CRADLE[2] + BODY[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": top + FLANGE_H + BARREL_H + 0.06,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "camera": {"center_xy": r5([cx, cy]), "body": list(BODY), "top_z": round(top, 5), "cradle": list(CRADLE)},
        "lens": {"xy": r5([cx, cy]), "flange": [FLANGE_R, FLANGE_H], "barrel": [BARREL_R, BARREL_H], "mass": LENS_MASS, "mu": LENS_MU,
                 "bottom_z": round(top, 5), "turn_deg": TURN_DEG, "free_deg": FREE_DEG, "unlock_deg": UNLOCK_DEG, "torque_Nm": round(torque, 4)},
        "button": {"xy": r5([cx, cy + BTN_DY]), "hole": BTN_HOLE, "radius": BTN_R, "top_z": round(top - BTN_DEPTH, 5), "travel": BTN_TRAVEL,
                   "release_mm": RELEASE_MM, "spring_N_per_m": round(spring, 2), "max_N": BTN_MAX_N},
        "pad": {"center_xy": r5([px, py]), "rim_r": [PAD[1], PAD[0]], "top_z": round(BT + PAD[2], 5), "rim_h": PAD[3]},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lens.torque_Nm (how hard the bayonet turns)", "button.spring_N_per_m (how stiff the release button's spring is)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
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
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """ESD service bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a grey-green ESD mat
    on an aluminium-profile frame, a lower shelf, a parts drawer cabinet at its far corner (visual), the arms on riser
    plates."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9); esd = A.mat("ESDMat", (.085, .13, .125), .9)
    edge = A.mat("WorktopEdge", (.16, .16, .17), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.017), (W, D, 0.03), edge, .003, .5)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), esd, .0008, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, 0.0, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2), (0.045, 0.045, BT - 0.032), alu, .004)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    C = P + "/Drawers"; dx, dy = 0.66, 0.62
    A.box(C + "/Body", (dx, dy, BT + 0.09), (0.18, 0.22, 0.18), A.mat("DrawerGrey", (.55, .57, .58), .5, .3), .004)
    for k in range(4):
        A.box(C + f"/Front{k}", (dx - 0.091, dy, BT + 0.025 + 0.043 * k), (0.002, 0.20, 0.036), A.mat("DrawerBlue", (.10, .28, .55), .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _circle(n, r, z, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n)]


def _ring(A, P, x, y, ri, ro, z0, z1, pm, n=24, mat=None):
    half = math.pi / n
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c_, s_ = math.cos(a + da), math.sin(a + da)
            for rr in (ri / math.cos(half), ro / math.cos(half)):
                for z in (z0, z1):
                    pts.append([x + rr * c_, y + rr * s_, z])
        h = A.hull(f"{P}/Seg{k:02d}", pts, mat); A.make_collider(h, pm, .0004)
        if mat is None:
            UsdGeom.Imageable(h).MakeInvisible()


def add_task(A, spec):
    """The cradle, the camera body (its block under the top plate, the plate round the button's square hole), the mount's
    ring, the button (a rigid body), the lens (a rigid body, origin = the middle of its flange's underside: flange and
    barrel), the lens pad."""
    c = spec["camera"]; cx, cy = c["center_xy"]; top = c["top_z"]; X, Y, H = BODY
    black = A.mat("CameraBlack", (.04, .04, .045), .45, .2); grain = A.mat("CameraGrip", (.06, .06, .065), .8)
    foam = A.mat("FoamGrey", (.30, .31, .33), .95); metal = A.mat("MountMetal", (.72, .73, .75), .25, .9)
    pm = A.pmat("camera_body", .5, .45)
    A.box(ROOT + "/Cradle", (cx, cy, BT + CRADLE[2] / 2), CRADLE, foam, .004)
    A.collider_box(ROOT + "/CradleCol", (cx, cy, BT + CRADLE[2] / 2), CRADLE, A.pmat("foam", .8, .7), .0005)
    P = ROOT + "/Camera"; zb = top - H
    A.box(P + "/Block", (cx, cy, zb + (H - TOP_T) / 2), (X, Y, H - TOP_T), black, .006)
    A.collider_box(P + "/BlockCol", (cx, cy, zb + (H - TOP_T) / 2), (X, Y, H - TOP_T), pm, .0005)
    bx, by = spec["button"]["xy"]; h2 = BTN_HOLE / 2; zt = top - TOP_T / 2
    plates = [("TopA", (cx, (cy - Y / 2 + by - h2) / 2), (X, by - h2 - (cy - Y / 2))),
              ("TopB", (cx, (by + h2 + cy + Y / 2) / 2), (X, cy + Y / 2 - (by + h2))),
              ("TopC", ((cx - X / 2 + bx - h2) / 2, by), (bx - h2 - (cx - X / 2), BTN_HOLE)),
              ("TopD", ((bx + h2 + cx + X / 2) / 2, by), (cx + X / 2 - (bx + h2), BTN_HOLE))]
    for n_, (px_, py_), (sx, sy) in plates:
        A.box(P + f"/{n_}", (px_, py_, zt), (sx, sy, TOP_T), black, .001); A.collider_box(P + f"/{n_}Col", (px_, py_, zt), (sx, sy, TOP_T), pm, .0004)
    A.box(P + "/Grip", (cx - X / 2 - 0.012, cy - 0.03, zb + H / 2), (0.024, 0.06, H - 0.01), grain, .008)
    A.box(P + "/Screen", (cx, cy, zb - 0.0002), (X - 0.02, Y - 0.03, 0.0004), A.mat("ScreenGlass", (.02, .03, .05), .1), .0001)
    _ring(A, P + "/MountRing", cx, cy, RING[0], RING[1], top, top + RING[2], pm, mat=metal)
    A.box(P + "/ReleaseMark", (bx, by + h2 + 0.003, top + 0.0002), (0.006, 0.002, 0.0004), A.mat("MarkRed", (.8, .1, .1), .5), .0001)
    # the button
    b = spec["button"]; Bt = PARTS["button"]
    S._rigid(A, Bt, (bx, by, b["top_z"]), 0.0, BTN_MASS)
    h = A.hull(Bt + "/Cap", _circle(16, BTN_R, -BTN_H) + _circle(16, BTN_R, 0.0), A.mat("ButtonSilver", (.75, .76, .78), .3, .8))
    A.make_collider(h, A.pmat("button", .5, .45), .0003)
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(Bt)).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])
    # the lens
    L = PARTS["lens"]
    S._rigid(A, L, (cx, cy, top), 0.0, LENS_MASS)
    pl = A.pmat("lens_grip", LENS_MU, LENS_MU - 0.05)
    h = A.hull(L + "/Flange", _circle(32, FLANGE_R, 0.0) + _circle(32, FLANGE_R, FLANGE_H), metal); A.make_collider(h, pl, .0004)
    h = A.hull(L + "/Barrel", _circle(32, BARREL_R, FLANGE_H) + _circle(32, BARREL_R, FLANGE_H + BARREL_H), black); A.make_collider(h, pl, .0004)
    for k, (z0, z1, col) in enumerate(((0.030, 0.050, (.12, .12, .13)), (0.062, 0.080, (.12, .12, .13)))):
        A.prism(L + f"/GripRing{k}", (0.0, 0.0, (z0 + z1) / 2), BARREL_R + 0.0006, z1 - z0, A.mat(f"LensRubber{k}", col, .95), 48)
    A.prism(L + "/Glass", (0.0, 0.0, FLANGE_H + BARREL_H + 0.0002), BARREL_R - 0.004, 0.0004, A.mat("LensGlass", (.10, .14, .20), .05, .3), 48)
    A.box(L + "/IndexDot", (0.0, BARREL_R + 0.0004, 0.012), (0.004, 0.0008, 0.004), A.mat("IndexWhite", (.95, .95, .95), .4), .0001)
    # the pad: a cork disc, a rim round it
    pd = spec["pad"]; qx, qy = pd["center_xy"]; cork = A.pmat("cork", .7, .6)
    h = A.hull(ROOT + "/PadFloor", _circle(24, PAD[0], BT, qx, qy) + _circle(24, PAD[0], BT + PAD[2], qx, qy), A.mat("Cork2", (.58, .42, .26), .85))
    A.make_collider(h, cork, .0004)
    _ring(A, ROOT + "/PadRim", qx, qy, PAD[1], PAD[0], BT + PAD[2], BT + PAD[2] + PAD[3], cork, n=20, mat=A.mat("Cork", (.62, .45, .28), .85))
    return {"camera": P, "lens": L, "button": Bt}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanisms: the bayonet (a D6 joint world -> lens, its twist axis along world z: 0..60 deg, every other axis locked,
    an angular drive on the twist whose force cap the runtime hook switches) and the button (a D6 joint world -> button:
    3 mm down, a linear spring drive back up)."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; l = spec["lens"]; cx, cy = l["xy"]; top = l["bottom_z"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    qx = Gf.Quatf(float(math.cos(-math.pi / 4)), 0.0, float(math.sin(-math.pi / 4)), 0.0)     # the joint's x = world z
    k = UsdPhysics.Joint.Define(stage, BAYONET_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lens"])])
    kp = k.GetPrim()
    for ax in ("transX", "transY", "transZ", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(kp, "rotX"); la.CreateLowAttr(0.0); la.CreateHighAttr(TURN_DEG)
    d = UsdPhysics.DriveAPI.Apply(kp, "rotX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(LOCK_NM)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(top))); k.CreateLocalRot0Attr(qx)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(qx)
    k.CreateBreakForceAttr(1.0e4); k.CreateBreakTorqueAttr(1.0e4)
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    b = spec["button"]; bx, by = b["xy"]
    kb = UsdPhysics.Joint.Define(stage, BUTTON_J)
    kb.GetBody1Rel().SetTargets([Sdf.Path(PARTS["button"])])
    bp = kb.GetPrim()
    for ax in ("transX", "transY", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(bp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    la = UsdPhysics.LimitAPI.Apply(bp, "transZ"); la.CreateLowAttr(-BTN_TRAVEL); la.CreateHighAttr(0.0)
    d = UsdPhysics.DriveAPI.Apply(bp, "transZ")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(b["spring_N_per_m"])); d.CreateDampingAttr(20.0); d.CreateTargetPositionAttr(0.0)
    d.CreateMaxForceAttr(100.0)
    PhysxSchema.PhysxJointAPI.Apply(bp)
    kb.CreateLocalPos0Attr(Gf.Vec3f(float(bx), float(by), float(b["top_z"]))); kb.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    kb.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); kb.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    kb.CreateCollisionEnabledAttr(False); kb.CreateJointEnabledAttr(True)
    info.update({"bayonet": BAYONET_J, "button": BUTTON_J})
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))



# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Camera" in p: return "camera"
    if "/Cradle" in p: return "cradle"
    if "/Pad" in p: return "pad"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lens_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    turn = math.degrees(math.atan2(float(R[1, 0]), float(R[0, 0])))
    pd = spec["pad"]
    return {"p": p, "tilt": tilt, "turn": turn, "lift": float(p[2] - spec["lens"]["bottom_z"]),
            "pad_r": float(np.hypot(p[0] - pd["center_xy"][0], p[1] - pd["center_xy"][1])), "pad_up": float(p[2] - pd["top_z"])}


def button_down(spec, st):
    return float(spec["button"]["top_z"] - float(st["pos"][2]))


def extra_state(env):
    """30 Hz: lens_turn_deg (how far the lens has turned on its bayonet), lens_lift_mm (its flange's underside above the
    body's top), pad_r_mm, pad_up_mm (its middle from the pad's middle, its underside above the pad), lens_tilt_deg,
    button_mm (how far the button is down); the runtime hook sets the bayonet's drive cap: locked (1000 N m) unless the
    button is down 2 mm or the lens has turned 8 deg (then the hidden turning torque); at 58 deg it lowers the bayonet's
    break force and torque. Events: lens_unlocked, lens_turned (58 deg), lens_off (20 mm up)."""
    st = getattr(env, "_ln", None)
    if st is None:
        st = env._ln = {"unlocked": False, "free": False, "off": False, "ever": False, "changes": []}
    sp = env.spec; g = lens_geom(sp, env.part_state("lens")); bd = button_down(sp, env.part_state("button"))
    tnow = round(float(env.world.current_time), 4)
    if not st["free"]:
        want = bd >= RELEASE_MM / 1000.0 - 1e-5 or g["turn"] > UNLOCK_DEG
        if want != st["unlocked"]:
            st["unlocked"] = want
            dr = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(BAYONET_J), "rotX")
            dr.GetMaxForceAttr().Set(float(sp["lens"]["torque_Nm"]) if want else LOCK_NM)
            st["changes"].append({"joint": BAYONET_J, "change": "rotX drive maxForce -> %s" % ("the turning torque (unlocked)" if want else "1000 N m (locked)"), "t": tnow})
            if want and not st["ever"]:
                st["ever"] = True
                env.event("lens_unlocked", label="the bayonet is unlocked")
        if g["turn"] >= FREE_DEG:
            st["free"] = True
            jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(BAYONET_J))
            jt.GetBreakForceAttr().Set(0.01); jt.GetBreakTorqueAttr().Set(0.0001)
            st["changes"].append({"joint": BAYONET_J, "change": "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (turned 58 deg: the lens lifts off)", "t": tnow})
            env.event("lens_turned", label="the lens is turned to its release angle")
    if not st["off"] and g["lift"] > 0.020:
        st["off"] = True
        env.event("lens_off", label="the lens is off the body")
    return {"lens_turn_deg": round(g["turn"], 2), "lens_lift_mm": round(1000 * g["lift"], 2), "pad_r_mm": round(1000 * g["pad_r"], 2),
            "pad_up_mm": round(1000 * g["pad_up"], 2), "lens_tilt_deg": round(g["tilt"], 2), "button_mm": round(1000 * bd, 3)}


def audit_extra(env):
    st = getattr(env, "_ln", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the bayonet is a D6 joint world -> lens (twist 0..60 deg about world z) with an angular drive whose force "
                    "cap the runtime hook switches between locked (1000 N m) and the hidden turning torque, by the button's depth "
                    "and the lens's turn; at 58 deg it lowers the joint's break force and torque. No pose writes to parts."}


def hud(env):
    try:
        sp = env.spec; g = lens_geom(sp, env.part_state("lens")); bd = button_down(sp, env.part_state("button"))
        return f"Measured: lens turned {g['turn']:.0f} deg, {1000 * g['lift']:.0f} mm up · button {1000 * bd:.1f} mm down"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("lens")["pos"], float) + np.array([0.0, 0.0, 0.04])


def privileged_observation(env):
    sp = env.spec; c = sp["camera"]; b = sp["button"]; pd = sp["pad"]
    ls = env.part_state("lens"); g = lens_geom(sp, ls); bs = env.part_state("button")
    objs = {"lens": {"pos": np.round(ls["pos"], 5).tolist(), "quat_wxyz": np.round(ls["quat_wxyz"], 5).tolist(), "turn_deg": round(g["turn"], 3),
                     "flange_m": [FLANGE_R, FLANGE_H], "barrel_m": [BARREL_R, BARREL_H], "mass_kg": LENS_MASS, "friction": LENS_MU,
                     "note": "pos = the middle of its flange's underside; it turns +60 deg (counter-clockwise seen from above) to come "
                             "off, only while the button is held down (or once turned 8 deg); how hard it turns is not reported"},
            "button": {"pos": np.round(bs["pos"], 5).tolist(), "down_m": round(button_down(sp, bs), 5), "travel_m": BTN_TRAVEL,
                       "note": "pos = the middle of its top; it unlocks the lens when 2 mm down; its spring is not reported"}}
    fx = {"camera": {"center_xy": c["center_xy"], "body_m": list(BODY), "top_z": c["top_z"], "button_hole_m": BTN_HOLE,
                     "button_xy": b["xy"], "button_top_z": b["top_z"], "mount_ring_m": list(RING)},
          "pad": {"center_xy": pd["center_xy"], "rim_r_m": pd["rim_r"], "floor_top_z": pd["top_z"], "rim_h_m": PAD[3]},
          "worktop_z": BT,
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands are
    added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "camera": ((0.90, 0.10, BT + 0.40), (0.48, 0.0, BT + 0.12), 30.0),
        "pad": ((0.70, -0.45, BT + 0.30), (0.40, -0.20, BT + 0.02), 26.0),
    }
