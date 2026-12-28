"""Two-arm camera service on a maintenance bench.

Both lenses, both focusing screens, two bail tongues and two buttons are rigid
bodies. The declared mechanisms are the original release and bayonet, two
spring slides for the bail, the installation bayonet and a two-stage shutter
spring. Screen handling and retention use physical contacts throughout.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "lens-off-the-camera-body"
TITLE = "Service the camera mount"
GOAL = "Exchange the focusing screen and lens, then test the shutter."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 72000
FOOTER = "Tool changes and printing are station services. The bayonets, bail guides and button springs are declared joints."
INTRO_LINE = "Two arms share four prints. Both bayonet resistances, spring settings and shutter pressure points are hidden."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.40, -0.65, 1.40), (0.45, 0.0, 0.90), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"lens": ROOT + "/Lens", "button": ROOT + "/Button"}
PARTS.update({n: ROOT + "/" + n for n in
              ("old_screen", "new_screen", "bail_a", "bail_b", "replacement", "shutter")})
SEALABLE = dict.fromkeys(PARTS, False)
FRICTION_ANCHORS = True
EARS = (("bail_a", -.009), ("bail_b", .009))
SCREEN = (.034, .024, .0015)
SCREEN_DEPTH = .008

DECLARED_JOINTS = [ROOT + "/Mech/" + n for n in ("Bayonet", "Button", "bail_a", "bail_b", "replacement", "shutter")]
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
    spec["service"] = {
        "case": [cx - .122, cy - .048, BT + .017],
        "supply": [cx + .100, cy - .050, BT + .017],
        "stand": [cx + .082, cy - .213, BT + .011],
        "stand_yaw": j(35), "replacement_torque": float(rng.uniform(.5, 1.2)),
        "bail_force": float(rng.uniform(3, 6)), "shutter": [cx + .029, cy - .049, top + .002],
        "first_N": float(rng.uniform(2, 4)), "second_N": float(rng.uniform(7, 10)),
        "first_travel": float(rng.uniform(.00065, .00135)),
    }
    spec["hidden"] += ["service.bail_force", "service.replacement_torque",
                       "service.first_N", "service.second_N", "service.first_travel"]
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
    # Split the original top plate around the optical well. The annulus rounds the opening.
    plates = plates[1:] + [
        ("South", (cx,(cy-Y/2+cy-.027)/2), (X,Y/2-.027)),
        ("North", (cx,(cy+.027+by-h2)/2), (X,by-h2-cy-.027)),
        ("East", (cx+(X/2+.027)/2,cy), (X/2-.027,.054)),
        ("West", (cx-(X/2+.027)/2,cy), (X/2-.027,.054))]
    _ring(A, P+"/Well", cx, cy, .024, .028, top-TOP_T, top, pm, mat=black)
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
    add_service(A, spec, black, metal, pm)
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
    service_joints(stage, spec, qx)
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
    if "/Mirror" in p: return "mirror"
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
    return {**service_state(env), "lens_turn_deg": round(g["turn"], 2), "lens_lift_mm": round(1000 * g["lift"], 2), "pad_r_mm": round(1000 * g["pad_r"], 2),
            "pad_up_mm": round(1000 * g["pad_up"], 2), "lens_tilt_deg": round(g["tilt"], 2), "button_mm": round(1000 * bd, 3)}


def audit_extra(env):
    st = getattr(env, "_ln", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "installation_engaged": getattr(env, "_engaged", False),
            "installation_locked": getattr(env, "_locked", False),
            "note": "The first bayonet releases at 58 degrees. The installation guide engages at aligned "
                    "seating and retains the replacement at its lock notch. The release-plunger drive follows "
                    "the installation cam. The shutter spring changes slope at its first pressure point."}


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
    for name in PARTS.keys() - {"lens", "button"}:
        state = env.part_state(name)
        objs[name] = {k: np.round(state[k], 6).tolist() for k in ("pos", "quat_wxyz")}
    fx["service"] = {k: sp["service"][k] for k in ("case", "supply", "stand", "shutter")}
    fx["service"]["seat"] = [*c["center_xy"], c["top_z"] - SCREEN_DEPTH]
    fx["service"]["tab_local"] = [0., -.015, .0055]
    fx["service"]["focus_indicator"] = getattr(env, "_focus_band", False)
    fx["service"]["lamp"] = getattr(env, "_lamp", False)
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
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 4 prints per episode "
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


# Workshop mechanisms share the original mount axis. Coordinates below are metres.
def add_service(A, spec, black, metal, pm):
    cx, cy = spec["camera"]["center_xy"]
    top = spec["camera"]["top_z"]
    seat = top - SCREEN_DEPTH
    job = spec["service"]
    def block(path, center, size, mat, phys=pm):
        A.box(path, center, size, mat, .00025)
        A.collider_box(path+"Col", center, size, phys, .00015)

    amber = A.mat("FocusAmber", (.98,.52,.04), .4, emissive=(1.,.4,.02))
    green = A.mat("TestGreen", (.04,.85,.12), .3, emissive=(.02,1.,.05))
    red = A.mat("RegisterRed", (.92,.025,.02), .4)
    glass = A.mat("MirrorSilver", (.55,.68,.78), .08,.85)
    block(ROOT+"/Mirror", (cx,cy,seat-.003), (.030,.020,.001), glass)
    for side in (-1,1):
        block(ROOT+f"/Seat/Rail{int(side>0)}", (cx+side*.016,cy,seat-.0015),
              (.0025,.025,.003), metal)
        block(ROOT+f"/Seat/Guide{int(side>0)}", (cx+side*.0186,cy,seat),
              (.0015,.022,.004), black)
        block(ROOT+f"/Seat/Notch{int(side>0)}", (cx+side*.011,cy-.0138,seat),
              (.010,.0015,.004), metal)
    block(ROOT+"/Seat/Rear", (cx,cy+.0138,seat-.0001), (.010,.0015,.004), metal)

    for name, origin, mat in (("old_screen",(cx,cy,seat), A.mat("UsedScreen",(.52,.60,.58),.65)),
                              ("new_screen",job["supply"], A.mat("FreshScreen",(.66,.82,.77),.55))):
        path = PARTS[name]
        S.rigid(A,path,origin,0.,.012)
        block(path+"/Face", (0,0,SCREEN[2]/2), SCREEN, mat)
        block(path+"/TabFoot", (0,-.014,.00075), (.007,.005,.0015), metal)
        block(path+"/Tab", (0,-.015,.0036), (.007,.003,.0068), amber)

    for name,dx in EARS:
        path = PARTS[name]
        S.rigid(A,path,(cx+dx,cy+.012,seat),0.,.018)
        block(path+"/Tongue", (0,-.0005,.00255), (.004,.0048,.0014), metal)
        block(path+"/Ear", (0,.0004,.0048), (.004,.0028,.004), amber)

    for key in ("case","supply","stand"):
        x,y,z = job[key]
        w,d = (.081,.081) if key=="stand" else (.047,.050)
        block(ROOT+"/"+key+"/Floor", (x,y,(BT+z)/2), (w,d,z-BT),
              A.mat("Tray"+key, (.19,.28,.35) if key=="case" else (.30,.36,.31), .8))
        if key=="case":
            for side in (-1,1):
                block(ROOT+f"/case/Wall{int(side>0)}", (x+side*.023,y,z+.002),
                      (.002,.050,.004), black)

    path = PARTS["replacement"]
    S.rigid(A,path,job["stand"],job["stand_yaw"],LENS_MASS)
    grip = A.pmat("replacement_grip",1.,.95)
    for name,r,z0,z1,mat in (("Flange",FLANGE_R,0.,FLANGE_H,metal),
                              ("Barrel",BARREL_R,FLANGE_H,FLANGE_H+BARREL_H,black)):
        h = A.hull(path+"/"+name,_circle(32,r,z0)+_circle(32,r,z1),mat)
        A.make_collider(h, grip, .0004)
    A.prism(path+"/Glass",(0,0,.0862),.026,.0004,glass,40)
    A.box(path+"/Dot",(.028,0,.0863),(.004,.003,.0005),red,.0002)
    A.box(ROOT+"/MountDot",(cx+.036,cy,top+.0002),(.004,.003,.0004),red,.0001)

    x,y,z = job["shutter"]
    path = PARTS["shutter"]
    S.rigid(A,path,(x,y,z),0.,.008)
    h = A.hull(path+"/Button",_circle(20,.0017,-.002)+_circle(20,.0017,0),metal)
    A.make_collider(h,pm,.00015)
    # The raised collar provides space underneath for the switch stroke.
    _ring(A,ROOT+"/ShutterCollar",x,y,.00195,.005,top,top+.005,pm,n=16,mat=black)
    for key,dy,mat in (("Focus",.009,amber),("Ready",.016,green)):
        A.prism(ROOT+"/"+key+"Off",(x+.011,y+dy,top+.0003),.0023,.0006,black,16)
        on=A.prism(ROOT+"/"+key+"On",(x+.011,y+dy,top+.0008),.0023,.0006,mat,16)
        UsdGeom.Imageable(on).MakeInvisible()


def service_joint(stage, name, origin, axis, limits, stiffness, damping, target=0., cap=100., rotation=None):
    joint = UsdPhysics.Joint.Define(stage, ROOT+"/Mech/"+name)
    joint.GetBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
    joint.CreateLocalPos0Attr(Gf.Vec3f(*origin))
    if rotation is not None:
        joint.CreateLocalRot0Attr(rotation)
        joint.CreateLocalRot1Attr(rotation)
    for ax in ("transX","transY","transZ","rotX","rotY","rotZ"):
        lo, hi = limits if ax==axis else (1.,-1.)
        limit = UsdPhysics.LimitAPI.Apply(joint.GetPrim(),ax)
        limit.CreateLowAttr(lo)
        limit.CreateHighAttr(hi)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(),axis)
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(stiffness)
    drive.CreateDampingAttr(damping)
    drive.CreateTargetPositionAttr(target)
    drive.CreateTargetVelocityAttr(0.)
    drive.CreateMaxForceAttr(cap)
    joint.CreateJointEnabledAttr(name!="replacement")
    PhysxSchema.PhysxJointAPI.Apply(joint.GetPrim())
    return joint


def service_joints(stage, spec, qx):
    cx,cy=spec["camera"]["center_xy"]
    top=spec["camera"]["top_z"]
    job=spec["service"]
    for name,dx in EARS:
        service_joint(stage,name,(cx+dx,cy+.012,top-SCREEN_DEPTH),"transY",
                      (0.,.0065),job["bail_force"]/(2*.0045),4.)
    service_joint(stage,"shutter",job["shutter"],"transZ",(-.0024,0.),
                  job["first_N"]/job["first_travel"],8.)
    UsdPhysics.FilteredPairsAPI.Apply(stage.GetPrimAtPath(PARTS["shutter"])).CreateFilteredPairsRel().SetTargets([Sdf.Path(ROOT+"/Camera")])
    service_joint(stage,"replacement",(cx,cy,top),"rotX",(-60.,0.),0.,1e4,
                  cap=job["replacement_torque"],rotation=qx)


def on_contact_wants(a,b):
    return bool({a,b} & {"old_screen","new_screen","replacement","mirror","button","shutter"}) and any(
        n.startswith(("tool:","robot:")) for n in (a,b))


def on_contact(env,a,b,points,friction=()):
    name = next(n for n in (a,b) if not n.startswith(("tool:","robot:")))
    other = b if name == a else a
    if name == "replacement":
        if not getattr(env, "_engaged",False):
            return
        x,y = env.spec["camera"]["center_xy"]
        # Orient each contact manifold's impulses onto the barrel. PhysX reports
        # them on collider 0, while the callback receives alphabetized pair names.
        radial = sum((p[0]-x)*i[0]+(p[1]-y)*i[1] for p,i in points)
        sign = -1 if radial > 0 else 1
        moment = sum((p[0]-x)*i[1]-(p[1]-y)*i[0] for p,i in (*points,*friction))
        env._twist_imp = getattr(env,"_twist_imp",0.) + sign*moment
        return
    from robodiy_sim.env import TOOL_KIND
    if not hasattr(env, "_surface_impulses"):
        env._surface_impulses = {}
    if not hasattr(env, "_tab_contacts"):
        env._tab_contacts = {"old_screen": set(), "new_screen": set()}
    screen = name in env._tab_contacts
    if screen:
        pose = env.part_state(name)
        inv = _R(pose["quat_wxyz"]).T
        pos = np.asarray(pose["pos"])
    # A finger pair has a single public contact name. Split it at the palm's
    # gripping mid-plane before summing impulses so opposite jaws both count.
    left = ":L." in other
    active = left == (env.arm == "left")
    tool = env.tool if active else env.other("tool")
    fingers = other.startswith("tool:") and TOOL_KIND.get(tool) == "fingers"
    if fingers:
        robot = env.robot if active else env.other("robot")
        hp, hq = robot.end_effector.get_world_pose()
        jaw_axis = _R(hq)[:, 1]
    for point, impulse in points:
        point = np.asarray(point)
        impulse = np.asarray(impulse)
        if screen and (inv @ (point - pos))[1] < -.012:
            if np.any(impulse):
                env._tab_contacts[name].add(left)
            continue
        jaw = int((point - hp) @ jaw_axis >= 0) if fingers else 0
        key = (name, other, jaw)
        env._surface_impulses[key] = env._surface_impulses.get(key, 0.) + impulse


def pose_fits(state, target, radius, height, tilt, yaw=None):
    pos=np.array(state["pos"])
    R=_R(state["quat_wxyz"])
    return bool(np.linalg.norm(pos[:2]-target[:2])<=radius and abs(pos[2]-target[2])<=height
                and R[2,2]>math.cos(math.radians(tilt))
                and (yaw is None or abs(math.degrees(math.atan2(R[1,0],R[0,0]))) <= yaw))


def service_state(env):
    spec=env.spec
    job=spec["service"]
    cx,cy=spec["camera"]["center_xy"]
    top=spec["camera"]["top_z"]
    seat=(cx,cy,top-SCREEN_DEPTH)
    gap=[env.part_state(n)["pos"][1]-cy-.012 for n,dx in EARS]
    opened=min(gap)>=.0038
    closed=max(gap)<=.001
    old=env.part_state("old_screen")
    new=env.part_state("new_screen")
    flat=pose_fits(new,seat,.0025,.001,4.,4.)
    if opened:
        env._bail_was_open = True
    if closed and getattr(env, "_bail_was_open", False):
        env._bail_was_open = False
        if flat:
            env.event("bail_click", label="Both keepers return over the new screen")
    cased=pose_fits(old,job["case"],.006,.002,10.)
    def touching(name):
        return {(":L." in k) for k, pair in env.contact_tick.items() if name in k.split("|") and
                ("tool:" in k or "robot:" in k) and pair["force_max_N"]>0}
    bail_arms=touching("bail_a") & touching("bail_b")
    tab_contacts = getattr(env, "_tab_contacts", {})
    def shared(name):
        return opened and any(a != b for a in bail_arms for b in tab_contacts.get(name, ()))
    # Capture the crossing, not a touch after a loose screen has already left the mount.
    heights=[s["pos"][2]-seat[2] for s in (old,new)]
    prev=getattr(env,"_screen_z",heights)
    crossing_ok=[]
    for index,name in enumerate(("old_screen","new_screen")):
        crossing=(prev[0]<.004<=heights[0]) if index==0 else (prev[1]>.004>=heights[1])
        crossing_ok.append(bool(crossing and shared(name) and
                                np.linalg.norm(np.array((old,new)[index]["pos"][:2])-[cx,cy])<=.004))
    env._tab_contacts = {"old_screen": set(), "new_screen": set()}
    env._screen_z=heights
    replacement=env.part_state("replacement")
    twist=abs(getattr(env,"_twist_imp",0.))*30
    env._twist_imp=0.
    rows={name:0. for name in ("mirror","old_screen","new_screen","shutter","button")}
    for (name,*_),imp in getattr(env,"_surface_impulses",{}).items():
        rows[name]+=float(np.linalg.norm(imp))*30
    env._surface_impulses={}
    if (not getattr(env,"_engaged",False) and flat and closed and
            pose_fits(replacement,(cx,cy,top),.002,.0015,3.,4.)):
        j=UsdPhysics.Joint(env.stage.GetPrimAtPath(ROOT+"/Mech/replacement"))
        j.GetJointEnabledAttr().Set(True)
        env._engaged=True
        env.event("bayonet_entered",label="Registration marks aligned, flange seated")
        # The bayonet cam depresses the release plunger until the lock notch arrives.
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(BUTTON_J),"transZ").GetTargetPositionAttr().Set(-.0025)
    R=_R(replacement["quat_wxyz"])
    turn=math.degrees(math.atan2(R[1,0],R[0,0]))
    if getattr(env,"_engaged",False) and not getattr(env,"_locked",False) and turn<=-59.:
        env._locked=True
        limit=UsdPhysics.LimitAPI(env.stage.GetPrimAtPath(ROOT+"/Mech/replacement"),"rotX")
        limit.GetHighAttr().Set(-59.)
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(BUTTON_J),"transZ").GetTargetPositionAttr().Set(0.)
        env.event("bayonet_click",label="Replacement bayonet clicks into its notch")
    force=rows["shutter"]
    depth=job["shutter"][2]-env.part_state("shutter")["pos"][2]
    knee=depth>=job["first_travel"]
    if knee!=getattr(env,"_past_knee",False):
        env._past_knee=knee
        stiffness=8500. if knee else job["first_N"]/job["first_travel"]
        drive=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(ROOT+"/Mech/shutter"),"transZ")
        drive.GetStiffnessAttr().Set(stiffness)
        drive.GetTargetPositionAttr().Set(-job["first_travel"]+job["first_N"]/stiffness if knee else 0.)
    first=bool(knee and job["first_N"]<=force<=job["first_N"]+.9)
    if first!=getattr(env,"_focus_band",False):
        lamp=UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/FocusOn"))
        lamp.MakeVisible() if first else lamp.MakeInvisible()
    env._focus_band=first
    now=float(env.world.current_time)
    if getattr(env,"_locked",False) and first:
        if getattr(env,"_hold_start",None) is None:
            env._hold_start=now
        if now-env._hold_start>=1.:
            env._armed=True
    else:
        env._hold_start=None
    history=(getattr(env,"_shutter_history",[])+[force])[-3:]
    env._shutter_history=history
    if len(history)==3 and np.median(history)>=job["second_N"]:
        env._armed=False
        env._full_press=True
    if getattr(env,"_armed",False) and force<.2 and depth<.0002 and not getattr(env,"_lamp",False):
        env._lamp=True
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/ReadyOn")).MakeVisible()
        env.event("test_passed",label="Shutter released, green test lamp on")
    return {"ears_mm":[round(float(x)*1000,3) for x in gap],"bail_open":bool(opened),
            "bail_closed":bool(closed),"old_exit":crossing_ok[0], "new_entry":crossing_ok[1],"old_cased":cased,"new_flat":flat,
            "engaged":getattr(env,"_engaged",False),"locked":getattr(env,"_locked",False),
            "test_lamp":getattr(env,"_lamp",False),"full_press":getattr(env,"_full_press",False),
            "protected_N":rows,"twist_Nm":twist,"shutter_N":force}
