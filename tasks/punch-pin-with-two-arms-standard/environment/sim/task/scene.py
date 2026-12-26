"""Scene module of the RoboDIY Exam task punch-pin-with-two-arms (Isaac Sim 5.1, two arms).

Hold the steel block over the bin and drive the dowel pin out of it into the bin; then put the block back on the bench.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). Two Franka arms stand side by side on a
steel fitter's bench (right arm /World/Franka at y = -0.32, left arm /World/Franka2 at y = +0.32, both facing +x;
robodiy_sim.bimanual), each with its own tool station. In front of the left arm a steel block (70 x 36 x 24 mm, 0.47 kg)
lies loose on the bench. Through it, at its centre, runs a reamed hole 6 mm across; a hardened dowel pin (6 mm, 13-16
mm long) is pressed into it, its top 4-7 mm down the hole and its bottom 4 mm up from the block's underside. In front
of the right arm stands an open steel bin. While the block lies on the bench, the bench closes the hole from
below: the pin can only come out if the block is held up off the bench, over the bin, while it is driven out. Nothing sticks out to grip, and
the 6 mm hole is far narrower than the stock fingertips (18 x 15 mm). How hard the press fit holds the pin is
hidden, and in the standard mode how far down it sits (the privileged mode reports its length, which gives the depth).

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything a part can
touch is a real PhysX collider (bench, the bin, the block: four convex blocks round a ring of convex sectors for the
hole, the pin: a 16-sided prism); the bay around is visual only. The bin is static; the block and the pin are free
rigid bodies.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the press fit is a breakable D6 joint between the block
and the pin at its pressed-in pose (transZ along the hole's axis limited to 0 .. +0.5 mm: it resists only the pin being
pushed down through the block; the other axes free: the hole holds it sideways); PhysX breaks it when the push exceeds
the hidden force (12-20 N; the block weighs 4.7 N); then the pin is free and drops out of the hole.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "punch-pin-with-two-arms"
TITLE = "Punch the pin with two arms"
GOAL = "Hold the steel block over the bin and drive the dowel pin out of it into the bin; then put the block back on the bench."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 56000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · press fit = declared breakable joint (push-out force hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: how deep the pin sits and how hard it is pressed in."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.70, 1.40), (0.45, 0.0, 0.88), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
PARTS = {"pin": ROOT + "/Pin", "block": ROOT + "/Block"}
SEALABLE = {"pin": False, "block": False}
DECLARED_JOINTS = [ROOT + "/Retention/"]
FIT_J = ROOT + "/Retention/press_fit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BLOCK = (0.070, 0.036, 0.024)                 # the steel block: x, y, height
BLOCK_MASS = 0.47
HOLE_R = 0.0030                               # the reamed hole (6 mm)
PIN_R = 0.00297                               # the pin's collider (5.94 mm: 0.03 mm clear of the hole)
PIN_UP = 0.004                                # the pin's bottom above the block's underside
RECESS = (0.004, 0.007)                       # the pin's top below the block's top face (hidden)
PUSH_N = (12.0, 20.0)                         # the press fit lets go of a push above this (hidden)
PIN_MASS = 0.015                              # kg (a real 6 x 15 mm steel pin is 3.3 g; heavier for solver stability)
BIN = (0.130, 0.110, 0.035)                   # the bin outside: x, y, height
BIN_WALL, BIN_FLOOR = 0.004, 0.003
SQ = 0.008                                    # half-size of the square round the hole (colliders: a ring inside it)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by, byaw = 0.46 + j(0.015), 0.14 + j(0.010), j(15.0)
    tx, ty = 0.48 + j(0.015), -0.07 + j(0.010)
    recess = float(rng.uniform(*RECESS))      # hidden
    push = float(rng.uniform(*PUSH_N))        # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    length = BLOCK[2] - recess - PIN_UP
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": BT + BLOCK[2] + 0.05,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "block": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 3), "size": list(BLOCK), "mass": BLOCK_MASS, "mu": 0.35},
        "pin": {"r": PIN_R, "length": round(length, 5), "mass": PIN_MASS, "mu": 0.3, "up_m": PIN_UP,
                "recess_m": round(recess, 5), "push_out_force_N": round(push, 4)},
        "bin": {"center_xy": r5([tx, ty]), "size": list(BIN), "floor_z": round(BT + BIN_FLOOR, 5), "top_z": round(BT + BIN[2], 5)},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pin.recess_m (how far down the hole the pin's top sits)",
                   "pin.push_out_force_N (how hard the press fit holds the pin)"],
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
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, 0.0, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.64, 0.62
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube (or bore wall) mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _plate_with_hole(A, path, cx, half, r, z, mat, n=64):
    """Visual face: the square |x - cx|, |y| <= half at height z with a round hole of radius r at (cx, 0)."""
    pts, faces = [], []
    for k in range(n):
        a = 2 * math.pi * k / n; c, s = math.cos(a), math.sin(a)
        m = half / max(abs(c), abs(s))
        pts.append([cx + r * c, r * s, z]); pts.append([cx + m * c, m * s, z])
    for k in range(n):
        q = (k + 1) % n
        faces.append([2 * k, 2 * k + 1, 2 * q + 1, 2 * q])
    return A.mesh(path, pts, faces, mat)


def _box_hull(A, path, c, sz, pm, offset=0.0005):
    lo = np.array(c) - np.array(sz) / 2; hi = np.array(c) + np.array(sz) / 2
    pts = [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
    return h


def add_task(A, spec):
    b = spec["block"]; bx, by = b["center_xy"]; yaw = b["yaw_deg"]; BX, BY, BZ = BLOCK
    pn = spec["pin"]; L = pn["length"]
    steel = A.mat("BlockSteel", (.40, .42, .45), .32, .9)
    ground = A.mat("GroundSteel", (.66, .68, .70), .20, .95)
    dark = A.mat("BlockDark", (.08, .08, .09), .4, .7)
    pm_b = A.pmat("block_steel", b["mu"], b["mu"] - .05)
    # ---- the block: a free steel body, its frame at the centre of its underside
    PB = PARTS["block"]
    prim = S.rigid(A, PB, (bx, by, BT), yaw, b["mass"])
    m = b["mass"]
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(m * (BY ** 2 + BZ ** 2) / 12, m * (BX ** 2 + BZ ** 2) / 12, m * (BX ** 2 + BY ** 2) / 12))
    UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, BZ / 2))
    blocks = [("L", ((-BX / 2 - SQ) / 2, 0), (BX / 2 - SQ, BY)), ("R", ((BX / 2 + SQ) / 2, 0), (BX / 2 - SQ, BY)),
              ("F", (0, (-BY / 2 - SQ) / 2), (2 * SQ, BY / 2 - SQ)), ("B", (0, (BY / 2 + SQ) / 2), (2 * SQ, BY / 2 - SQ))]
    for nm_, c, sz in blocks:
        A.box(PB + "/Body" + nm_, (c[0], c[1], BZ / 2), (sz[0], sz[1], BZ), steel, .0004)
        _box_hull(A, PB + "/Col/" + nm_, (c[0], c[1], BZ / 2), (sz[0], sz[1], BZ), pm_b)
    _plate_with_hole(A, PB + "/HoleTop", 0.0, SQ, HOLE_R, BZ, ground)
    _plate_with_hole(A, PB + "/HoleBottom", 0.0, SQ, HOLE_R, 0.0, ground)
    _tube(A, PB + "/HoleWall", HOLE_R + 0.002, HOLE_R, 0.0, BZ, ground, outer=False, ends=False)
    S.ring_colliders(A, PB + "/Col/Hole", (0.0, 0.0), HOLE_R, SQ * 1.45, 0.0, BZ, pm_b, n=24)
    A.box(PB + "/Chamfer", (BX / 2 - 0.0004, 0, BZ - 0.0004), (0.0008, BY, 0.0008), dark, .0001)
    # ---- the pin: a free hardened-steel body in the hole (pressed in: post_build), its frame at its bottom's centre
    prim = S.rigid(A, PARTS["pin"], (bx, by, BT + PIN_UP), 0.0, pn["mass"])
    I = 2.0e-6                                                              # raised for solver stability
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(I, I, I))
    pts = [[PIN_R * math.cos(2 * math.pi * k / 16), PIN_R * math.sin(2 * math.pi * k / 16), z] for k in range(16) for z in (0.0, L)]
    h = A.hull(PARTS["pin"] + "/Col", np.asarray(pts, float), None)
    A.make_collider(h, A.pmat("pin_steel", pn["mu"], pn["mu"] - .05), 0.0003); UsdGeom.Imageable(h).MakeInvisible()
    A.prism(PARTS["pin"] + "/Body", (0.0, 0.0, L / 2), 0.00299, L - 0.0006, A.mat("PinSteel", (.78, .79, .80), .18, .95), 32)
    A.prism(PARTS["pin"] + "/TopFace", (0.0, 0.0, L - 0.00015), 0.0027, 0.0003, A.mat("PinEnd", (.90, .90, .92), .12, .95), 32)
    # ---- the bin (static)
    t = spec["bin"]; tx, ty = t["center_xy"]; TX, TY, TZ = BIN; w = BIN_WALL
    grey = A.mat("BinGrey", (.22, .25, .28), .5, .6)
    pm_t = A.pmat("bin_steel", .4, .35)
    PT = ROOT + "/Bin"
    A.xform(PT, (tx, ty, BT), 0.0)
    parts = [("Floor", (0, 0, BIN_FLOOR / 2), (TX, TY, BIN_FLOOR)),
             ("WallN", (0, -TY / 2 + w / 2, TZ / 2), (TX, w, TZ)), ("WallP", (0, TY / 2 - w / 2, TZ / 2), (TX, w, TZ)),
             ("WallL", (-TX / 2 + w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ)), ("WallR", (TX / 2 - w / 2, 0, TZ / 2), (w, TY - 2 * w, TZ))]
    for nm_, c, sz in parts:
        A.box(PT + "/" + nm_, c, sz, grey, .0015)
        A.collider_box(PT + "/Col" + nm_, c, sz, pm_t)
    return {"block": PB, "pin": PARTS["pin"], "bin": PT}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); then the declared
    mechanism: the press fit = a breakable D6 joint between the block and the pin at its pressed-in pose: transZ (along
    the hole's axis) limited to 0 .. +0.5 mm (it resists only being pushed down through the block), the other axes free
    (the hole holds the pin sideways); PhysX breaks it when its constraint force exceeds the hidden push-out force."""
    from robodiy_sim import bimanual as BIM
    info = dict(BIM.add_second_arm(H, spec, None))
    stage = H["stage"]; yaw = math.radians(spec["block"]["yaw_deg"]); pn = spec["pin"]
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, FIT_J)
    j.GetBody0Rel().SetTargets([Sdf.Path(PARTS["block"])]); j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["pin"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(0.0); la.CreateHighAttr(0.0005)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(0.0, 0.0, float(PIN_UP)))
    j.CreateLocalRot0Attr(Gf.Quatf(float(math.cos(-yaw / 2)), 0.0, 0.0, float(math.sin(-yaw / 2))))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(pn["push_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    info["press_fit"] = FIT_J
    return info


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Bin" in p: return "bin"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def pin_in_block(env):
    """The pin's centre in the block's frame (m): along the hole's axis above the block's underside, and off the axis."""
    bs = env.part_state("block"); ps = env.part_state("pin")
    R = _R(bs["quat_wxyz"]); L = env.spec["pin"]["length"]
    c = np.asarray(ps["pos"], float) + _R(ps["quat_wxyz"]) @ np.array([0.0, 0.0, L / 2])
    d = R.T @ (c - np.asarray(bs["pos"], float))
    return float(d[2]), float(math.hypot(d[0], d[1]))


def extra_state(env):
    """30 Hz: how far the pin has gone down the hole from its seat (pin_down_mm, along the block's axis); the first drop
    > 0.5 mm means the declared press fit let go (event press_fit_released); how far the block's underside is above
    the bench (block_lift_mm, its frame's height)."""
    st = getattr(env, "_pp", None)
    if st is None:
        st = env._pp = {"freed": False}
    L = env.spec["pin"]["length"]
    za, off = pin_in_block(env)
    down = 1000.0 * ((PIN_UP + L / 2) - za)
    if not st["freed"] and down > 0.5:
        st["freed"] = True
        env.event("press_fit_released", down_mm=round(down, 2), label="declared: the press fit let go of the pin")
    lift = 1000.0 * (float(env.part_state("block")["pos"][2]) - BT)
    return {"pin_down_mm": round(down, 2), "pin_off_axis_mm": round(1000 * off, 2), "pin_freed": bool(st["freed"]),
            "block_lift_mm": round(lift, 2)}


def hud(env):
    try:
        x = extra_state(env)
        return (f"Measured: pin {x['pin_down_mm']:+.1f} mm down its hole · block {x['block_lift_mm']:+.0f} mm off the bench · "
                f"active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    p = np.asarray(env.part_state("block")["pos"], float)
    return p + np.array([0.0, 0.0, BLOCK[2]])


def privileged_observation(env):
    sp = env.spec; pn = sp["pin"]; b = sp["block"]; t = sp["bin"]
    ps = env.part_state("pin"); bs = env.part_state("block")
    objs = {"pin": {"pos": np.round(ps["pos"], 5).tolist(), "quat_wxyz": np.round(ps["quat_wxyz"], 5).tolist(),
                    "diameter_m": 2 * PIN_R, "length_m": pn["length"], "mass_kg": pn["mass"],
                    "note": "pos = the centre of the pin's bottom end; a hardened steel dowel pressed into the block's through "
                            "hole, its top below the block's top face and its bottom 4 mm up from the block's underside"},
            "block": {"pos": np.round(bs["pos"], 5).tolist(), "quat_wxyz": np.round(bs["quat_wxyz"], 5).tolist(),
                      "size_m": list(BLOCK), "mass_kg": b["mass"],
                      "note": "pos = the centre of the block's underside; ground steel (mu 0.35); the hole runs through its "
                              "centre along its local z; it lies loose on the bench"}}
    fx = {"hole": {"diameter_m": 2 * HOLE_R, "note": "a reamed through hole at the block's centre"},
          "press_fit": {"note": "the pin is pressed into the hole: pushed down through the block it lets go above a force "
                                "that is not reported (more than the block weighs), then it drops out"},
          "bin": {"center_xy": t["center_xy"], "outer_size_m": list(BIN), "wall_m": BIN_WALL, "floor_top_z": t["floor_z"],
                  "top_z": t["top_z"]},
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
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist cameras on the hands are added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "block": ((0.72, 0.08, BT + 0.30), (0.47, 0.10, BT + 0.02), 26.0),   # from the front, above: the block on the bench
        "bin": ((0.75, -0.20, BT + 0.34), (0.48, -0.13, BT + 0.06), 24.0),   # the bin and the space above it
    }
