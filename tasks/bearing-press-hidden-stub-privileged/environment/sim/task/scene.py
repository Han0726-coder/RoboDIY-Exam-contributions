"""Scene module of the RoboDIY Exam task bearing-press-hidden-stub.

Press the ball bearing down into its bore until it sits on the bore's floor.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). On a steel fitter's bench stands a steel
bearing housing (120 x 100 x 50 mm, bolted down). In its top face is a bore 30.2 mm across and 12 mm deep; a ball
bearing (30 mm outside, 14 mm bore, 9 mm wide) has been started into it, its underside 0.5 mm in. From the middle of
the bore's floor a shaft stub 13 mm across stands up through the bearing's bore: how far its top stands above the
seated bearing (2-14 mm) is hidden, and so is how hard the bearing goes in (a press fit, 40-60 N). The upright stock
fingertips (18 x 15 mm) do not fit between the stub and the bore's wall (8.6 mm), so they cannot follow the bearing below the
housing's face; a flat driver stops on the stub's top before the bearing is home: a hollow driver that presses only on
the bearing's rings, deep enough to clear the stub, does.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool can touch is
a real PhysX collider (bench, the housing: four blocks round a square round the bore, a ring of convex sectors for the
bore's wall, the bore's floor and the stub; the bearing: a tube, one shape); the bay around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the housing and the bearing are a fixed-base articulation
(/World/Cell/Mech/Press: the housing its root link, fixed to the world by /Mech/Press/Anchor; their collisions with
each other are off: the joint guides the bearing). The bearing slides down the bore on a prismatic joint along z
(/Mech/Press/Fit, 0 to 11.5 mm in) with a friction drive (a saturated velocity-0 drive: the hidden press force).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "bearing-press-hidden-stub"
TITLE = "Bearing press, hidden stub"
GOAL = "Press the ball bearing down into its bore until it sits on the bore's floor."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 57000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · press fit = declared prismatic joint (press force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how far the stub stands up and how hard the bearing goes in."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.45), (0.44, 0.02, 0.86), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
ART = ROOT + "/Mech/Press"
HOUSING = ART + "/Housing"
PARTS = {"bearing": ART + "/Bearing"}
SEALABLE = {"bearing": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
ANCHOR_J = ART + "/Anchor"
FIT_J = ART + "/Fit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

HOUS = (0.120, 0.100, 0.050)                  # the housing block: x, y, height
BORE_R, BORE_D = 0.0151, 0.012                # the bore: radius, depth
BRG_RO, BRG_RI, BRG_W = 0.0150, 0.0070, 0.009  # the bearing: outer and inner radius, width
START_IN = 0.0005                             # the bearing's underside starts this far into the bore
TRAVEL = BORE_D - START_IN                    # 11.5 mm to the floor
STUB_R = 0.0065                               # the shaft stub (13 mm)
STUB_UP = (0.002, 0.014)                      # its top above the seated bearing's top (hidden)
PRESS_N = (40.0, 60.0)                        # the press force (hidden)
SEATED_MM = 11.0                              # pressed this far: seated (0.5 mm from the floor)
SQ = 0.020                                    # half-size of the square round the bore (colliders: a ring inside it)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy, hyaw = 0.48 + j(0.020), 0.05 + j(0.025), j(15.0)
    stub_up = float(rng.uniform(*STUB_UP))    # hidden
    press = float(rng.uniform(*PRESS_N))      # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + HOUS[2]
    seated_top = top - BORE_D + BRG_W
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.05,
        "housing": {"center_xy": r5([hx, hy]), "yaw_deg": round(hyaw, 3), "size": list(HOUS), "top_z": round(top, 5)},
        "bore": {"center_xy": r5([hx, hy]), "radius": BORE_R, "depth": BORE_D, "floor_z": round(top - BORE_D, 5)},
        "bearing": {"r_out": BRG_RO, "r_in": BRG_RI, "width": BRG_W, "start_bottom_z": round(top - START_IN, 5),
                    "travel": TRAVEL, "press_force_N": round(press, 3)},
        "stub": {"r": STUB_R, "top_z": round(seated_top + stub_up, 5), "up_m": round(stub_up, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["stub.up_m / stub.top_z (how far the stub stands above the seated bearing)",
                   "bearing.press_force_N (how hard the bearing goes in)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    info["task"] = add_task(A, spec)
    return info


# ------------------------------------------------------------------------------------------------------------ the bay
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
    """Steel fitter's bench (x -0.34..0.80, y -0.50..0.72; the tool station stands beyond its -y end): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the robot on a riser plate."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    dark = A.mat("BenchDark", (.06, .06, .07), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.50, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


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
    """Visual top face: the square |x - cx|, |y| <= half at height z with a round hole of radius r at (cx, 0)."""
    pts, faces = [], []
    for k in range(n):
        a = 2 * math.pi * k / n; c, s = math.cos(a), math.sin(a)
        m = half / max(abs(c), abs(s))
        pts.append([cx + r * c, r * s, z]); pts.append([cx + m * c, m * s, z])
    for k in range(n):
        q = (k + 1) % n
        faces.append([2 * k, 2 * k + 1, 2 * q + 1, 2 * q])
    return A.mesh(path, pts, faces, mat)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _ring(A, path, r_in, r_out, z0, z1, pm=None, look=None, n=24):
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        ri = r_in / math.cos(math.pi / n)
        pts = [[r * math.cos(a), r * math.sin(a), z] for a in (a0, a1) for r in (ri if pm is not None else r_in, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, look=look, pm=pm)


def _tube_collider(A, path, ro, ri, h, pm, n=48):
    """The bearing's collider: a tube as one shape (a signed distance field of a closed mesh). On the seams of a ring of
    convex sectors a tool's edge met side faces that threw it sideways and made the bearing jump up to 2 mm."""
    ang = [2 * math.pi * k / n for k in range(n)]
    pts = [Gf.Vec3f(r * math.cos(a), r * math.sin(a), z) for r, z in ((ro, 0.0), (ro, h), (ri / math.cos(math.pi / n), 0.0), (ri / math.cos(math.pi / n), h)) for a in ang]
    tri = []
    for k in range(n):
        q = (k + 1) % n
        for a, b, c, d in ((k, q, n + q, n + k), (2 * n + q, 2 * n + k, 3 * n + k, 3 * n + q), (n + k, n + q, 3 * n + q, 3 * n + k), (q, k, 2 * n + k, 2 * n + q)):
            tri += [a, b, c, a, c, d]
    m = UsdGeom.Mesh.Define(A.stage, path); m.CreatePointsAttr(pts); m.CreateSubdivisionSchemeAttr("none")
    m.CreateFaceVertexIndicesAttr(tri); m.CreateFaceVertexCountsAttr([3] * (len(tri) // 3))
    A.make_collider(m.GetPrim(), pm, 0.0003); m.MakeInvisible()
    UsdPhysics.MeshCollisionAPI(m.GetPrim()).CreateApproximationAttr("sdf")
    PhysxSchema.PhysxSDFMeshCollisionAPI.Apply(m.GetPrim()).CreateSdfResolutionAttr(256)


def add_task(A, spec):
    h = spec["housing"]; hx, hy = h["center_xy"]; yaw = h["yaw_deg"]; HX, HY, HZ = HOUS
    st = A.stage
    steel = A.mat("HousingSteel", (.30, .36, .42), .45, .6)
    machined = A.mat("MachinedSteel", (.62, .64, .66), .25, .9)
    dark = A.mat("BoreDark", (.10, .10, .11), .5, .6)
    bolt = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    pm_s = A.pmat("housing_steel", .35, .3)
    # ---- the housing: a fixed-base articulation's root link (anchored), its frame at the bench top under the bore
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    hp = S._rigid(A, HOUSING, (float(hx), float(hy), float(BT)), yaw, 20.0)
    zf = HZ - BORE_D
    blocks = [("L", ((-HX / 2 - SQ) / 2, 0), (HX / 2 - SQ, HY)), ("R", ((HX / 2 + SQ) / 2, 0), (HX / 2 - SQ, HY)),
              ("F", (0, (-HY / 2 - SQ) / 2), (2 * SQ, HY / 2 - SQ)), ("B", (0, (HY / 2 + SQ) / 2), (2 * SQ, HY / 2 - SQ))]
    for nm_, c, sz in blocks:
        A.box(HOUSING + "/Body" + nm_, (c[0], c[1], HZ / 2), (sz[0], sz[1], HZ), steel, .0005)
        _hull(A, HOUSING + "/Col" + nm_, box_pts([c[0] - sz[0] / 2, c[1] - sz[1] / 2, 0.0], [c[0] + sz[0] / 2, c[1] + sz[1] / 2, HZ]), pm=pm_s)
    _hull(A, HOUSING + "/ColBase", box_pts([-SQ, -SQ, 0.0], [SQ, SQ, zf]), pm=pm_s)
    A.box(HOUSING + "/Base", (0, 0, zf / 2), (2 * SQ, 2 * SQ, zf), steel, .0003)
    _ring(A, HOUSING + "/ColBore", BORE_R, SQ * 1.42, zf, HZ, pm=pm_s, n=24)
    _plate_with_hole(A, HOUSING + "/Face", 0.0, SQ, BORE_R, HZ, machined)
    _tube(A, HOUSING + "/BoreWall", BORE_R + 0.002, BORE_R, zf, HZ - 0.0002, machined, outer=False, ends=False)
    A.prism(HOUSING + "/BoreFloor", (0, 0, zf + 0.0001), BORE_R, 0.0002, dark, 48)
    stub_top = spec["stub"]["top_z"] - BT
    stub = [[STUB_R * math.cos(2 * math.pi * k / 24), STUB_R * math.sin(2 * math.pi * k / 24), z] for k in range(24) for z in (zf, stub_top)]
    _hull(A, HOUSING + "/ColStub", stub, pm=pm_s)
    A.prism(HOUSING + "/Stub", (0, 0, (zf + stub_top) / 2), STUB_R, stub_top - zf, machined, 32)
    A.prism(HOUSING + "/StubChamfer", (0, 0, stub_top - 0.0003), STUB_R - 0.0004, 0.0006, dark, 32)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(HOUSING + f"/Bolt{sx + 1}{sy + 1}", (sx * (HX / 2 - 0.012), sy * (HY / 2 - 0.012), HZ + 0.003), 0.006, 0.006, bolt, 6)
    jt = UsdPhysics.FixedJoint.Define(st, ANCHOR_J)
    jt.CreateBody1Rel().SetTargets([Sdf.Path(HOUSING)])
    c, s_ = math.cos(math.radians(yaw) / 2), math.sin(math.radians(yaw) / 2)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(float(hx), float(hy), float(BT))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(c), 0, 0, float(s_)))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    # ---- the bearing: a link on its slide down the bore, its frame at its underside's centre
    b = spec["bearing"]; BP = PARTS["bearing"]
    bp = S._rigid(A, BP, (float(hx), float(hy), float(b["start_bottom_z"])), yaw, 0.03)
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6, 5e-6, 5e-6))
    _tube_collider(A, BP + "/Col", BRG_RO, BRG_RI, BRG_W, A.pmat("bearing_steel", .35, .3))
    chrome = A.mat("BearingChrome", (.80, .81, .83), .15, 1.0); seal = A.mat("SealBlack", (.06, .06, .07), .5, .2)
    _tube(A, BP + "/Outer", BRG_RO, BRG_RO - 0.0022, 0.0, BRG_W, chrome)
    _tube(A, BP + "/Inner", BRG_RI + 0.0022, BRG_RI, 0.0, BRG_W, chrome)
    _tube(A, BP + "/SealTop", BRG_RO - 0.0022, BRG_RI + 0.0022, BRG_W - 0.0006, BRG_W - 0.0004, seal, outer=False, inner=False)
    _tube(A, BP + "/SealBot", BRG_RO - 0.0022, BRG_RI + 0.0022, 0.0004, 0.0006, seal, outer=False, inner=False)
    fj = UsdPhysics.PrismaticJoint.Define(st, FIT_J)
    fj.CreateBody0Rel().SetTargets([Sdf.Path(HOUSING)]); fj.CreateBody1Rel().SetTargets([Sdf.Path(BP)])
    fj.CreateAxisAttr("Z"); fj.CreateCollisionEnabledAttr(False)
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(HZ - START_IN))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLowerLimitAttr(-TRAVEL); fj.CreateUpperLimitAttr(0.0)
    ds = UsdPhysics.DriveAPI.Apply(fj.GetPrim(), "linear")
    ds.CreateTypeAttr("force"); ds.CreateStiffnessAttr(0.0); ds.CreateDampingAttr(1.0e5); ds.CreateTargetVelocityAttr(0.0)
    ds.CreateMaxForceAttr(float(b["press_force_N"]))
    return {"press": ART}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Press/Housing" in p: return "housing"
    if "/Bench/" in p: return "bench"
    return None


def pressed_mm(env):
    """How far the bearing has gone down the bore from where it started (mm)."""
    return 1000.0 * (env.spec["bearing"]["start_bottom_z"] - float(env.part_state("bearing")["pos"][2]))


def extra_state(env):
    """30 Hz: how far the bearing has gone in (bearing_pressed_mm); seated (latched: 11 mm or more: 0.5 mm from the floor;
    event bearing_seated)."""
    st = getattr(env, "_bp", None)
    if st is None:
        st = env._bp = {"seated": False}
    d = pressed_mm(env)
    if not st["seated"] and d >= SEATED_MM:
        st["seated"] = True
        env.event("bearing_seated", pressed_mm=round(d, 2), label="the bearing sits on the bore's floor")
    return {"bearing_pressed_mm": round(d, 2), "bearing_seated": bool(st["seated"])}


def audit_extra(env):
    return {"note": "the bearing is a link of a fixed-base articulation (the housing its root, anchored); it slides down the "
                    "bore on a prismatic joint with a friction drive capped at the hidden press force. No pose writes to parts."}


def hud(env):
    try:
        return f"Measured: bearing {pressed_mm(env):.1f} mm into the bore (home at {1000 * TRAVEL:.1f} mm)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["bearing"]; h = sp["housing"]
    st = env.part_state("bearing")
    objs = {"bearing": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                        "outer_diameter_m": 2 * BRG_RO, "inner_diameter_m": 2 * BRG_RI, "width_m": BRG_W,
                        "pressed_m": round(pressed_mm(env) / 1000.0, 5),
                        "note": "pos = the centre of the bearing's underside (its axis vertical); it slides down the bore; home "
                                "when its underside is on the bore's floor"}}
    fx = {"housing": {"center_xy": h["center_xy"], "yaw_deg": h["yaw_deg"], "size_m": list(HOUS), "top_z": h["top_z"],
                      "note": "steel, bolted to the bench (it does not move)"},
          "bore": {"center_xy": sp["bore"]["center_xy"], "diameter_m": 2 * BORE_R, "floor_z": sp["bore"]["floor_z"]},
          "stub": {"diameter_m": 2 * STUB_R, "note": "a shaft stub from the middle of the bore's floor up through the bearing; "
                                                   "how far it stands up is not reported"},
          "press_fit": {"note": "pushed harder than a force that is not reported, the bearing slides down the bore; pushed less, it only creeps"},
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
    return env.tcp()


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    t = BT + HOUS[2]
    return {
        "overview": MAIN_CAM,
        "housing": ((0.62, -0.16, t + 0.30), (0.48, 0.05, t), 26.0),        # from above, onto the housing's top face
        "side": ((0.75, 0.30, t + 0.12), (0.48, 0.05, t), 30.0),           # low from the side: the bearing and the stub's top
    }
