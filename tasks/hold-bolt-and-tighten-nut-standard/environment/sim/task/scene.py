"""Scene module of the RoboDIY Exam task hold-bolt-and-tighten-nut (Isaac Sim 5.1, two arms).

Hold the bolt's head under the bracket with one arm and tighten the nut at the bottom of the counterbore with the
other until it seats.

A maintenance bay in a warehouse (concrete floor, block wall, steel shelving). Two Franka arms stand side by side on a
steel fitter's bench (right arm /World/Franka at y = -0.32, left arm /World/Franka2 at y = +0.32, both facing +x;
robodiy_sim.bimanual), each with its own tool station. Between them, in front, a steel bracket (fixed): a plate 60 x
100 x 12 mm on two legs, its underside 85 mm above the bench, open toward the arms, and on the plate a boss with a
counterbore 24 mm across and 40 mm deep. An M8 bolt goes up through the plate: its round knurled head (13 mm across, 8
mm tall) hangs under the plate below a 30 mm spacer (8.4 mm across), its shank comes up in the counterbore, where a 13
mm hex nut sits finger-loose on it, 1.5 turns from seated. The bolt turns freely in its hole: turned on its own, the
nut takes the bolt round with it, so one arm must hold the head while the other turns the nut. The closed stock
fingertips (18 x 30 mm) do not fit the counterbore. Which way the nut tightens (its thread hand) and how hard it turns
are hidden.

Coordinates: metres, Z up; bench top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything the arms, the
tools, the nut and the bolt can touch is a real PhysX collider (bench, the bracket's legs and plate, the boss's walls
round a square hole and a 24-sector bore ring, the spacer; the bolt's head: a 24-sided prism, the nut: a hex prism);
the shank and the washer are visual; the bay around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/): the bolt and the nut are the links of a fixed-base
articulation /World/Cell/Mech/BoltArt: the bolt on a revolute joint about its axis with a friction torque of 0.01 N m
(a saturated velocity-0 drive: it acts while the joint turns, and fades when that stops), the nut on a revolute joint
on the bolt with the hidden thread friction (0.06-0.12 N m, the same kind of drive) and limits that let it turn only
the tightening way, 540 deg to its seat (which way is hidden). The nut does not move down the thread (not modelled).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "hold-bolt-and-tighten-nut"
TITLE = "Hold the bolt and tighten the nut"
GOAL = "Hold the bolt's head under the bracket and tighten the nut in the counterbore until it seats."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 42000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · bolt and nut = declared revolute joints (thread hand and friction hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: which way the nut tightens and how hard it turns."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.45, -0.80, 1.42), (0.42, 0.0, 0.90), 28.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 45.0
ART = ROOT + "/Mech/BoltArt"
PARTS = {"bolt": ART + "/Bolt", "nut": ART + "/Nut"}
SEALABLE = {"bolt": False, "nut": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
BOLT_J = ART + "/BoltTurn"
NUT_J = ART + "/NutTurn"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

PLATE = (0.060, 0.100, 0.012)                 # the bracket's plate: x, y, thickness
LEG_H, LEG_T = 0.085, 0.012                   # its two legs (at the plate's y ends): height = the plate's underside
BOSS = (0.060, 0.060, 0.040)                  # the boss on the plate, the counterbore through it
CB_R = 0.012                                  # the counterbore: 24 mm across, 40 mm deep, its floor = the plate's top
HOLE = 0.030                                  # the square hole the boss's walls leave (the bore ring fills its corners)
SPACER_R, SPACER_H = 0.0042, 0.030            # the spacer under the plate, round the shank
WASHER_T = 0.0016
NUT_AF, NUT_H = 0.013, 0.0065                 # the nut: across flats, height
HEAD_D, HEAD_H = 0.013, 0.008                 # the bolt's head: round and knurled (a socket-head cap screw)
NUT_LIFT = 0.0002                             # the nut rides this far above the washer
HEAD_GAP = 0.0003                             # the head this far below the spacer
NUT_MASS, I_NUT = 0.008, 2e-6
BOLT_MASS, I_BOLT = 0.05, 5e-6
BOLT_FRICTION = 0.01                          # N m: the bolt turning in its hole
TIGHT_DEG = 540.0                             # the nut's seat: this far the tightening way
SEATED_TOL = 3.0


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.50 + j(0.015), 0.0 + j(0.020)
    nut_rest, head_rest = float(rng.uniform(0.0, 60.0)), float(rng.uniform(0.0, 60.0))
    sign = 1 if rng.random() < 0.5 else -1    # hidden
    torque = float(rng.uniform(0.06, 0.12))   # hidden
    under = BT + LEG_H; ptop = under + PLATE[2]
    head_top = under - SPACER_H - HEAD_GAP
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": ptop + BOSS[2] + 0.06,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "bracket": {"center_xy": [round(bx, 5), round(by, 5)], "plate": list(PLATE), "under_z": round(under, 5),
                    "plate_top_z": round(ptop, 5), "boss_top_z": round(ptop + BOSS[2], 5)},
        "counterbore": {"center_xy": [round(bx, 5), round(by, 5)], "r": CB_R, "floor_z": round(ptop, 5), "depth": BOSS[2]},
        "head": {"d": HEAD_D, "h": HEAD_H, "top_z": round(head_top, 5), "bottom_z": round(head_top - HEAD_H, 5),
                 "rest_deg": round(head_rest, 3)},
        "nut": {"af": NUT_AF, "h": NUT_H, "bottom_z": round(ptop + WASHER_T + NUT_LIFT, 5), "rest_deg": round(nut_rest, 3),
                "tighten_sign": sign, "friction_torque_Nm": round(torque, 4), "seat_deg": TIGHT_DEG},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["nut.tighten_sign (which way it tightens)", "nut.friction_torque_Nm (how hard it turns)"],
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
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def add_task(A, spec):
    st = A.stage
    b = spec["bracket"]; bx, by = b["center_xy"]; under = b["under_z"]; ptop = b["plate_top_z"]
    steel = A.mat("BracketSteel", (.30, .33, .36), .4, .85); bore = A.mat("BoreDark", (.05, .05, .06), .6)
    zinc = A.mat("NutZinc", (.78, .78, .72), .3, .9); black = A.mat("BoltBlack", (.10, .10, .11), .4, .7)
    pm = A.pmat("bracket_steel", .4, .35)
    P = ROOT + "/Bracket"
    PX, PY, PT = PLATE
    # the legs (at the plate's y ends) and the plate
    for k, sy in (("A", -1), ("B", 1)):
        c = (bx, by + sy * (PY / 2 - LEG_T / 2), BT + LEG_H / 2)
        A.box(f"{P}/Leg{k}", c, (PX, LEG_T, LEG_H), steel, .002)
        A.collider_box(f"{P}/Leg{k}Col", c, (PX, LEG_T, LEG_H), pm, .0003)
        A.box(f"{P}/Foot{k}", (bx, c[1], BT + 0.003), (PX + 0.02, LEG_T + 0.01, 0.006), steel, .002)
    c = (bx, by, under + PT / 2)
    A.box(P + "/Plate", c, (PX, PY, PT), steel, .002)
    A.collider_box(P + "/PlateCol", c, (PX, PY, PT), pm, .0003)
    # the boss: walls round a square hole and a bore ring (the counterbore)
    X, Y, H = BOSS; h = HOLE / 2; zc = ptop + H / 2
    walls = [("L", (bx - (X / 2 + h) / 2, by), ((X / 2 - h), Y)), ("R", (bx + (X / 2 + h) / 2, by), ((X / 2 - h), Y)),
             ("F", (bx, by - (Y / 2 + h) / 2), (HOLE, (Y / 2 - h))), ("B", (bx, by + (Y / 2 + h) / 2), (HOLE, (Y / 2 - h)))]
    for k, cc, sz in walls:
        A.box(f"{P}/Boss{k}", (cc[0], cc[1], zc), (sz[0], sz[1], H), steel, .002)
        A.collider_box(f"{P}/Boss{k}Col", (cc[0], cc[1], zc), (sz[0], sz[1], H), pm, .0003)
    S.ring_colliders(A, P + "/Bore", (bx, by), CB_R, h * math.sqrt(2) + 0.001, ptop, ptop + H, pm, n=24, visual_mat=steel)
    A.prism(P + "/BoreFloor", (bx, by, ptop + 0.0002), CB_R, 0.0004, bore, 32)
    A.prism(P + "/Washer", (bx, by, ptop + WASHER_T / 2), 0.008, WASHER_T, zinc, 32)
    # the spacer under the plate (a static collider round the shank), the shank (visual, part of the bolt below)
    _prism_hull(A, P + "/Spacer", [[bx + x, by + y] for x, y in _poly(SPACER_R, 16)], under - SPACER_H, under, zinc, pm, .0003)
    # ---- the bolt and the nut: a fixed-base articulation (base at the head), the bolt on a revolute joint (friction
    # drive), the nut on a revolute joint on the bolt (friction drive, one-way limits to its seat)
    hd = spec["head"]; n = spec["nut"]; z0 = hd["bottom_z"]
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(ART + "/Base", (float(bx), float(by), float(z0)), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.2); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, ART + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(bx), float(by), float(z0))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    PB, PN = PARTS["bolt"], PARTS["nut"]
    head_r = HEAD_D / 2
    bp = S._rigid(A, PB, (float(bx), float(by), float(z0)), hd["rest_deg"], BOLT_MASS)
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_BOLT, I_BOLT, I_BOLT))
    _prism_hull(A, PB + "/HeadCol", _poly(head_r, 24), 0.0, HEAD_H, None, A.pmat("bolt_knurl", .8, .7), .0003, invisible=True)
    _prism_hull(A, PB + "/Head", _poly(head_r, 48), 0.0004, HEAD_H, black)
    _prism_hull(A, PB + "/HeadChamfer", _poly(head_r * 0.94, 48), 0.0, 0.0004, black)
    _prism_hull(A, PB + "/Socket", _poly(0.0035, 6), -0.0001, 0.0001, A.mat("SocketDark", (.02, .02, .02), .6))
    shank_top = n["bottom_z"] + NUT_H + 0.012
    A.prism(PB + "/Shank", (0.0, 0.0, (HEAD_H + (shank_top - z0)) / 2), 0.004, (shank_top - z0) - HEAD_H, black, 20)
    UsdPhysics.FilteredPairsAPI.Apply(bp).CreateFilteredPairsRel().SetTargets(
        [Sdf.Path(P + "/PlateCol"), Sdf.Path(P + "/Spacer")])
    jb = UsdPhysics.RevoluteJoint.Define(st, BOLT_J)
    jb.CreateBody0Rel().SetTargets([Sdf.Path(ART + "/Base")]); jb.CreateBody1Rel().SetTargets([Sdf.Path(PB)])
    jb.CreateAxisAttr("Z"); jb.CreateCollisionEnabledAttr(False)
    a = math.radians(hd["rest_deg"]) / 2
    jb.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); jb.CreateLocalRot0Attr().Set(Gf.Quatf(float(math.cos(a)), 0.0, 0.0, float(math.sin(a))))
    jb.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jb.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    db = UsdPhysics.DriveAPI.Apply(jb.GetPrim(), "angular")
    db.CreateTypeAttr("force"); db.CreateStiffnessAttr(0.0); db.CreateDampingAttr(0.02); db.CreateTargetVelocityAttr(0.0)
    db.CreateMaxForceAttr(BOLT_FRICTION)
    PhysxSchema.PhysxJointAPI.Apply(jb.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    # the nut: its frame at its underside, on the bolt's axis
    dz = float(n["bottom_z"] - z0)
    nq = math.radians(n["rest_deg"])
    npp = S._rigid(A, PN, (float(bx), float(by), float(n["bottom_z"])), n["rest_deg"], NUT_MASS)
    UsdPhysics.MassAPI(npp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_NUT, I_NUT, I_NUT))
    nr = NUT_AF / math.sqrt(3.0)
    _prism_hull(A, PN + "/Col", _poly(nr, 6), 0.0, NUT_H, None, A.pmat("nut_zinc", .35, .3), .0003, invisible=True)
    _prism_hull(A, PN + "/Vis", _poly(nr, 6), 0.0, NUT_H - 0.0004, zinc)
    _prism_hull(A, PN + "/Chamfer", _poly(nr * 0.93, 6), NUT_H - 0.0004, NUT_H, zinc)
    UsdPhysics.FilteredPairsAPI.Apply(npp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P + "/PlateCol")])
    jn = UsdPhysics.RevoluteJoint.Define(st, NUT_J)
    jn.CreateBody0Rel().SetTargets([Sdf.Path(PB)]); jn.CreateBody1Rel().SetTargets([Sdf.Path(PN)])
    jn.CreateAxisAttr("Z"); jn.CreateCollisionEnabledAttr(False)
    rel = (nq - math.radians(hd["rest_deg"])) / 2                    # the nut's rest relative to the bolt's frame
    jn.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, dz)); jn.CreateLocalRot0Attr().Set(Gf.Quatf(float(math.cos(rel)), 0.0, 0.0, float(math.sin(rel))))
    jn.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jn.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dn = UsdPhysics.DriveAPI.Apply(jn.GetPrim(), "angular")
    dn.CreateTypeAttr("force"); dn.CreateStiffnessAttr(0.0); dn.CreateDampingAttr(0.02); dn.CreateTargetVelocityAttr(0.0)
    dn.CreateMaxForceAttr(float(n["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jn.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    if n["tighten_sign"] > 0:
        jn.CreateLowerLimitAttr(-0.5); jn.CreateUpperLimitAttr(TIGHT_DEG)
    else:
        jn.CreateLowerLimitAttr(-TIGHT_DEG); jn.CreateUpperLimitAttr(0.5)
    return {"bracket": P, "bolt": PB, "nut": PN, "bolt_joint": BOLT_J, "nut_joint": NUT_J}


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual). (The bolt's and the
    nut's joints are the articulation's, built with them.)"""
    from robodiy_sim import bimanual as BIM
    return dict(BIM.add_second_arm(H, spec, None))


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Bracket" in p: return "bracket"
    if "/Bench/" in p: return "bench"
    return None


def _art(env):
    a = getattr(env, "_bn_art", None)
    if a is None:
        from isaacsim.core.prims import SingleArticulation
        a = SingleArticulation(prim_path=ART, name="bolt_art"); a.initialize(); env._bn_art = a
        env._bn_dof = (a.get_dof_index("BoltTurn"), a.get_dof_index("NutTurn"))
    return a


def joints_deg(env):
    """The bolt's turn from rest and the nut's turn on the bolt (deg, counter-clockwise positive)."""
    a = _art(env); q = np.asarray(a.get_joint_positions())
    return math.degrees(float(q[env._bn_dof[0]])), math.degrees(float(q[env._bn_dof[1]]))


def extra_state(env):
    """30 Hz: nut_tight_deg (the nut's turn on the bolt, + = the tightening way; 540 = seated), nut_seated (within 3 deg
    of its seat), bolt_turned_deg (the bolt's turn from rest, counter-clockwise positive); the first time the nut
    seats, the event nut_seated."""
    st = getattr(env, "_bn", None)
    if st is None:
        st = env._bn = {"seated": False, "max": 0.0}
    qb, qn = joints_deg(env)
    t = env.spec["nut"]["tighten_sign"] * qn
    st["max"] = max(st["max"], t)
    seated = t >= TIGHT_DEG - SEATED_TOL
    if seated and not st["seated"]:
        st["seated"] = True
        env.event("nut_seated", tight_deg=round(t, 1), bolt_deg=round(qb, 1), label="the nut has seated")
    return {"nut_tight_deg": round(t, 2), "nut_seated": bool(seated), "nut_max_deg": round(st["max"], 2),
            "bolt_turned_deg": round(qb, 2)}


def hud(env):
    try:
        qb, qn = joints_deg(env); t = env.spec["nut"]["tighten_sign"] * qn
        return (f"Measured: nut turned {t:.0f} deg the tightening way on the bolt (540 to seat) · bolt turned {qb:+.0f} deg "
                f"· active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    b = env.spec["bracket"]
    return np.array([b["center_xy"][0], b["center_xy"][1], b["plate_top_z"]])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def privileged_observation(env):
    sp = env.spec; b = sp["bracket"]; hd = sp["head"]
    sn = env.part_state("nut"); sb = env.part_state("bolt")
    qb, qn = joints_deg(env)
    objs = {"nut": {"pos": np.round(sn["pos"], 5).tolist(), "quat_wxyz": np.round(sn["quat_wxyz"], 5).tolist(),
                    "yaw_deg": round(_yaw(sn["quat_wxyz"]), 3), "on_bolt_deg": round(qn, 3), "af_m": NUT_AF, "h_m": NUT_H,
                    "note": "pos = the middle of the nut's underside; yaw_deg = its turn about z (a corner points along it); "
                            "on_bolt_deg = its turn on the bolt from rest, counter-clockwise positive; which way tightens and how "
                            "hard it turns are not reported; it seats 540 deg the tightening way from rest"},
            "bolt": {"pos": np.round(sb["pos"], 5).tolist(), "quat_wxyz": np.round(sb["quat_wxyz"], 5).tolist(),
                     "yaw_deg": round(_yaw(sb["quat_wxyz"]), 3), "turned_deg": round(qb, 3), "head_d_m": HEAD_D, "head_h_m": HEAD_H,
                     "note": "pos = the middle of the head's underside; a round knurled head (mu 0.8); it turns freely in its hole (about 0.01 N m)"}}
    fx = {"bracket": {"center_xy": b["center_xy"], "plate_m": list(PLATE), "under_z": b["under_z"], "plate_top_z": b["plate_top_z"],
                      "boss_top_z": b["boss_top_z"], "legs": "12 mm thick, at the plate's y ends; the space under the plate is "
                      "open along x", "note": "static"},
          "counterbore": {"center_xy": sp["counterbore"]["center_xy"], "r_m": CB_R, "floor_z": sp["counterbore"]["floor_z"]},
          "spacer": {"r_m": SPACER_R, "z": [round(b["under_z"] - SPACER_H, 5), b["under_z"]]},
          "head": {"center_xyz": [b["center_xy"][0], b["center_xy"][1], round((hd["top_z"] + hd["bottom_z"]) / 2, 5)],
                   "top_z": hd["top_z"], "bottom_z": hd["bottom_z"]},
          "stud": {"r_m": 0.004, "top_z": round(sp["nut"]["bottom_z"] + NUT_H + 0.012, 5)},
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
                         "from_35_mm_above_the_tip": "21 wide, 24 thick",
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
    t = BT + LEG_H + PLATE[2]
    return {
        "overview": MAIN_CAM,
        "bracket_top": ((0.56, -0.07, t + 0.36), (0.50, 0.0, t), 24.0),          # from above, into the counterbore
        "bracket_side": ((0.78, -0.30, BT + 0.12), (0.50, 0.0, BT + 0.06), 26.0),  # from the far side, low: the head under the plate
    }
