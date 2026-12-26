"""Scene module of the RoboDIY Exam task loosen-recessed-hex-bolt: the hex head of a bolt sits at the bottom of a
narrow blind pocket in a gearbox housing and has to be turned one full turn in its loosening direction.

Coordinates: metres, Z up, robot base at (0, 0, 0.76) on a pedestal; the machine table top is z = 0.70. Everything the
robot or a tool can touch is a PhysX collider; the room and the props are visual only.
Declared mechanism: the thread. The bolt is the link of a fixed-base articulation (/World/Cell/BoltMech); a revolute
joint about its axis has an angular drive with zero stiffness, high damping and a torque limit = the thread friction
torque tau_f (a saturated velocity drive = a Coulomb friction torque). The bolt is seated on its washer: a one-sided
joint limit 0.3 deg past the seat stops it in the tightening direction. The thread hand (which way loosens) and the
hex size are hidden per seed. No axial travel (pitch) is modelled.
"""
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "loosen-recessed-hex-bolt"
TITLE = "Loosen a recessed hex bolt"
GOAL = "Loosen the hex bolt at the bottom of the recessed pocket in the gearbox housing by one full turn."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = ("Tool change and 3D print = assumed black-box service (print time charged) · thread = declared joint with "
          "Coulomb friction torque, seated (one-sided stop) · bolt angle measured")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: hex size (10, 13 or 17 mm) and thread hand."

HEAD_H = {10: 0.0045, 13: 0.0055, 17: 0.0065}
HEAD_GAP = 0.0010     # bearing (washer) face under the hex corners: the hex starts 1.0 mm above the washer
BASE_Z = 0.76
TABLE_Z = 0.70
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.52, 1.42, 1.56), (0.27, 0.0, 0.93), 23.0)
PIP_FOCAL = 34.0
PIP_OFF = (0.0, 0.20, 0.035)          # the video's close-up follows the inspection slot: pip_offset(spec)
MECH = ROOT + "/BoltMech"
PARTS = {"bolt": MECH + "/Bolt"}
THREAD_DAMPING = 100.0      # N*m*s/deg on the thread joint drive (saturates at tau_f)
SEALABLE = {"bolt": False}
DECLARED_JOINTS = [MECH + "/ThreadJoint"]
HDRI = S.SKIES + "/Indoor/autoshop_01_4k.hdr"
CONC = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: housing position and yaw, pocket depth, hex orientation; hidden: the hex size
    (10, 13 or 17 mm across flats, with its head height and washer), the thread friction torque and the thread hand."""
    rng = np.random.default_rng(1000 + int(seed))
    af = int(rng.choice([10, 13, 17]))
    cx, cy = 0.53 + rng.uniform(-0.02, 0.02), -0.03 + rng.uniform(-0.02, 0.02)
    yaw = float(rng.uniform(-12, 12))
    depth = float(rng.uniform(0.055, 0.068))
    hex_yaw = float(rng.uniform(0, 60))
    tau = float(rng.uniform(1.8, 3.5))
    hand = "left" if rng.random() < 0.5 else "right"
    k = HEAD_H[af]
    block = {"size": [0.26, 0.20, 0.10], "top_z": TABLE_Z + 0.10}
    boss_local = [0.035, 0.0]
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    bx, by = cx + c * boss_local[0] - s * boss_local[1], cy + s * boss_local[0] + c * boss_local[1]
    rim = block["top_z"] + 0.085
    head_top = rim - depth
    washer_t = 0.0016
    floor = head_top - k - HEAD_GAP - washer_t
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": TABLE_Z, "robot_base": [0.0, 0.0, BASE_Z],
        "clear_top_z": rim + 0.005,
        "housing": {"center_xy": [float(cx), float(cy)], "yaw_deg": yaw, "block": block, "boss_local_xy": boss_local,
                    "boss_r": 0.035, "boss_rim_z": rim, "pocket_r": 0.014, "slot_half_angle_deg": 18.75,
                    "slot_dir_local_deg": 90.0},
        "bolt": {"af_m": af / 1000.0, "head_h_m": k, "axis_xy": [float(bx), float(by)], "head_top_z": head_top,
                 "hex_yaw_deg": hex_yaw, "mass_kg": 0.05, "washer_d_m": min(1.7 * af, 26.0) / 1000.0,
                 "washer_t_m": washer_t, "pocket_floor_z": floor, "thread_friction_torque_Nm": tau,
                 "pocket_depth_m": depth, "mu": 0.4, "thread_hand": hand},
        "station": {"center_xy": [0.06, 0.60], "top_z": BASE_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["bolt.af_m", "bolt.head_h_m", "bolt.washer_d_m", "bolt.thread_friction_torque_Nm", "bolt.thread_hand"],
    }


def pip_offset(spec):
    h = spec["housing"]; a = math.radians(h["yaw_deg"] + h["slot_dir_local_deg"])
    return (0.24 * math.cos(a), 0.24 * math.sin(a), -0.008)


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.75, 0.85], "z": [TABLE_Z, BASE_Z + 0.70]}


# ------------------------------------------------------------------------------------------------ authoring
def _hex12(af, e_ratio=0.99):
    """Hex outline with slightly truncated corners (real heads): 12 points CCW; flats perpendicular to local x."""
    R = af / math.sqrt(3); rho = R * e_ratio
    t = math.sqrt(max(rho ** 2 - (af / 2) ** 2, 0.0))
    pts = []
    for k in range(6):
        ph = math.radians(60 * k); n = np.array([math.cos(ph), math.sin(ph)]); tp = np.array([-n[1], n[0]])
        pts.append(af / 2 * n - t * tp); pts.append(af / 2 * n + t * tp)
    return pts


def _polyprism(A, path, poly, z0, z1, mat, collider_pm=None):
    pts = [[p[0], p[1], z] for z in (z0, z1) for p in poly]
    h = A.hull(path, pts, mat)
    if collider_pm is not None:
        A.make_collider(h, collider_pm, .0004)
    return h


def add_backdrop(A, spec):
    """Visual-only maintenance bay around the cell: concrete floor, painted block walls (two in view), a pegboard with
    hanging tools, floor safety lines, SimReady shelving, drums and a tote. No collision."""
    P = "/World/Room"; info = {"props": []}
    floor = S.textured(A, "RoomConcrete", CONC + "_Diffuse_2k.jpg", CONC + "_Rough_2k.jpg", CONC + "_nor_gl_2k.jpg",
                       uv=(1.0, 1.0), tint=(.85, .84, .82))
    A.box(P + "/Floor", (0.6, 0.2, -0.006), (6.0, 5.0, 0.012), floor, .001, 2.5)
    wall = S.textured(A, "RoomWall", S.GENERATED + "/wall_paint.png", rough=0.85, uv=(1, 1))
    band = A.mat("WallBand", (.16, .25, .24), .75)
    X0, Y0 = -1.30, -1.55          # back wall plane (x), side wall plane (y)
    A.box(P + "/BackWall", (X0 - 0.06, 0.4, 1.6), (0.12, 5.0, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.6, Y0 - 0.06, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/BackBand", (X0 + 0.002, 0.4, 0.55), (0.006, 5.0, 1.1), band, .001)
    A.box(P + "/SideBand", (0.6, Y0 + 0.002, 0.55), (6.0, 0.006, 1.1), band, .001)
    A.box(P + "/BackSkirt", (X0 + 0.006, 0.4, 0.05), (0.012, 5.0, 0.10), A.mat("Skirt", (.05, .05, .05), .6), .001)
    yl = A.mat("FloorLineYellow", (.85, .65, .05), .55)
    A.box(P + "/LineA", (0.6, Y0 + 0.55, 0.0006), (5.6, 0.07, 0.0012), yl, .0003)
    A.box(P + "/LineB", (X0 + 0.55, 0.4, 0.0006), (0.07, 4.6, 0.0012), yl, .0003)
    # pegboard with hanging tools on the back wall
    peg = S.textured(A, "Pegboard", S.GENERATED + "/pegboard.png", rough=0.8, uv=(1, 1))
    A.box(P + "/Pegboard", (X0 + 0.012, 0.75, 1.45), (0.012, 1.6, 0.9), peg, .002, 0.508)
    steel = A.mat("HangSteel", (.55, .56, .58), .3, 1.)
    redh = A.mat("HangRed", (.6, .07, .05), .45)
    for k in range(7):
        y = 0.12 + k * 0.2; L = 0.18 + 0.03 * (k % 3)
        A.box(P + f"/Tool{k}/Shank", (X0 + 0.03, y, 1.55 - L / 2), (0.012, 0.018, L), steel, .003)
        A.box(P + f"/Tool{k}/Grip", (X0 + 0.03, y, 1.55 + 0.05), (0.022, 0.028, 0.10),
              redh if k % 2 else A.mat("HangBlue", (.08, .2, .5), .45), .006)
    for k in range(4):
        A.prism(P + f"/Socket{k}", (X0 + 0.03, 0.35 + 0.08 * k, 1.12), 0.012 + 0.002 * k, 0.04, steel, 24, axis="X")
    # ceiling fluorescent fixtures (visible in reflections and high views)
    lamp = A.mat("TubeEmissive", (.9, .9, .9), .3, 0, emissive=(9., 9., 8.5))
    for y in (-0.4, 0.9):
        A.box(P + f"/Tube{y:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.3, y, 3.05), (1.5, 0.08, 0.04), lamp, .004)
    # SimReady props (visual only)
    props = [("Shelving", "industrialsteelshelving_a08", (0.55, Y0 + 0.35), 0.0),
             ("DrumA", "steeldrum_a03", (-0.95, -1.15), 0.0), ("DrumB", "steeldrum_a03", (-0.45, -1.22), 30.0),
             ("Tote", "tote_b02", (1.30, -1.05), 0.0)]
    for name, asset, xy, yaw in props:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:  # a missing prop must not break the task scene
            info["props"].append({name: f"skipped: {e}"})
    # work-order sheet on the machine table (visual)
    wo = S.textured(A, "WorkOrder", S.GENERATED + "/work_order_t12.png", rough=0.7)
    q = A.mesh(ROOT + "/WorkOrder", [[0.86, -0.40, TABLE_Z + 0.0008], [0.98, -0.40, TABLE_Z + 0.0008],
                                     [0.98, -0.24, TABLE_Z + 0.0008], [0.86, -0.24, TABLE_Z + 0.0008]], [[0, 1, 2, 3]], wo)
    UsdGeom.PrimvarsAPI(q).GetPrimvar("st").Set([Gf.Vec2f(0, 1), Gf.Vec2f(0, 0), Gf.Vec2f(1, 0), Gf.Vec2f(1, 1)])
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.1, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.33, .33, .32), .85), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # robot pedestal (safety yellow)
    yel = A.mat("PedestalYellow", (.86, .62, .05), .45, .1)
    dark = A.mat("DarkSteel", (.06, .065, .07), .5, .6)
    A.box(ROOT + "/Pedestal/Column", (0, 0, (BASE_Z - 0.02) / 2), (0.22, 0.22, BASE_Z - 0.02), yel, .004)
    A.box(ROOT + "/Pedestal/Top", (0, 0, BASE_Z - 0.01), (0.32, 0.32, 0.02), dark, .002)
    A.box(ROOT + "/Pedestal/Foot", (0, 0, 0.01), (0.44, 0.44, 0.02), dark, .002)
    A.collider_box(ROOT + "/Pedestal/Col", (0, 0, BASE_Z / 2), (0.32, 0.32, BASE_Z), A.pmat("pedestal", .5, .4))
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(ROOT + f"/Pedestal/Anchor_{sx}_{sy}", (sx * 0.18, sy * 0.18, 0.024), 0.008, 0.008, A.mat("Zinc", (.7, .7, .72), .3, 1.), 6)
    # machine table (dark blued steel top with T-slots, welded frame)
    tx0, tx1, ty0, ty1 = 0.22, 1.02, -0.45, 0.45
    top_m = A.texmat("TableSteel", "ambientCG/Metal009_2K-JPG", "Metal009_2K-JPG", color=(.50, .52, .55), uv=(3, 3))
    frame = A.mat("TableFrame", (.12, .16, .20), .55, .3)
    A.box(ROOT + "/Table/Top", ((tx0 + tx1) / 2, (ty0 + ty1) / 2, TABLE_Z - 0.02), (tx1 - tx0, ty1 - ty0, 0.04), top_m, .003, .6)
    A.collider_box(ROOT + "/Table/TopCol", ((tx0 + tx1) / 2, (ty0 + ty1) / 2, TABLE_Z - 0.02), (tx1 - tx0, ty1 - ty0, 0.04),
                   A.pmat("table", .5, .45))
    slot_m = A.mat("TSlot", (.03, .03, .035), .6, .4)
    for yy in (-0.30, -0.15, 0.15, 0.30):
        A.box(ROOT + f"/Table/TSlot{yy:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), ((tx0 + tx1) / 2, yy, TABLE_Z - 0.0004),
              (tx1 - tx0 - 0.002, 0.014, 0.001), slot_m, .0002)
    for x in (tx0 + 0.04, tx1 - 0.04):
        for y in (ty0 + 0.04, ty1 - 0.04):
            A.box(ROOT + f"/Table/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (TABLE_Z - 0.04) / 2),
                  (0.06, 0.06, TABLE_Z - 0.04), frame, .003)
    A.box(ROOT + "/Table/Shelf", ((tx0 + tx1) / 2, 0, 0.16), (tx1 - tx0 - 0.08, ty1 - ty0 - 0.08, 0.02), frame, .002)
    A.box(ROOT + "/Table/ApronX", ((tx0 + tx1) / 2, ty0 + 0.04, TABLE_Z - 0.07), (tx1 - tx0 - 0.08, 0.04, 0.06), frame, .002)
    A.box(ROOT + "/Table/ApronX2", ((tx0 + tx1) / 2, ty1 - 0.04, TABLE_Z - 0.07), (tx1 - tx0 - 0.08, 0.04, 0.06), frame, .002)
    # tool station (cabinet base, hazard rim)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.16, .17, .19), stripe=(.95, .70, .05), cabinet=True)
    info["housing"] = add_housing(A, spec)
    info["props"] = add_props(A, spec)
    return info


def add_housing(A, spec):
    """Cast-iron gearbox housing (static) with the boss pocket, the inspection slot, the washer and the bolt (the link of
    the declared thread mechanism)."""
    st = A.stage; h = spec["housing"]; b = spec["bolt"]
    cx, cy = h["center_xy"]; yaw = h["yaw_deg"]; bl = h["block"]
    paint = A.mat("CastPaint", (.17, .24, .22), .62, .15)
    machined = A.texmat("Machined", "ambientCG/Metal009_2K-JPG", "Metal009_2K-JPG", color=(1.0, 1.0, 1.02), uv=(4, 4))
    zinc = A.mat("BoltZinc", (.72, .72, .70), .28, 1.0)
    pm = A.pmat("cast_iron", .4, .35)
    P = ROOT + "/Housing"
    A.xform(P)
    # base block: rotated box collider + visual
    bx, by, bz = bl["size"]
    A.xform(P + "/Block", (cx, cy, TABLE_Z + bz / 2), yaw)
    A.box(P + "/Block/Visual", (0, 0, 0), (bx, by, bz), paint, .006)
    A.collider_box(P + "/Block/Col", (0, 0, 0), (bx, by, bz), pm)
    # cast ribs, cover screws, nameplate, lifting eye (visual)
    for k, ly in enumerate((-0.07, 0.0, 0.07)):
        A.box(P + f"/Block/RibX{k}", (bx / 2 + 0.004, ly, -0.01), (0.008, 0.012, bz - 0.03), paint, .002)
        A.box(P + f"/Block/RibXn{k}", (-bx / 2 - 0.004, ly, -0.01), (0.008, 0.012, bz - 0.03), paint, .002)
    for k, (lx, ly) in enumerate([(-0.10, -0.08), (-0.10, 0.08), (0.10, -0.08), (0.10, 0.08), (-0.05, -0.085), (-0.05, 0.085)]):
        A.prism(P + f"/Block/CapScrew{k}", (lx, ly, bz / 2 + 0.003), 0.0045, 0.006, A.mat("BlackOxide", (.05, .05, .055), .35, .8), 20)
    A.box(P + "/Block/Nameplate", (-0.06, -by / 2 - 0.0006, 0.005), (0.07, 0.001, 0.035), A.mat("PlateAlu", (.78, .78, .76), .35, .8), .0003)
    A.box(P + "/Block/LiftEye", (-0.09, 0.0, bz / 2 + 0.012), (0.012, 0.03, 0.024), paint, .004)
    # boss: solid part below the pocket floor + ring wall with the inspection slot
    ax, ay = b["axis_xy"]; z0 = TABLE_Z + bz; zf = b["pocket_floor_z"]; zt = h["boss_rim_z"]
    n = 48
    circ = [[h["boss_r"] * math.cos(2 * math.pi * k / n), h["boss_r"] * math.sin(2 * math.pi * k / n)] for k in range(n)]
    A.xform(P + "/Boss", (ax, ay, 0.0))
    _polyprism(A, P + "/Boss/Solid", circ, z0 - 0.001, zf, paint, pm)
    slot_c = (yaw + h["slot_dir_local_deg"]) % 360.0
    slot_top = b["head_top_z"] + 0.022

    def in_slot(adeg):
        d = (adeg - slot_c + 180.0) % 360.0 - 180.0
        return abs(d) < h["slot_half_angle_deg"]
    S.ring_colliders(A, P + "/Boss/Wall", (0, 0), h["pocket_r"], h["boss_r"], zf, zt, pm, n=n, skip=in_slot, visual_mat=paint)
    S.ring_colliders(A, P + "/Boss/WallAboveSlot", (0, 0), h["pocket_r"], h["boss_r"], slot_top, zt, pm, n=n,
                     skip=lambda a: not in_slot(a), visual_mat=paint)
    # machined rim face (visual ring, 0.3 mm proud)
    pts, faces = [], []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        q = ([h["pocket_r"] * math.cos(a0), h["pocket_r"] * math.sin(a0)], [h["boss_r"] * math.cos(a0), h["boss_r"] * math.sin(a0)],
             [h["boss_r"] * math.cos(a1), h["boss_r"] * math.sin(a1)], [h["pocket_r"] * math.cos(a1), h["pocket_r"] * math.sin(a1)])
        i = len(pts); pts += [[x, y, zt + 0.0003] for x, y in q]; faces.append([i, i + 1, i + 2, i + 3])
    A.mesh(P + "/Boss/RimFace", pts, faces, machined, 0.05)
    # pocket floor (static disk) + washer (static)
    _polyprism(A, P + "/Boss/Floor", [[0.0139 * math.cos(2 * math.pi * k / 32), 0.0139 * math.sin(2 * math.pi * k / 32)] for k in range(32)],
               zf - 0.003, zf, A.mat("PocketDark", (.10, .11, .11), .7, .2), pm)
    wr = b["washer_d_m"] / 2
    _polyprism(A, P + "/Boss/Washer", [[wr * math.cos(2 * math.pi * k / 40), wr * math.sin(2 * math.pi * k / 40)] for k in range(40)],
               zf, zf + b["washer_t_m"], zinc, pm)
    # the bolt: link of a fixed-base articulation (the declared thread). Origin = centre of the head's top face.
    # Articulation joint drives have true force/torque limits (plain PhysX joint drive limits act as impulses), so the
    # thread is a revolute joint whose angular drive has stiffness 0, high damping, max torque tau_f: a Coulomb friction
    # torque.
    af = b["af_m"]; k_ = b["head_h_m"]
    PM = MECH; PB = PARTS["bolt"]
    mech = UsdGeom.Xform.Define(st, PM)
    UsdPhysics.ArticulationRootAPI.Apply(mech.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(mech.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    # 255 position iterations: with 64 a socket on the seated head was forced through the hex instead of being stopped by it
    pa.CreateSolverPositionIterationCountAttr(255); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(PM + "/Base", (ax, ay, b["head_top_z"] - k_ - 0.004), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([PM + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(ax), float(ay), float(b["head_top_z"] - k_ - 0.004)))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    S._rigid(A, PB, (ax, ay, b["head_top_z"]), b["hex_yaw_deg"], b["mass_kg"])
    pmb = A.pmat("bolt_steel", b["mu"], b["mu"] - .05)
    poly = _hex12(af)
    _polyprism(A, PB + "/Head", poly, -k_, 0.0, zinc, pmb)
    small = [[0.93 * x, 0.93 * y] for x, y in poly]
    _polyprism(A, PB + "/TopChamfer", small, -0.0003, 0.0002, zinc)               # visual chamfer ring
    A.prism(PB + "/WasherFace", (0, 0, -k_ - HEAD_GAP / 2), af * 0.46, HEAD_GAP, zinc, 32)
    for i, (dx, dy) in enumerate([(-0.0022, 0.0), (0.0022, 0.0)]):                # "8.8" grade marks (visual)
        A.box(PB + f"/Mark{i}", (dx, dy, 0.00022), (0.0012, 0.0025, 0.0001), A.mat("MarkDark", (.25, .25, .25), .6), .00003)
    j = UsdPhysics.RevoluteJoint.Define(st, DECLARED_JOINTS[0])
    j.CreateBody0Rel().SetTargets([PM + "/Base"]); j.CreateBody1Rel().SetTargets([PB])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(k_ + 0.004)))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), b["hex_yaw_deg"]).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(THREAD_DAMPING)
    drv.CreateMaxForceAttr(float(b["thread_friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    # seated on the washer: a dead stop 0.3 deg past the seat in the tightening direction
    lo, hi = (-0.3, 7200.0) if b["thread_hand"] == "right" else (-7200.0, 0.3)
    j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))
    return {"housing_root": P, "bolt": PB, "thread_joint": DECLARED_JOINTS[0],
            "thread_model": f"fixed-base articulation; revolute joint (bolt axis), angular drive stiffness 0, damping "
                            f"{THREAD_DAMPING} N*m*s/deg, max torque tau_f (Coulomb friction torque); one-sided stop at the seat; "
                            f"no axial travel (pitch) modelled"}


def add_props(A, spec):
    """Visual-only maintenance props: an inspection lamp aimed at the slot, a tool cabinet, an oil can, a rag, a tray of
    nuts."""
    P = ROOT + "/Props"; h = spec["housing"]; b = spec["bolt"]
    red = A.mat("CabinetRed", (.55, .05, .04), .4, .3)
    chrome = A.mat("Chrome", (.8, .8, .82), .15, 1.)
    blk = A.mat("PropBlack", (.03, .03, .03), .5)
    # rolling tool cabinet behind the robot (-x side)
    cx, cy = -0.55, -0.55
    A.box(P + "/Cabinet/Body", (cx, cy, 0.48), (0.46, 0.70, 0.86), red, .01)
    for k in range(5):
        z = 0.20 + k * 0.16
        A.box(P + f"/Cabinet/Drawer{k}", (cx + 0.232, cy, z), (0.004, 0.66, 0.13), red, .002)
        A.box(P + f"/Cabinet/Handle{k}", (cx + 0.238, cy, z + 0.045), (0.008, 0.40, 0.012), chrome, .002)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(P + f"/Cabinet/Wheel_{sx}_{sy}", (cx + sx * 0.18, cy + sy * 0.30, 0.04), 0.04, 0.03, blk, 20, axis="Y")
    A.box(P + "/Cabinet/TopMat", (cx, cy, 0.913), (0.44, 0.68, 0.006), A.mat("RubberMat", (.05, .05, .05), .9), .002)
    # inspection lamp on a magnetic base, aimed at the inspection slot
    a = math.radians(h["yaw_deg"] + h["slot_dir_local_deg"]); ax, ay = b["axis_xy"]
    lx, ly = ax + 0.17 * math.cos(a + 0.5), ay + 0.17 * math.sin(a + 0.5)
    A.box(P + "/Lamp/Base", (lx, ly, TABLE_Z + 0.02), (0.05, 0.05, 0.04), blk, .004)
    A.prism(P + "/Lamp/Stem", (lx, ly, TABLE_Z + 0.09), 0.004, 0.10, chrome, 12)
    A.prism(P + "/Lamp/Head", (lx, ly, TABLE_Z + 0.145), 0.012, 0.03, A.mat("LampHead", (.15, .15, .16), .4, .6), 20)
    # oil can, rag, tray of nuts
    A.prism(P + "/OilCan/Body", (0.92, 0.33, TABLE_Z + 0.06), 0.035, 0.12, A.mat("OilCan", (.75, .55, .08), .35, .7), 28)
    A.prism(P + "/OilCan/Spout", (0.92, 0.33, TABLE_Z + 0.16), 0.004, 0.08, chrome, 10)
    A.box(P + "/Rag", (0.86, -0.32, TABLE_Z + 0.006), (0.16, 0.12, 0.012), A.mat("Rag", (.55, .12, .10), .95), .006)
    A.box(P + "/Tray/Base", (0.33, -0.33, TABLE_Z + 0.004), (0.18, 0.12, 0.008), A.mat("TrayBlue", (.08, .18, .38), .5), .002)
    for k in range(4):
        A.prism(P + f"/Tray/Nut{k}", (0.29 + 0.025 * k, -0.33, TABLE_Z + 0.011), 0.007, 0.006, A.mat("BoltZinc", (.72, .72, .70), .28, 1.0), 6)
    return {"lamp_xy": [lx, ly]}


def add_lights(A, spec):
    b = spec["bolt"]; ax, ay = b["axis_xy"]; h = spec["housing"]
    rects = [("KeyWarm", (1.1, 1.7, 2.3), (1.4, 1.0), 1500., 3400.),
             ("FillCool", (2.0, -0.6, 1.9), (1.2, 1.0), 600., 5200.),
             ("TopPanel", (0.3, 0.1, 2.9), (1.8, 0.6), 1400., 4300.),
             ("RimBack", (-1.0, -0.4, 2.0), (0.8, 0.6), 400., 3800.)]
    info = S.add_rect_lights(A, rects, (0.4, 0.0, 0.85), dome=(HDRI, 700., 30.))
    # inspection lamp: a small warm light just outside the slot, shining into the pocket
    a = math.radians(h["yaw_deg"] + h["slot_dir_local_deg"])
    pos = (ax + 0.09 * math.cos(a + 0.35), ay + 0.09 * math.sin(a + 0.35), b["head_top_z"] + 0.010)
    info["inspection_lamp"] = S.add_sphere_light(A, "InspectionLamp", pos, 0.005, 5.0e4, 4300.)
    return info


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Housing" in p or "/BoltMech/Base" in p:
        return "housing"
    if "/Table/" in p:
        return "table"
    if "/Pedestal/" in p:
        return "pedestal"
    return None


def _unwrap_angle(env):
    q = env.part_state("bolt")["quat_wxyz"]
    w, x, y, z = q
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    st = getattr(env, "_bolt_ang", None)
    if st is None:
        st = env._bolt_ang = {"y0": yaw, "prev": yaw, "acc": 0.0}
    d = (yaw - st["prev"] + 180.0) % 360.0 - 180.0
    st["acc"] += d; st["prev"] = yaw
    return st["acc"]


def extra_state(env):
    """Recorded in every trace row: the bolt's net rotation about +z since the start (deg, unwrapped at 30 Hz)."""
    return {"bolt_rotation_deg": round(_unwrap_angle(env), 3)}


def hud(env):
    a = getattr(env, "_bolt_ang", None)
    acc = a["acc"] if a else 0.0
    if env.spec["bolt"]["thread_hand"] == "left":
        return f"Bolt rotation (measured): {acc:+.0f}° · left-hand thread: goal ≤ −360° (clockwise from above)"
    return f"Bolt rotation (measured): {acc:+.0f}° · right-hand thread: goal ≥ +360° (counter-clockwise from above)"


def pip_focus(env):
    b = env.spec["bolt"]
    return np.array([b["axis_xy"][0], b["axis_xy"][1], b["head_top_z"] + 0.020])


def privileged_observation(env):
    """What observe() adds in the privileged mode: the head's pose and the pocket and housing geometry; never the hex
    size, the thread hand or the thread torque."""
    sp = env.spec; b = sp["bolt"]; h = sp["housing"]
    st = env.part_state("bolt")
    return {
        "objects": {"bolt_head": {"top_center_xyz": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                                  "note": "two flats of the hex are perpendicular to the head's local x axis; the hex size and "
                                          "the thread hand (left or right) are not reported"}},
        "fixtures": {"pocket_axis_xy": [round(v, 5) for v in b["axis_xy"]], "pocket_rim_z": round(h["boss_rim_z"], 5),
                     "pocket_diameter_m": 2 * h["pocket_r"], "boss_outer_diameter_m": 2 * h["boss_r"],
                     "housing_center_xy": [round(v, 5) for v in h["center_xy"]], "housing_yaw_deg": round(h["yaw_deg"], 3),
                     "housing_top_z": round(h["block"]["top_z"], 5), "housing_size_m": h["block"]["size"],
                     "inspection_slot_direction_deg": round((h["yaw_deg"] + h["slot_dir_local_deg"]) % 360.0, 2),
                     "worktop_z": TABLE_Z, "robot_base_xyz": sp["robot_base"],
                     "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]},
    }


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width_x_thickness": [18, 15],
                         "finger_width_x_thickness_from_35mm_above_the_tip": [21, 24], "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "housing": ((0.84, 0.30, 1.12), (0.55, -0.03, 0.84), 30.0),
        "pocket": ((0.59, 0.03, 1.36), (0.565, -0.03, 0.82), 50.0),     # from above, down the pocket axis
        "slot": ((0.565, 0.25, 0.835), (0.565, -0.03, 0.83), 45.0),     # level with the inspection slot
    }
