"""A captive, guarded clamp bolt and swinging yoke above a pin-indexed oxygen outlet."""
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "swap-the-oxygen-regulator"
TITLE = "Oxygen cylinder: regulator, seal and index pins"
GOAL = "Exchange the faulty regulator and outlet seal, match the index pins, and secure the yoke."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = BENCH_Z = 0.80
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((1.16,.87,1.60),(.39,-.015,.89),31.)
PIP_OFF = (.105,.14,.105)
PIP_FOCAL = 40.
FAST_CONTACTS = IK_SMOOTH = FRICTION_ANCHORS = True
VMECH = ROOT + "/Mech/Vent"
HINGE = ROOT + "/Mech/YokePivot"
CARRIER = VMECH + "/LeadSlide"
CLAMP = ROOT + "/Mech/BoltClamp"
PARTS = {n: ROOT + "/" + n for n in ("yoke","old_reg","unit_a","unit_b","cap_a","cap_b","old_seal","new_seal")}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [VMECH, CARRIER, HINGE, CLAMP, ROOT + "/Mech/Snap_"]
VENT_AF, VENT_HEAD_H, VENT_HEAD_GAP = .013, .0055, .001
VENT_BOSS_R, VENT_POCKET_R, VENT_DAMPING = .024, .014, 100.
G_RO_COL = .00895
BAR_LENGTH = .113
PIN_R, HOLE_R, PIN_H = .003, .00355, .014
FOOT_Z = BT + .077
BAR_Z = FOOT_Z + .071
STAND_Z = BT + .047
PATTERNS = [[[ -.021, -.005],[.021,.006]], [[-.021,-.005],[.021,-.007]]]
FOOTER = "Captive thread, pivot, bolt clamp and protective-cap snaps are declared mechanisms."
INTRO_LINE = "Gas isolated. Inspect the two feet and the outlet before fitting a replacement."

def make_spec(seed, variant=None):
    rng = np.random.default_rng(53100 + int(seed))
    def xy(x,y,j=.009):
        return (np.array([x,y])+rng.uniform(-j,j,2)).tolist()
    c = xy(.485,.01)
    bolt = [c[0]+BAR_LENGTH,c[1]]
    head = BAR_Z + .024
    depth = float(rng.uniform(.055,.063))
    pattern = int(rng.integers(2))
    swap = int(rng.integers(2))
    return dict(task=TASK_ID,seed=int(seed),units="m",worktop_z=BT,
        robot_base=[0.,0.,BT+.012],clear_top_z=head+depth+.01,
        station={"center_xy":[-.05,-.60],"top_z":BT+.30,"opening":[.25,.15],"depth":.27},
        valve={"center_xy":c,"yaw_deg":0.,"top_z":FOOT_Z,"pins":PATTERNS[pattern]},
        vent={"axis_xy":bolt,"rim_z":head+depth,"head_top_z":head,"mount_z":BAR_Z+.009,
              "pocket_floor_z":head-VENT_HEAD_H-VENT_HEAD_GAP-.0016,"af_m":VENT_AF,
              "hex_yaw_deg":float(rng.uniform(0,60)),"washer_d_m":.022,"washer_t_m":.0016,
              "slot_local_deg":50.,"slot_half_deg":18.75,"head_h_m":VENT_HEAD_H,
              "mass_kg":.05,"mu":.40,"thread_hand":rng.choice(["right","left"]).item(),
              "thread_friction_torque_Nm":float(rng.uniform(.65,1.15))},
        gasket={"r_in":.006,"r_out":.009,"t":.003,"mass":.0015,"mu":.85},
        # The ring stands 0.06 mm proud: the foot bears on it and on the broad face. Prouder, the foot rocks on the ring alone.
        groove_z=FOOT_Z-.00294, tray_xy=xy(.305,-.16),tray_z=BT+.018,
        red_xy=xy(.260,.205),scrap_xy=xy(.465,.245),waste_xy=xy(.655,-.075),
        stands={"a":xy(.355,-.325),"b":xy(.565,-.325)},
        holes={"a":PATTERNS[swap],"b":PATTERNS[1-swap]},
        snaps={k:float(rng.uniform(2.4,4.0)) for k in "ab"},
        thread_start_deg=float(rng.uniform(0,360)),
        hidden=["thread_start_deg","vent.thread_hand","vent.thread_friction_torque_Nm","snaps"])
def workspace(spec):
    return {"x":[-.35,.95],"y":[-.80,.80],"z":[BT-.005,BT+.75]}


def _rot(yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s], [s, c]])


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


def _sector(cx, cy, yaw, r0, r1, a0, a1, n=2):
    """Annulus sector polygon (world xy) between radii r0..r1 and body-frame angles a0..a1 (deg)."""
    R = _rot(yaw); out = []
    for k in range(n + 1):
        a = math.radians(a0 + (a1 - a0) * k / n); out.append([r1 * math.cos(a) / math.cos(math.radians((a1 - a0) / (2 * n))), r1 * math.sin(a) / math.cos(math.radians((a1 - a0) / (2 * n)))])
    for k in range(n, -1, -1):
        a = math.radians(a0 + (a1 - a0) * k / n); out.append([r0 * math.cos(a), r0 * math.sin(a)])
    return [(np.array([cx, cy]) + R @ np.array(p)).tolist() for p in out]


def _gasket(A, path, xyz, yaw, spec, mat):
    g = spec["gasket"]
    S._rigid(A, path, xyz, yaw, g["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(path)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("gasket_rubber", g["mu"], g["mu"] - .1)
    n = 24; h2 = g["t"] / 2
    for k in range(n):
        poly = _sector(0.0, 0.0, 0.0, g["r_in"] / math.cos(math.pi / n), G_RO_COL, 360.0 * k / n, 360.0 * (k + 1) / n, n=1)
        h = A.hull(path + f"/Col/S{k:02d}", [[x, y, z] for x, y in poly for z in (-h2, h2)], None)
        A.make_collider(h, pm, .00015); UsdGeom.Imageable(h).MakeInvisible()
    pts, faces = [], []
    m = 96
    for k in range(m):
        a0, a1 = 2 * math.pi * k / m, 2 * math.pi * (k + 1) / m
        for (ra, rb_, za, zb) in ((g["r_in"], g["r_out"], h2, h2), (g["r_out"], g["r_in"], -h2, -h2)):
            q = [[ra * math.cos(a0), ra * math.sin(a0), za], [rb_ * math.cos(a0), rb_ * math.sin(a0), zb],
                 [rb_ * math.cos(a1), rb_ * math.sin(a1), zb], [ra * math.cos(a1), ra * math.sin(a1), za]]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
        for r, sgn in ((g["r_out"], 1), (g["r_in"], -1)):
            q = [[r * math.cos(a0), r * math.sin(a0), -h2], [r * math.cos(a1), r * math.sin(a1), -h2], [r * math.cos(a1), r * math.sin(a1), h2], [r * math.cos(a0), r * math.sin(a0), h2]]
            if sgn < 0: q = q[::-1]
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    A.mesh(path + "/Vis", pts, faces, mat, 0.05)


def add_backdrop(A, spec):
    """Visual-only biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles, a benchtop
    centrifuge and a pipette stand. No task collision."""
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


def add_lights(A, spec):
    for l in "ab":
        x,y=spec["stands"][l]
        S.add_sphere_light(A,"Inspection_"+l,(x+.006,y-.021,BT+.009),.006,1000.,5000.)
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


def _hex12(af, e_ratio=0.99):
    """Hex outline with slightly truncated corners: 12 points CCW; flats perpendicular to local x."""
    Rr = af / math.sqrt(3); rho = Rr * e_ratio
    t = math.sqrt(max(rho ** 2 - (af / 2) ** 2, 0.0))
    pts = []
    for k in range(6):
        ph = math.radians(60 * k); n = np.array([math.cos(ph), math.sin(ph)]); tp = np.array([-n[1], n[0]])
        pts.append(af / 2 * n - t * tp); pts.append(af / 2 * n + t * tp)
    return pts


def _polyprism(A, path, poly, z0, z1, mat, collider_pm=None):
    pts = [[pp[0], pp[1], z] for z in (z0, z1) for pp in poly]
    h = A.hull(path, pts, mat)
    if collider_pm is not None:
        A.make_collider(h, collider_pm, .0004)
    return h


def add_vent(A, spec):
    """Build the guarded clamp hex, with a friction drive and a one-sided seat stop."""
    st = A.stage; vt = spec["vent"]; v = spec["valve"]
    ax, ay = vt["axis_xy"]; zf = vt["pocket_floor_z"]; zt = vt["rim_z"]
    body = A.mat("ValveBodyBlue", (.10, .22, .48), .45, .3); mach = A.mat("ValveMachined", (.68, .70, .72), .2, 1.)
    zinc = A.mat("BoltZinc", (.72, .72, .70), .28, 1.0)
    pm = A.pmat("vent_cast", .4, .35)
    P = ROOT + "/VentBoss"; A.xform(P)
    n = 40
    circ = [[VENT_BOSS_R * math.cos(2 * math.pi * k / n), VENT_BOSS_R * math.sin(2 * math.pi * k / n)] for k in range(n)]
    A.xform(P + "/Boss", (ax, ay, 0.0))
    _polyprism(A, P + "/Boss/Solid", circ, vt["mount_z"], zf, body, pm)
    slot_c = (v["yaw_deg"] + vt["slot_local_deg"]) % 360.0
    slot_top = vt["head_top_z"] + 0.022
    def in_slot(adeg):
        d = (adeg - slot_c + 180.0) % 360.0 - 180.0
        return abs(d) < vt["slot_half_deg"]
    S.ring_colliders(A, P + "/Boss/Wall", (0, 0), VENT_POCKET_R, VENT_BOSS_R, zf, zt, pm, n=n, skip=in_slot, visual_mat=body)
    S.ring_colliders(A, P + "/Boss/WallAboveSlot", (0, 0), VENT_POCKET_R, VENT_BOSS_R, slot_top, zt, pm, n=n, skip=lambda a: not in_slot(a), visual_mat=body)
    pts, faces = [], []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        q = ([VENT_POCKET_R * math.cos(a0), VENT_POCKET_R * math.sin(a0)], [VENT_BOSS_R * math.cos(a0), VENT_BOSS_R * math.sin(a0)],
             [VENT_BOSS_R * math.cos(a1), VENT_BOSS_R * math.sin(a1)], [VENT_POCKET_R * math.cos(a1), VENT_POCKET_R * math.sin(a1)])
        i = len(pts); pts += [[x, y, zt + 0.0003] for x, y in q]; faces.append([i, i + 1, i + 2, i + 3])
    A.mesh(P + "/Boss/RimFace", pts, faces, mach, 0.05)
    _polyprism(A, P + "/Boss/Floor", [[0.0139 * math.cos(2 * math.pi * k / 32), 0.0139 * math.sin(2 * math.pi * k / 32)] for k in range(32)], zf - 0.003, zf,
               A.mat("PocketDark", (.10, .11, .11), .7, .2), pm)
    wr = vt["washer_d_m"] / 2
    _polyprism(A, P + "/Boss/Washer", [[wr * math.cos(2 * math.pi * k / 40), wr * math.sin(2 * math.pi * k / 40)] for k in range(40)], zf, zf + vt["washer_t_m"], zinc, pm)
    # ---- the vent plug (the recessed-hex-bolt mechanism). Origin = centre of the head's top face.
    k_ = vt["head_h_m"]; PM = VMECH; PB = VMECH + "/Plug"
    mech = UsdGeom.Xform.Define(st, PM)
    UsdPhysics.ArticulationRootAPI.Apply(mech.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(mech.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64); pa.CreateSolverVelocityIterationCountAttr(4)
    zb = vt["head_top_z"] - k_ - 0.004
    base = A.xform(PM + "/Base", (ax, ay, zb), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([PM + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(ax), float(ay), float(zb))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    # The captive head and thread rotate on a short axial slide. The crest
    # supports the head 0.4 mm above its engaged position during a restart.
    carriage = PM + "/Carriage"
    body = A.xform(carriage, (ax, ay, zb), 0.).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(body)
    mass = UsdPhysics.MassAPI.Apply(body)
    mass.CreateMassAttr(.1); mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4,1e-4,1e-4))
    slide = UsdPhysics.PrismaticJoint.Define(st, CARRIER)
    slide.CreateBody0Rel().SetTargets([PM + "/Base"]); slide.CreateBody1Rel().SetTargets([carriage])
    slide.CreateAxisAttr("Z")
    joint_pose(slide,0,(0,0,0)); joint_pose(slide,1,(0,0,0))
    slide.CreateLowerLimitAttr(0.); slide.CreateUpperLimitAttr(.0004)
    lift = UsdPhysics.DriveAPI.Apply(slide.GetPrim(),"linear")
    lift.CreateStiffnessAttr(2e6); lift.CreateDampingAttr(500.)
    lift.CreateMaxForceAttr(500.); lift.CreateTargetPositionAttr(-.0002)
    S._rigid(A, PB, (ax, ay, vt["head_top_z"]), vt["hex_yaw_deg"], vt["mass_kg"])
    pmb = A.pmat("vent_bolt_steel", vt["mu"], vt["mu"] - .05)
    poly = _hex12(vt["af_m"])
    _polyprism(A, PB + "/Head", poly, -k_, 0.0, zinc, pmb)
    _polyprism(A, PB + "/TopChamfer", [[0.93 * x, 0.93 * y] for x, y in poly], -0.0003, 0.0002, zinc)
    A.prism(PB + "/WasherFace", (0, 0, -k_ - VENT_HEAD_GAP / 2), vt["af_m"] * 0.46, VENT_HEAD_GAP, zinc, 32)
    for i, (dx, dy) in enumerate([(-0.0022, 0.0), (0.0022, 0.0)]):
        A.box(PB + f"/Mark{i}", (dx, dy, 0.00022), (0.0012, 0.0025, 0.0001), A.mat("MarkDark", (.25, .25, .25), .6), .00003)
    j = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
    j.CreateBody0Rel().SetTargets([carriage]); j.CreateBody1Rel().SetTargets([PB])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(k_ + 0.004)))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), vt["hex_yaw_deg"]).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(VENT_DAMPING)
    drv.CreateMaxForceAttr(float(vt["thread_friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.3, 7200.0) if vt["thread_hand"] == "right" else (-7200.0, 0.3)
    j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))       # seated: no turning in the tightening direction
    return {"boss": P, "plug": PB, "thread_joint": PM + "/Thread",
            "thread_model": f"fixed-base articulation; revolute joint (plug axis), angular drive stiffness 0, damping {VENT_DAMPING} N*m*s/deg, max torque {vt['thread_friction_torque_Nm']:.3f} N*m (Coulomb friction), seat stop; 0.4 mm lead-in slide"}


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def box(A,path,center,size,look,pm):
    A.box(path,center,size,look,.0006)
    return A.collider_box(path+"Col",center,size,pm,.00015)

def cylinder(A,path,center,r,h,look,pm,axis="Z"):
    p=A.prism(path,center,r,h,look,32,axis=axis)
    A.make_collider(p,pm,.00015)
    return p

def ring(A,path,xy,ri,ro,z0,z1,look,pm,n=20,skip=None,solid=True):
    for p in S.ring_colliders(A,path,xy,ri,ro,z0,z1,pm,n=n,visual_mat=look,skip=skip):
        PhysxSchema.PhysxCollisionAPI(p).CreateContactOffsetAttr(.00012)
        if not solid: UsdPhysics.CollisionAPI(p).CreateCollisionEnabledAttr().Set(False)

# Foot, outlet and pins meet as boxes and capsules only, invisible, inside the drawn shapes. Between two convex hulls that just
# touch, the solver now and then finds an overlap of millimetres in a wrong direction and throws the regulator into a pin.
def block(A,path,xy,deg,u,t,z0,z1,pm):
    """Box collider: u = from, to along the direction deg from xy, t = from, to across it."""
    c,s=math.cos(math.radians(deg)),math.sin(math.radians(deg)); a,b=sum(u)/2,sum(t)/2
    p=A.collider_box(path,(xy[0]+a*c-b*s,xy[1]+a*s+b*c,(z0+z1)/2),(u[1]-u[0],t[1]-t[0],z1-z0),pm,.00012)
    UsdGeom.XformCommonAPI(p).SetRotate(Gf.Vec3f(0,0,deg))

def bore_blocks(dx,dy,xlo,xhi):
    """The plate xlo..xhi, -13..13 mm without its 16-sided hole, as (deg, u, t) about the hole."""
    r=HOLE_R/math.cos(math.pi/16); W,E,S_,N=dx-xlo,xhi-dx,.013+dy,.013-dy
    return [(0,(r,E),(-S_,N)),(90,(r,N),(-E,W)),(180,(r,W),(-N,S_)),(270,(r,S_),(-W,E))]+[
        (22.5*(i+.5),(HOLE_R,HOLE_R+.0015),(-.00105,.00105)) for i in range(16)]

def ledge_blocks(ri,ro,rn=None):
    """A 32-sided ring ri..ro, open over the five sectors of the notch at +x (there it begins at rn, if given)."""
    h=math.pi/32; w=ro*math.sin(h); far=ro*math.cos(h); out=[]
    for k in range(-15,17):
        a=11.25*k
        if abs(k)<=2:
            if rn: out.append((a,(rn,far),(-w,w)))
            continue
        near=min(w,ri*math.tan(math.radians(abs(a)-28.125))) if abs(a)<118 else w; wide=w*1.5 if abs(k)==3 else w
        out.append((a,(ri,far),(-near,wide) if k>0 else (-wide,near)))
    for q in (1,-1): out.append((q*28.125,(ri/math.cos(h),far),(0,w) if q>0 else (-w,0)))
    return out

def tray(A,name,xy,inner,height,look,pm):
    x,y=xy; w,d=inner
    box(A,ROOT+f"/{name}/Base",(x,y,BT+.002),(w+.006,d+.006,.004),look,pm)
    for i,s in enumerate((-1,1)):
        box(A,ROOT+f"/{name}/End{i}",(x+s*(w+.003)/2,y,BT+.004+height/2),(.003,d,height),look,pm)
        box(A,ROOT+f"/{name}/Side{i}",(x,y+s*(d+.003)/2,BT+.004+height/2),(w+.006,.003,height),look,pm)

def outlet(A,sp,m):
    x,y=sp["valve"]["center_xy"]; p=ROOT+"/Outlet"; z=FOOT_Z
    steel,brass,pm=m["steel"],m["brass"],m["pm"]
    # The neck enters the valve from behind; two saddle blocks carry the cylinder.
    cx=x-.110
    cylinder(A,ROOT+"/Cylinder/Bottle",(cx,y+.090,BT+.045),.038,.177,m["green"],pm,axis="Y")
    A.prism(ROOT+"/Cylinder/Shoulder",(cx,y-.007,BT+.045),.017,.017,m["white"],36,axis="Y",r_top=.038)
    A.prism(ROOT+"/Cylinder/Heel",(cx,y+.181,BT+.045),.038,.007,m["green"],36,axis="Y",r_top=.034)
    A.prism(ROOT+"/Cylinder/IsolationWheel",(cx,y-.025,BT+.045),.014,.009,m["dark"],16,axis="Y")
    for i,dy in enumerate((.029,.153)):
        box(A,ROOT+f"/Cylinder/Saddle{i}",(cx,y+dy,BT+.009),(.094,.021,.018),m["dark"],pm)
        A.prism(ROOT+f"/Cylinder/Strap{i}",(cx,y+dy,BT+.045),.039,.009,steel,32,axis="Y")
    cylinder(A,ROOT+"/Cylinder/Neck",(x-.075,y,BT+.046),.018,.074,brass,pm,axis="X")
    box(A,p+"/Block",(x,y,(BT+z-.008)/2),(.088,.057,z-.008-BT),brass,pm)
    cylinder(A,p+"/NotchFloor",(x,y,z-.0074),.041,.0012,brass,pm)
    # Opening at +x lets a thin J blade descend beyond the seal and pass under its band.
    skip=lambda a: abs((a+180)%360-180)<23
    ring(A,p+"/Face",(x,y),.00936,.041,z-.0068,z,steel,pm,32,skip,solid=False)
    ring(A,p+"/NotchOuter",(x,y),.018,.041,z-.0068,z,steel,pm,32,lambda a:not skip(a),solid=False)
    for i,(deg,u,t) in enumerate(ledge_blocks(.00936,.041,.018)): block(A,p+f"/FaceBlock{i}",(x,y),deg,u,t,z-.0068,z,pm)
    ring(A,p+"/GrooveFloor",(x,y),.00475,.0101,z-.0068,sp["groove_z"],brass,pm,32,skip,solid=False)
    for i,(deg,u,t) in enumerate(ledge_blocks(.00475,.0101)): block(A,p+f"/FloorBlock{i}",(x,y),deg,u,t,z-.0068,sp["groove_z"],pm)
    # Open inner bore gives the expanding placer clearance to retract.
    for i,(dx,dy) in enumerate(sp["valve"]["pins"]):
        A.prism(p+f"/Pin{i}",(x+dx,y+dy,z+PIN_H/2),PIN_R,PIN_H,brass,32,axis="Z")
        A.prism(p+f"/PinLead{i}",(x+dx,y+dy,z+PIN_H+.0004),PIN_R,.0008,brass,24,r_top=.0018)
        # Same radius and height as the drawn pin with its lead; the lower end is in the block.
        c=UsdGeom.Capsule.Define(A.stage,p+f"/PinCol{i}"); c.CreateAxisAttr("Z"); c.CreateRadiusAttr(PIN_R); c.CreateHeightAttr(PIN_H+.0008-PIN_R+.004)
        UsdGeom.XformCommonAPI(c).SetTranslate(Gf.Vec3d(float(x+dx),float(y+dy),z+(PIN_H+.0008-PIN_R-.004)/2))
        A.make_collider(c.GetPrim(),pm,.00012); UsdGeom.Imageable(c).MakeInvisible()
    _gasket(A,PARTS["old_seal"],(x,y,sp["groove_z"]+.00155),0,sp,m["dark"])
    tx,ty=sp["tray_xy"]; top=sp["tray_z"]
    cylinder(A,ROOT+"/SealTray/Base",(tx,ty,(BT+top)/2),.031,top-BT,m["blue"],pm)
    ring(A,ROOT+"/SealTray/Rim",(tx,ty),.0098,.019,top,top+.0031,m["blue"],pm)
    _gasket(A,PARTS["new_seal"],(tx,ty,top+.00155),0,sp,m["green"])

def joint_pose(j,side,xyz):
    getattr(j,f"CreateLocalPos{side}Attr")().Set(Gf.Vec3f(*map(float,xyz)))
    getattr(j,f"CreateLocalRot{side}Attr")().Set(Gf.Quatf(1,0,0,0))

def clamp_joint(stage,pose,quat=(1,0,0,0)):
    j=UsdPhysics.FixedJoint.Define(stage,CLAMP)
    j.CreateBody1Rel().SetTargets([PARTS["yoke"]])
    joint_pose(j,0,pose); joint_pose(j,1,(0,0,0))
    j.CreateLocalRot0Attr().Set(Gf.Quatf(*map(float,quat)))
    j.CreateJointEnabledAttr(True).Set(True)

def yoke_and_bolt(A,sp,m):
    x,y=sp["vent"]["axis_xy"]; z=BAR_Z; p=PARTS["yoke"]
    cylinder(A,ROOT+"/PivotPost",(x,y,(BT+z-.002)/2),.016,z-.002-BT,m["brass"],m["pm"])
    S.rigid(A,p,(x,y,z),0,.14)
    box(A,p+"/Arm",(-BAR_LENGTH/2,0,.004),(BAR_LENGTH+.019,.015,.008),m["steel"],m["pm"])
    cylinder(A,p+"/BearingPad",(-BAR_LENGTH,0,-.000425),.007,.00085,m["steel"],m["pm"])
    cylinder(A,p+"/Thumb",(-BAR_LENGTH,0,.021),.011,.027,m["dark"],m["pm"])
    j=UsdPhysics.RevoluteJoint.Define(A.stage,HINGE)
    j.CreateBody1Rel().SetTargets([p]); j.CreateAxisAttr("Z")
    joint_pose(j,0,(x,y,z)); joint_pose(j,1,(0,0,0))
    j.CreateLowerLimitAttr(-105.); j.CreateUpperLimitAttr(1.0)
    drv=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
    drv.CreateStiffnessAttr(0.); drv.CreateDampingAttr(5.); drv.CreateMaxForceAttr(.012)
    clamp_joint(A.stage,(x,y,z))
    add_vent(A,sp)

def foot_plate(A,path,dx,dy,xlo,xhi,look,pm):
    # Each half of the foot is triangulated from its hole to the square outline.
    n=16; step=360/n
    for i in range(n):
        angles=[math.radians(step*(i+t)) for t in (0,1)]
        pts=[]
        for a in angles:
            c,s=math.cos(a),math.sin(a)
            dist=min((xhi-dx if c>0 else xlo-dx)/c if abs(c)>1e-8 else 100,
                     (.013-dy if s>0 else -.013-dy)/s if abs(s)>1e-8 else 100)
            pts.extend([[dx+r*c,dy+r*s] for r in (HOLE_R/math.cos(math.pi/n),dist)])
        for xx in (xlo,xhi):
            for yy in (-.013,.013):
                if step*i < math.degrees(math.atan2(yy-dy,xx-dx))%360 < step*(i+1):
                    pts.append([xx,yy])
        _prism_hull(A,path+f"/S{i}",pts,0,.0155,look)
    for i,(deg,u,t) in enumerate(bore_blocks(dx,dy,xlo,xhi)): block(A,path+f"/B{i}",(dx,dy),deg,u,t,0,.0155,pm)

def regulator(A,sp,k,xy,z,holes,m):
    p=PARTS[k]; mass=UsdPhysics.MassAPI(S.rigid(A,p,(*xy,z),0,.60))
    # Of the drawn solid; the solver would count the overlapping blocks of the bores twice.
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0,0,.0369)); mass.CreateDiagonalInertiaAttr(Gf.Vec3f(2.65e-4,4.01e-4,3.07e-4)); mass.CreatePrincipalAxesAttr(Gf.Quatf(1,0,0,0))
    # One seamless central land bears on the seal. Only the two wings need segmented bores.
    box(A,p+"/SealLand",(0,0,.00775),(.026,.026,.0155),m["brass"],m["pm"])
    for i,(dx,dy) in enumerate(holes):
        foot_plate(A,p+f"/Foot{i}",dx,dy,-.032 if i==0 else .013,-.013 if i==0 else .032,m["brass"],m["pm"])
        # A machined witness ring outlines each bore on the underside of the foot.
        pts=[]; faces=[]
        for j in range(32):
            a=math.tau*j/32
            for rr in (.00365,.0051): pts.append([dx+rr*math.cos(a),dy+rr*math.sin(a),-.00004])
            b=2*j; t=2*((j+1)%32); faces.append([b,t,t+1,b+1])
        A.mesh(p+f"/BoreRim{i}",pts,faces,m["rim"],double=True)
    # Elliptical profiles produce a continuous undercut shoulder and a domed top.
    def shell(name,profile,look):
        pts=[[rx*math.cos(a),ry*math.sin(a),h] for rx,ry,h in profile for a in np.linspace(0,2*math.pi,33)[:-1]]
        A.make_collider(A.hull(p+"/"+name,pts,look),m["smooth"],.00015)
    shell("Bonnet",[(.028,.017,.0155),(.036,.022,.022),(.038,.023,.038)],m["dark"])
    shell("Shoulder",[(.045,.030,.038),(.045,.030,.043),(.041,.027,.052)],m["steel"])
    shell("Dome",[(.041,.027,.052),(.035,.023,.060),(.019,.015,.068),(.009,.008,.070)],m["green"])
    # A pressure dial on the curved front face.
    A.prism(p+"/DialRim",(0,.028,.049),.013,.007,m["brass"],32,axis="Y")
    A.prism(p+"/Dial",(0,.032,.049),.0115,.001,m["white"],32,axis="Y")
    A.box(p+"/Needle",(.004,.0328,.049),(.008,.0005,.0006),m["dark"],.0001)

    for i,a in enumerate(np.linspace(-.82*math.pi,.82*math.pi,13)):
        pts=[(r*math.sin(a+d),.03275,.049+r*math.cos(a+d)) for r,d in ((.0088,-.035),(.0105,-.035),(.0105,.035),(.0088,.035))]
        A.mesh(p+f"/Tick{i}",pts,[[0,1,2,3]],m["dark"],double=True)

def new_unit(A,sp,letter,m):
    x,y=sp["stands"][letter]; z=STAND_Z; prm=m["pm"]
    p=ROOT+"/Stand_"+letter
    for i,dx in enumerate((-.0415,.0415)):
        box(A,p+f"/Support{i}",(x+dx,y,(BT+z+.038)/2),(.005,.018,z+.038-BT),m["blue"],prm)
        for end,dy in enumerate((-.017,.017)):
            box(A,p+f"/Stop{i}_{end}",(x+dx,y+dy,(BT+z+.043)/2),(.005,.004,z+.043-BT),m["blue"],prm)
    # Shoulder clearance at the pick stations admits thin lipped jaws.
    for i,dy in enumerate((-.050,.050)):
        box(A,p+f"/Cheek{i}",(x,y+dy,z+.035),(.100,.004,.012),m["blue"],prm)
        for k,dx in enumerate((-.048,.048)):
            box(A,p+f"/Leg{i}_{k}",(x+dx,y+dy,(BT+z+.030)/2),(.004,.004,z+.030-BT),m["blue"],prm)
    regulator(A,sp,"unit_"+letter,(x,y),z,sp["holes"][letter],m)
    # Slide-off foot protector. The front edge has a shrouded, undercut pull stud.
    cap=PARTS["cap_"+letter]; stud_y=.083
    S.rigid(A,cap,(x,y,z),0,.022)
    box(A,cap+"/Sole",(0,.033,-.0055),(.025,.103,.003),m["orange"],prm)
    box(A,cap+"/Bridge",(0,.017,-.0055),(.052,.005,.003),m["orange"],prm)
    for i,dx in enumerate((-.025,.025)):
        box(A,cap+f"/Side{i}",(dx,.002,-.002),(.002,.034,.006),m["orange"],prm)
    cylinder(A,cap+"/Stem",(0,stud_y,.001),.006,.012,m["orange"],prm)
    cylinder(A,cap+"/Lip",(0,stud_y,.009),.011,.005,m["orange"],prm)
    ring(A,cap+"/Guard",(0,stud_y),.023,.025,-.004,.016,m["orange"],prm)
    # The narrow sole leaves both index holes visible from below at the rack.
    j=UsdPhysics.FixedJoint.Define(A.stage,ROOT+"/Mech/Snap_"+letter)
    j.CreateBody0Rel().SetTargets([PARTS["unit_"+letter]]); j.CreateBody1Rel().SetTargets([cap])
    joint_pose(j,0,(0,0,0)); joint_pose(j,1,(0,0,0)); j.CreateCollisionEnabledAttr(False)
    # Contact hook releases the snap at the measured axial extraction load.
    return cap

def build_scene(A,spec,backdrop=True):
    info={}
    if backdrop: info["room"]=add_backdrop(A,spec)
    A.collider_box(ROOT+"/Ground",(0,0,-.025),(20,20,.05),A.pmat("floor",.6,.5))
    info["bench"]=add_bench(A,spec)
    info["station"]=S.add_station(A,spec,floor_z=0,base_color=(.72,.78,.8),stripe=(.10,.42,.40),cabinet=True)
    m={k:A.mat(k,c,.36,metal) for k,c,metal in (
        ("steel",(.62,.68,.70),.8),("brass",(.68,.49,.18),.70),("blue",(.16,.35,.43),.25),
        ("green",(.12,.43,.30),.32),("dark",(.035,.055,.06),.16),("white",(.9,.92,.90),.05),
        ("orange",(.92,.39,.075),.10),("red",(.64,.11,.095),.10))}
    m["rim"]=A.mat("InspectionRim",(.83,.80,.70),.5,.3,emissive=(.21,.18,.12))
    m["pm"]=A.pmat("metal",.42,.34)
    m["smooth"]=A.pmat("polished",.045,.035,combine="min")
    outlet(A,spec,m); yoke_and_bolt(A,spec,m)
    regulator(A,spec,"old_reg",spec["valve"]["center_xy"],FOOT_Z,spec["valve"]["pins"],m)
    for l in "ab": new_unit(A,spec,l,m)
    tray(A,"RedTray",spec["red_xy"],(.133,.105),.012,m["red"],m["pm"])
    tray(A,"Scrap",spec["scrap_xy"],(.093,.082),.027,m["dark"],m["pm"])
    tray(A,"CapBin",spec["waste_xy"],(.124,.149),.028,m["blue"],m["pm"])
    # The solver takes the bolt mechanism's 64 iterations for all bodies while a tool is on the bolt. With fewer of their
    # own, the seated parts would settle anew at each touch of the bolt, and the foot could be thrown against its pins.
    for p in PARTS.values(): PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(p)).GetSolverPositionIterationCountAttr().Set(64)
    return info

def name_of(p):
    for token,name in (("/Mech/Vent/Plug","bolt"),("/VentBoss","guard"),("/Ground","floor"),("/Bench/","bench"),
                       ("/Outlet/","outlet"),("/SealTray","parts_tray"),("/RedTray","red_tray"),("/Scrap","scrap"),("/CapBin","cap_bin")):
        if token in p: return name
    return None

def on_contact_wants(a,b):
    robot=any(x.startswith(("robot:","tool:")) for x in (a,b))
    return (robot and any(x in (a,b) for x in ("cap_a","cap_b","new_seal","bolt"))) or (
        "new_seal" in (a,b) and any(x in (a,b) for x in ("old_reg","unit_a","unit_b")))

def on_contact(env,a,b,points,friction=()):
    if not on_contact_wants(a,b): return
    part=next(x for x in (a,b) if x in ("new_seal","cap_a","cap_b","bolt"))
    if not hasattr(env,"_loads"): env._loads={}
    step=env.world.current_time_step_index
    sums=env._loads.setdefault(step,{})
    if part=="bolt":
        ax,ay=env.spec["vent"]["axis_xy"]
        raw=sum((p[0]-ax)*j[1]-(p[1]-ay)*j[0] for p,j in (*points,*friction))
        # The wrist senses the normal reaction on the flats. Resolve report
        # orientation per convex contact pair before summing that moment.
        mid=env.spec["vent"]["head_top_z"]-.5*VENT_HEAD_H
        outward=sum((p[0]-ax)*j[0]+(p[1]-ay)*j[1]+(p[2]-mid)*j[2] for p,j in points)
        side=1 if outward>=0 else -1
        sums["axial"]=sums.get("axial",0)+side*sum(j[2] for _,j in points)*240
        normal=sum((p[0]-ax)*j[1]-(p[1]-ay)*j[0] for p,j in points)
        sums["flats"]=sums.get("flats",0)+side*normal*240
    elif part=="new_seal":
        if getattr(env,"_face_step",None)!=step:
            r=env.part_state("new_seal"); w,i,j,k=r["quat_wxyz"]
            env._face_pose=(np.array(r["pos"]),np.array([2*(i*k+w*j),2*(j*k-w*i),1-2*(i*i+j*j)]))
            env._face_step=step
        c,n=env._face_pose; n=n if n[2]>=0 else -n   # the upper face, whichever side of the ring that is
        raw=abs(sum(float(np.dot(n,imp)) for pos,imp in points if np.dot(np.asarray(pos)-c,n)>.0011))
    else:
        raw=sum(j[1] for p,j in (*points,*friction))
    sums[part]=sums.get(part,0)+raw*240

def lead_height(env, high):
    slide = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(CARRIER), "linear")
    slide.GetTargetPositionAttr().Set(.0006 if high else -.0002)


def jam_stop(env, angle=None):
    # A unilateral stop resists tightening but leaves the opening direction free.
    right = env.spec["vent"]["thread_hand"] == "right"
    joint = UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(VMECH + "/Thread"))
    bound = joint.GetLowerLimitAttr() if right else joint.GetUpperLimitAttr()
    bound.Set((1 if right else -1) * (-.3 if angle is None else angle))


def washer_drive(env, enabled):
    # The final few degrees wind up the compliant seal and spindle. The
    # clamp retains the assembly when this elastic twist unloads.
    joint = UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(VMECH + "/Thread"))
    right = env.spec["vent"]["thread_hand"] == "right"
    sign = 1 if right else -1
    bound = joint.GetLowerLimitAttr() if right else joint.GetUpperLimitAttr()
    drive = UsdPhysics.DriveAPI(joint.GetPrim(),"angular")
    bound.Set(sign*(-20. if enabled else -.3))
    drive.GetStiffnessAttr().Set(.24 if enabled else 0.)
    drive.GetDampingAttr().Set(.018 if enabled else VENT_DAMPING)
    drive.GetMaxForceAttr().Set(10. if enabled else env.spec["vent"]["thread_friction_torque_Nm"])


def update_lead(env, angle, delta, bar, push, touched, closing, bearing):
    state = env._lead
    if state == "installed":
        return
    if state == "loose":
        if abs(bar) > 10:
            env._bar_clear = True
        if env._bar_clear and abs(bar) <= 10:
            env._lead = "search"
            env._backed_into_lead = False
            env._open_peak = angle
        return
    if state == "started":
        if env._clamped and angle <= 1. and abs(bar) < 2:
            washer_drive(env, True)
            env._lead = "seated"
        return
    if state == "seated":
        if angle > 15 or abs(bar) >= 2:
            washer_drive(env, False)
            env._washer_set = False
            env._dwell = 0
            env._lead = "started"
        elif bearing:
            if env._washer_torque > 3.3:
                env._washer_intact = False
            env._dwell = env._dwell + 1 if 1.9 <= env._washer_torque <= 3.3 else 0
            if env._dwell >= 9 and not env._washer_set:
                env._washer_set = True
                env.event("washer_tightened", torque_Nm=round(env._washer_torque,3))
        else:
            env._dwell=0
        return
    if state == "jammed":
        if closing > 2.0:
            env._thread_intact = False
        if angle >= env._jam_at + 12.:
            jam_stop(env)
            env._lead = "search"
            env._backed_into_lead = False
            env._open_peak = angle
            env.event("thread_backed_off")
        return
    env._open_peak = max(env._open_peak, angle)
    crossed = angle < env._open_peak - 60.
    if state == "search":
        # A rounded lead spans a short arc. The fitter can ease the pressure
        # there instead of having to hit an infinitesimal angle on one tick.
        phase = (angle - env.spec["thread_start_deg"]) % 360.
        if phase > 10. or delta < -.25:
            env._backed_into_lead = False
        if delta > .05 and (phase <= 10. or phase < delta):
            env._backed_into_lead = True
        if env._backed_into_lead and touched and .1 <= push <= 30.:
            env._lead = "caught"
            env._catch_at = angle - phase
            env._open_peak = angle
            lead_height(env, False)
            env.event("thread_drop", angle_deg=round(angle,2), axial_N=round(push,2))
    if env._lead == "caught":
        q = env.hand_pose()[1]
        tilt = math.degrees(math.acos(np.clip(2*(q[1]**2+q[2]**2)-1.,-1.,1.)))
        if touched and tilt > 2.5:
            crossed = True
        elif angle > env._catch_at + 24.:
            env._lead = "search"
            lead_height(env, True)
        elif touched and delta < 0 and angle < env._open_peak - 3.:
            env._lead = "started"
            env.event("thread_started", tilt_deg=round(tilt,3))
    if crossed:
        env._jam_at = angle
        env._lead = "jammed"
        lead_height(env, True)
        jam_stop(env, angle)
        env.event("thread_crossed", angle_deg=round(angle,2))


def extra_state(env):
    if not hasattr(env,"_bolt"):
        from isaacsim.core.prims import SingleRigidPrim
        h=SingleRigidPrim(prim_path=VMECH+"/Plug",name="guarded_bolt"); h.initialize()
        env._bolt=h; env._last_bolt=env.spec["vent"]["hex_yaw_deg"]; env._turn=0.
        env._lead="installed"; env._backed_into_lead=False; env._thread_intact=True; env._washer_intact=True
        env._dwell=0; env._washer_set=False; env._closing_history=[]; env._push_history=[]; env._washer_history=[]
        env._clamped=True; env._snaps={"a":True,"b":True}
    yaw=_yaw(env._bolt.get_world_pose()[1])
    delta=(yaw-env._last_bolt+180)%360-180
    env._turn+=delta
    env._last_bolt=yaw
    angle=env._turn*(1 if env.spec["vent"]["thread_hand"]=="right" else -1)
    yo=env.part_state("yoke"); yoke_deg=_yaw(yo["quat_wxyz"])
    if env._clamped and angle>=720:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(CLAMP)).CreateJointEnabledAttr().Set(False)
        env._clamped=False; env.event("clamp_released",angle_deg=angle)
        env._lead="loose"; env._bar_clear=False; env._washer_set=False; env._dwell=0
        lead_height(env, True)
    elif not env._clamped and angle<=15 and abs(yoke_deg)<2.0:
        clamp_joint(env.stage,yo["pos"],yo["quat_wxyz"])
        env._clamped=True; env.event("clamp_seated",angle_deg=angle)
    loads=getattr(env,"_loads",{}); env._loads={}
    mean=lambda k:sum(abs(s.get(k,0.)) for s in loads.values())/8
    force, _ = env.wrist_wrench()
    sign = 1 if env.spec["vent"]["thread_hand"]=="right" else -1
    closing = sign * sum(s.get("flats",0.) for s in loads.values())/8
    history = env._closing_history
    history.append(closing)
    if len(history)>3: history.pop(0)
    median = sorted(history)[1] if len(history)==3 else 0.
    axial=sum(s.get("axial",0.) for s in loads.values())/8
    env._push_history=(env._push_history+[axial])[-3:]
    push=sorted(env._push_history)[len(env._push_history)//2]
    elastic=max(0.,-.24*angle) if env._lead=="seated" else 0.
    env._washer_history=(env._washer_history+[elastic])[-3:]
    env._washer_torque=sorted(env._washer_history)[len(env._washer_history)//2]
    bearing=False
    if env._lead=="seated":
        for letter in "ab":
            contact=env.contact_tick.get("new_seal|unit_"+letter)
            if contact and np.linalg.norm(contact["net"])/8>.005:
                r=env.part_state("new_seal")["pos"]; cx,cy=env.spec["valve"]["center_xy"]
                bearing=math.hypot(r[0]-cx,r[1]-cy)<.009 and abs(r[2]-FOOT_Z)<.003
                if bearing: break
    update_lead(env, angle, sign*delta, yoke_deg, push, any("bolt" in s for s in loads.values()), median, bearing)
    for l in "ab":
        cap="cap_"+l
        if env._snaps[l] and max((abs(s.get(cap,0)) for s in loads.values()),default=0)>env.spec["snaps"][l]:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(ROOT+"/Mech/Snap_"+l)).CreateJointEnabledAttr().Set(False)
            env._snaps[l]=False; env.event("cap_snap_released",part=cap)
    return dict(bolt_deg=angle,clamped=env._clamped,yoke_deg=yoke_deg,snaps=dict(env._snaps),
                thread_state=env._lead,thread_intact=env._thread_intact,washer_intact=env._washer_intact,
                washer_set=env._washer_set,closing_median_Nm=median,axial_median_N=push,washer_median_Nm=env._washer_torque,washer_bearing=bearing,
                face_load_N=mean("new_seal"),bolt_torque_Nm=mean("bolt"),
                wrist_N=round(float(np.linalg.norm(force)),3))

def privileged_observation(env):
    sp=env.spec; v=sp["vent"]; p,q=env._bolt.get_world_pose() if hasattr(env,"_bolt") else ((*v["axis_xy"],v["head_top_z"]),[math.cos(math.radians(v["hex_yaw_deg"]/2)),0,0,math.sin(math.radians(v["hex_yaw_deg"]/2))])
    objects={k:{f:r[f] for f in ("pos","quat_wxyz")} for k in PARTS for r in [env.part_state(k)]}
    for l in "ab": objects["unit_"+l]["hole_centres_local_xy"]=sp["holes"][l]
    force,moment=env.wrist_wrench()
    return {"wrist_wrench":{"force_N":force.tolist(),"torque_Nm":moment.tolist()},"objects":objects,"fixtures":{"outlet_xy":sp["valve"]["center_xy"],"seat_z":FOOT_Z,"pin_offsets_xy":sp["valve"]["pins"],
        "red_xy":sp["red_xy"],"scrap_xy":sp["scrap_xy"],"waste_xy":sp["waste_xy"],"tray_z":sp["tray_z"],
        "yoke_radius_m":BAR_LENGTH,"bolt":{"pocket_axis_xy":v["axis_xy"],"pocket_rim_z":v["rim_z"],
        "head_top_center_xyz":list(map(float,p)),"hex_yaw_deg":_yaw(q),"turned_deg":getattr(env,"_turn",0.)},
        "sizes_m":{"hex_across_flats":VENT_AF,"hex_height":VENT_HEAD_H,"guard_bore_d":2*VENT_POCKET_R,"ring_inner_d":.012,"ring_outer_d":.018,"ring_thickness":.003,
            "groove_depth":FOOT_Z-sp["groove_z"],"pin_d":2*PIN_R,"pin_height":PIN_H,"foot_hole_d":2*HOLE_R,"shoulder_xy":[.090,.060],"shoulder_underside_z":.038,
            "protector_stud_d":.012,"protector_lip_d":.022,"red_tray_inner_xy":[.133,.105],"scrap_bin_inner_xy":[.093,.082],"waste_bin_inner_xy":[.124,.149]}}}

def pip_focus(env):
    return [*env.spec["valve"]["center_xy"],FOOT_Z+.04]

def CAMERAS(spec):
    return {"overview":MAIN_CAM,"outlet":((.50,.105,1.09),(.485,.01,.88),42.),
            "stand_a":((.355,-.329,.802),(.355,-.325,.847),18.),
            "stand_b":((.565,-.329,.802),(.565,-.325,.847),18.),
            "clamp":((.722,.137,1.085),(.598,.01,.982),38.)}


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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]

