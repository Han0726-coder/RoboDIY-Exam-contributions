"""Wheelchair caster overhaul in the hospital repair workshop."""
import math
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "service-the-wheelchair-caster"
TITLE = "Wheelchair front wheel: dust cap, lock nut and bearing"
GOAL = "Overhaul the clamped caster, saving the hardware and replacing its worn bearing."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
FOOTER = "Declared mechanisms: cap snap, captive thread, washer adhesion and press-fit shoes."
INTRO_LINE = "Workshop service · five prints available · thread hand and fit forces vary"
BENCH_Z = 0.80
Q0 = [0.0,-0.45,0.0,-2.25,0.0,1.85,0.785,0.03,0.03]
MAIN_CAM = ((1.26,0.92,1.52),(0.40,0.0,0.90),25.)
PIP_OFF = (0.13,0.12,0.105)
PIP_FOCAL = 42.
PARTS = {"worn_bearing":ROOT+"/WornBearing","new_bearing":ROOT+"/NewBearing"}
CAP_ART = ROOT+"/Mech/Retainer"
NUT_J = CAP_ART+"/NutTurn"
THREAD_J = ROOT+"/Mech/Thread"
PARTS.update(dust_cap=ROOT+"/DustCap", collar=CAP_ART+"/Collar", nut=CAP_ART+"/Nut",
             washer=ROOT+"/Washer")
SEALABLE = {k:k=="washer" for k in PARTS}
NUT_Z,NUT_AF,NUT_H,NUT_HOLE=.010,.013,.0065,.0046
NUT_R=NUT_AF/math.sqrt(3.)
LIMIT_DEG=1080.

DECLARED_JOINTS = [CAP_ART,THREAD_J,ROOT+"/Mech/Shoe",ROOT+"/Mech/Grease",ROOT+"/Mech/Snap"]
HDRI = S.SKIES + "/Indoor/old_bus_depot_4k.hdr"
FAST_CONTACTS = IK_SMOOTH = FRICTION_ANCHORS = True
PHYS_DT = 1/240
WAVE_T = .00045
WAVE_RISE = .00020
SNAP_K = 14500.0


B_OD, B_ID, B_W = 0.040, 0.017, 0.012
B_RING_R = 0.0140                     # the outer ring's inner radius (the inner ring and the balls lie inside it)
B_MASS = 0.065
INNER_R = 0.0135                      # contacts at r < 13.5 mm from the bearing axis load the inner ring and the balls
BORE_R, LEADIN_R, MOUTH_CH = B_OD / 2 + 0.00025, B_OD / 2 + 0.0006, 0.0010
THROUGH_R, HOLE_DEPTH = 0.0165, 0.036 # shaft hole below the shoulder; its floor below the seat face
WALL_R = 0.0232                       # outer radius of the bore wall: the land below the thrust-washer recess
N_SHOE = 4
SHOE = {"n": N_SHOE, "k_N_per_m": 20000.0, "protrusion": 0.00040, "lead_deg": 10.0, "width": 0.0055, "thick": 0.0025, "z_top_below_seat": 0.0060,
        "z_bottom_above_shoulder": 0.0012, "travel": 0.002, "mu": 0.30}
SHOE_MASS = 0.20                      # kg, a shoe with its spring
FIT_MU_EFF = 0.51                     # measured: the worn bearing slides out of the shoes at 0.51 x mu x normal force (force ramps, 3 seeds)
STUB = {"offset": 0.105, "r_in": 0.0100, "r_out": 0.0235, "h": 0.010, "collar_r": 0.0208, "collar_h": 0.0015}   # the new bearing's stand in the tray


def make_spec(seed, variant=None):
    rng = np.random.default_rng(41000 + int(seed))
    j = lambda a: float(rng.uniform(-a,a))
    cx,cy = .50+j(.012), .02+j(.012)
    zs = BENCH_Z + .084
    spec = {"task":TASK_ID, "seed":int(seed), "units":"m","worktop_z":BENCH_Z,"robot_base":[0.,0.,BENCH_Z+.012],
            "clear_top_z":zs+.09,"housing":{"center_xy":[cx,cy],"yaw_deg":j(10),"seat_z":zs},
            "tray":{"center_xy":[.36+j(.01),-.24+j(.01)],"top_z":BENCH_Z+.012},
            "bin":{"center_xy":[.34+j(.01),.26+j(.01)],"inner":[.12,.09],"floor_z":BENCH_Z+.004,"wall_h":.045},
            "dish":{"center_xy":[.54,-.155],"top_z":BENCH_Z+.006},
            "station":{"center_xy":[-.05,-.60],"top_z":BENCH_Z+.30,"opening":[.25,.15],"depth":.27},
            "hidden":[]}
    br = np.random.default_rng(43000 + int(seed))
    zs = spec["housing"]["seat_z"]; sd = float(br.uniform(0.0126, 0.0138)); preload = float(br.uniform(48.0, 64.0)); pull = float(br.uniform(20.0, 35.0))
    n_shoe = preload + SHOE["k_N_per_m"] * (SHOE["protrusion"] - (BORE_R - B_OD / 2))     # normal force per shoe on a bearing in the bore
    spec["bore"] = {"r": BORE_R, "leadin_r": LEADIN_R, "mouth_chamfer": MOUTH_CH, "shoulder_depth": sd, "shoulder_z": zs - sd, "through_r": THROUGH_R,
                    "hole_floor_z": zs - HOLE_DEPTH, "mu": 0.12}
    spec["shoes"] = {**SHOE, "angles_deg": [45.0 + 90.0 * k for k in range(N_SHOE)], "preload_N": preload}
    tr = spec["tray"]
    spec["bearing"] = {"od": B_OD, "id": B_ID, "width": B_W, "mass": B_MASS, "mu": 0.30, "inner_ring_radius": INNER_R,
                       "stub_xy": [tr["center_xy"][0] + STUB["offset"], tr["center_xy"][1]], "stub_top_z": tr["top_z"] + STUB["h"],
                       "new_yaw_deg": float(br.uniform(-30.0, 30.0)), "worn_yaw_deg": float(br.uniform(-30.0, 30.0)),
                       "worn_pull_out_N": pull, "worn_outer_mu": pull / (N_SHOE * n_shoe * FIT_MU_EFF)}
    spec["limits"] = {"inner_ring_axial_N": 40.0}
    spec["hidden"] += ["bearing.worn_pull_out_N", "bearing.worn_outer_mu", "shoes.preload_N (press force)", "bore.shoulder_depth"]
    spec["cap_rest"]={"center_xy":[.36,.105],"edge_z":BENCH_Z+.010}
    h=spec["housing"]
    h["washer_z"]=zs+.00125
    h["collar_z"]=h["washer_z"]+WAVE_T+WAVE_RISE+.0001
    h["cap_z"]=h["collar_z"]+.039
    spec["nut"]={"rest_deg":float(rng.uniform(0,60)), "loosen_sign":1 if rng.random()<.5 else -1,
                 "friction_torque_Nm":float(rng.uniform(.15,.35))}
    spec["snap_N"]=float(rng.uniform(40,54))
    spec["grease_N"]=float(rng.uniform(1,3))
    spec["nut"]["breakaway_Nm"] = float(br.uniform(.8, 1.6))
    spec["hidden"] += ["nut.breakaway_Nm", "nut.loosen_sign","nut.friction_torque_Nm","snap_N","grease_N"]
    return spec



def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z, BENCH_Z + 0.70]}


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


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def add_backdrop(A,spec):
    wall = A.mat("IvoryEnamel",(.79,.86,.83),.65)
    teal = A.mat("HospitalTeal",(.055,.32,.34),.42)
    A.box("/World/Room/Floor",(0,0,-.006),(7,7,.012),wall,.001)
    A.box("/World/Room/Wall",(-1.65,0,1.7),(.10,6,3.4),wall,.005)
    A.box("/World/Room/Rail",(-1.58,0,1.13),(.05,6,.10),teal,.006)
    for i in range(5):
        y = -1.9+i*.81
        A.box(f"/World/Room/Cabinet{i}",(-1.35,y,.48),(.43,.79,.96),teal,.01)
        A.box(f"/World/Room/Pull{i}",(-1.12,y,.83),(.035,.24,.024),wall,.003)
    A.box("/World/Room/EndWall",(0,-3,1.7),(7,.10,3.4),wall,.005)
    return {"room":"hospital repair workshop"}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopConcrete", (.46, .45, .43), .8), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = S.textured(A, "BenchSteel", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Color.jpg", S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_Roughness.jpg",
                     S.TEX + "/ambientCG/Metal029_2K-JPG/Metal029_2K-JPG_NormalGL.jpg", uv=(2, 2), tint=(.62, .66, .60))
    frame = A.mat("BenchGreen", (.12, .30, .18), .45, .2)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.32, .34, .30), stripe=(.10, .55, .25), cabinet=True)
    add_fixture(A, spec)
    add_bore(A, spec)
    add_bearings(A, spec)
    add_bin(A, spec)
    add_hardware(A, spec)
    return info


def add_fixture(A, spec):
    x,y = spec["housing"]["center_xy"]
    z = spec["housing"]["seat_z"]
    blue = A.mat("ViceBlue",(.055,.16,.28),.4,.5)
    steel = A.mat("ForkSteel",(.61,.68,.68),.27,.86)
    teal = A.mat("ServiceTeal",(.08,.39,.38),.4,.22)
    pm = A.pmat("fixtures",.45,.35)
    def block(n,xyz,sz,m):
        p=ROOT+"/Fixture/"+n
        A.box(p,xyz,sz,m,.001)
        A.collider_box(p+"Col",xyz,sz,pm,.0003)
    block("ViceBase",(x,y,BENCH_Z+.008),(.14,.11,.016),blue)
    for i,sgn in enumerate((-1,1)):
        block(f"ViceJaw{i}",(x,y+sgn*.034,BENCH_Z+.029),(.094,.022,.03),blue)
        block(f"ForkBlade{i}",(x,y+sgn*.020,BENCH_Z+.042),(.028,.006,.055),steel)
    A.prism(ROOT+"/Fixture/ViceScrew",(x-.079,y,BENCH_Z+.023),.005,.048,steel,18,axis="X")
    # The fork trails the wheel axle; the vice grips the two flat blades.
    wx,wz=x-.047,BENCH_Z+.046
    rubber=A.mat("CasterTread",(.052,.062,.066),.82)
    hub=A.mat("CasterHub",(.45,.48,.47),.40,.30)
    wheel=ROOT+"/Fixture/CasterWheel"
    A.prism(wheel+"/Tyre",(wx,y,wz),.026,.023,rubber,64,axis="Y")
    # A cylinder hull follows the tyre envelope where the wheel is exposed.
    pts=[[wx+.026*math.cos(a),y+d,wz+.026*math.sin(a)]
         for a in np.linspace(0,2*math.pi,32,endpoint=False) for d in [-.0115,.0115]]
    A.make_collider(A.hull(wheel+"/Collision",pts,None),pm,.0003)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(wheel+"/Collision")).MakeInvisible()
    for i,side in enumerate((-1,1)):
        A.prism(wheel+f"/Hub{i}",(wx,y+side*.012,wz),.018,.002,hub,48,axis="Y")
        block(f"TrailingArm{i}",(x-.024,y+side*.017,wz),(.060,.005,.010),steel)
        A.prism(wheel+f"/Axle{i}",(wx,y+side*.020,wz),.0045,.004,steel,6,axis="Y")
    A.prism(ROOT+"/Fixture/ViceHandle",(x-.098,y,BENCH_Z+.024),.002,.034,steel,16,axis="Z")
    block("ForkCrown",(x,y,z-.042),(.061,.048,.01),teal)
    S.ring_colliders(A,ROOT+"/Fixture/Barrel",(x,y),WALL_R,.028,z-.039,z,pm,n=24,visual_mat=teal)
    _tight(S.ring_colliders(A,ROOT+"/Fixture/Ledge",(x,y),.0204,.028,z-.0007,spec["housing"]["washer_z"],pm,n=40,visual_mat=steel))
    _tight(S.ring_colliders(A,ROOT+"/Fixture/Recess",(x,y),.02195,.028,z,z+.00325,pm,n=40,visual_mat=teal))
    # A slender stud continues through the bearing and washer to the lock nut.
    stud_top=z+.029
    poly=[[x+a,y+b] for a,b in _poly(.003,24)]
    _prism_hull(A,ROOT+"/Fixture/Stud",poly,z-.038,stud_top,steel,pm,.0002)
    dx,dy=spec["dish"]["center_xy"]
    block("Dish",(dx,dy,BENCH_Z+.003),(.20,.105,.006),teal)
    for i,sy in enumerate((-1,1)):
        block(f"DishRail{i}",(dx,dy+sy*.052,BENCH_Z+.006),(.20,.003,.009),teal)
        block(f"DishEnd{i}",(dx+sy*.099,dy,BENCH_Z+.006),(.003,.10,.009),teal)
    rx,ry=spec["cap_rest"]["center_xy"]
    top=spec["cap_rest"]["edge_z"]+.004
    _prism_hull(A,ROOT+"/Fixture/CapStand",[[rx+a,ry+b] for a,b in _poly(.016,24)],BENCH_Z,top,steel,pm)
    bx,by=spec["bearing"]["stub_xy"]
    block("NewPartsPad",(bx,by,BENCH_Z+.006),(.065,.06,.012),steel)


def _radial_spring(A, path, base, link, base_pos, link_pos, ang_deg, travel, preload, k):
    """Prismatic joint along the radial unit vector (outward = retraction). Drive: stiffness k, target -preload/k (inward,
    beyond the stop), so the force at the stop = preload."""
    j = UsdPhysics.PrismaticJoint.Define(A.stage, path)
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link]); j.CreateAxisAttr("X")
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(ang_deg)).GetQuat()
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, np.asarray(link_pos) - np.asarray(base_pos))))
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))   # the link is already rotated by ang
    j.CreateLowerLimitAttr(0.0); j.CreateUpperLimitAttr(float(travel)); j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(80.0)
    d.CreateTargetPositionAttr(float(-preload / k)); d.CreateMaxForceAttr(1000.0)


def _fine_hull(A, path, pts, mat=None, k=100.0):
    """A convex mesh with features below ~0.7 mm. The hull cooking drops vertices closer than an absolute plane tolerance
    (0.7 mm of mesh units) to the hull: it turned the shoes' 10 deg taper and vertical face into one sloped face that squeezed a bearing
    out of the fit (measured). Authored k times larger and scaled back, the taper is kept."""
    h = A.hull(path, [[k * float(c) for c in q] for q in pts], mat)
    UsdGeom.XformCommonAPI(UsdGeom.Xformable(h)).SetScale(Gf.Vec3f(1 / k, 1 / k, 1 / k))
    return h


def _tight(prims):
    """A contact offset of 0.1 mm: with the default 0.5 mm every segment of a bearing makes (empty) contacts with the wall round it."""
    for h in prims:
        PhysxSchema.PhysxCollisionAPI(h if isinstance(h, Usd.Prim) else h.GetPrim()).CreateContactOffsetAttr(.0001)


def add_bore(A, spec):
    """The bearing bore (static): shaft hole, shoulder, clearance bore, plain lead-in, mouth chamfer; and the press fit: four
    spring shoes that protrude 0.4 mm from the bore wall. Only the shoes grip a bearing, so a slightly tilted one cannot
    jam between rigid walls."""
    b = spec["bore"]; sh = spec["shoes"]; cx, cy = spec["housing"]["center_xy"]; zs = spec["housing"]["seat_z"]; zsh = b["shoulder_z"]
    mach = A.mat("PumpMachined", (.68, .70, .72), .2, 1.); dark = A.mat("BoreDark", (.10, .11, .12), .6, .4)
    pm = A.pmat("pump_steel", .35, .30); po = A.pmat("bore_oiled", b["mu"], b["mu"] - .02)
    P = ROOT + "/PumpBore"; A.xform(P)
    za, zb = zsh + sh["z_bottom_above_shoulder"], zs - sh["z_top_below_seat"]
    at_shoe = lambda a: any(abs((a - s + 180.0) % 360.0 - 180.0) <= 11.0 for s in sh["angles_deg"])
    S.ring_colliders(A, P + "/Below", (cx, cy), b["through_r"], WALL_R, b["hole_floor_z"], zsh, pm, n=12, visual_mat=mach)       # the shoulder: full contact offset, nothing passes it
    _tight(S.ring_colliders(A, P + "/Low", (cx, cy), b["r"], WALL_R, zsh, za, po, n=36, visual_mat=mach))
    _tight(S.ring_colliders(A, P + "/Mid", (cx, cy), b["r"], WALL_R, za, zb, po, n=36, skip=at_shoe, visual_mat=mach))
    _tight(S.ring_colliders(A, P + "/High", (cx, cy), b["leadin_r"], WALL_R, zb, zs - b["mouth_chamfer"], po, n=36, visual_mat=mach))
    _tight(S.cone_ring_colliders(A, P + "/Mouth", (cx, cy), b["leadin_r"], b["leadin_r"] + b["mouth_chamfer"], WALL_R, zs - b["mouth_chamfer"], zs, po, n=36, visual_mat=mach))
    A.prism(P + "/HoleFloor", (cx, cy, b["hole_floor_z"] + 0.0002), b["through_r"], 0.0004, dark, 36)
    out = []
    for i, ad in enumerate(sh["angles_deg"]):
        ur = np.array([math.cos(math.radians(ad)), math.sin(math.radians(ad))])
        zc = (za + zb) / 2; hh = (zb - za) / 2 - 0.0003; t2, w2, p = sh["thick"] / 2, sh["width"] / 2, sh["protrusion"]
        base_pos = (cx + 0.040 * ur[0], cy + 0.040 * ur[1], zc)
        rl = b["r"] - p + t2; link_pos = (cx + rl * ur[0], cy + rl * ur[1], zc)
        PM = ROOT + f"/Mech/Shoe{i}"; PL = PM + "/Link"
        base = _fixed_base_articulation(A, PM, base_pos)
        S.rigid(A, PL, link_pos, ad, SHOE_MASS)              # with a 10 g link the contact force stayed below the spring's preload (30 N, measured): the shoes never opened
        lz = p / math.tan(math.radians(sh["lead_deg"])) + 0.0002                                   # lead-in taper at the top of the shoe face
        pts = [[t2, y, z] for y in (-w2, w2) for z in (-hh, hh)] + [[-t2, y, z] for y in (-w2, w2) for z in (-hh, hh - lz)] + [[-t2 + p + 0.0001, y, hh] for y in (-w2, w2)]
        A.make_collider(_fine_hull(A, PL + "/Face", pts, A.mat("ShoeBronze", (.62, .45, .22), .3, 1.)), A.pmat("shoe", sh["mu"], sh["mu"] - .05), .0001)
        _radial_spring(A, PM + "/Spring", base, PL, base_pos, link_pos, ad, sh["travel"], sh["preload_N"], sh["k_N_per_m"])
        out.append(PL)
    return {"bore": P, "shoes": out}


def _bearing(A, path, xyz, yaw, pm_outer, pm_inner, ring, shield, mark):
    """6203 ball bearing as ONE rigid body (its rings do not turn against each other here). Collision: 48 convex segments
    for the outer ring, 24 for the inner ring and the shields; origin = centre, local z = axis. The segments have no edge
    chamfers: a 0.6 mm chamfer is below the hull cooking's plane tolerance, which then drops the outer-diameter vertices and
    the bearing no longer fills its press fit (measured: 1 N per shoe instead of 50)."""
    S.rigid(A, path, xyz, yaw, B_MASS)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(path)).CreateEnableSpeculativeCCDAttr(True)
    hw = B_W / 2
    for nm, n, r0, r1, pm in (("Outer", 48, B_RING_R, B_OD / 2 + 0.00002, pm_outer), ("Inner", 24, B_ID / 2, B_RING_R, pm_inner)):
        half = math.pi / n
        for k in range(n):
            pts = [[r * math.cos(a), r * math.sin(a), z] for a in (2 * math.pi * k / n - half, 2 * math.pi * k / n + half) for r in (r0 / math.cos(half), r1) for z in (-hw, hw)]
            h = A.hull(path + f"/Col/{nm}{k:02d}", pts, None); A.make_collider(h, pm, .0001); UsdGeom.Imageable(h).MakeInvisible()
    for nm, r0, r1, z0, z1, mat in (("OuterRing", 0.0168, B_OD / 2, -hw, hw, ring), ("InnerRing", B_ID / 2, 0.0116, -hw, hw, ring),
                                    ("ShieldTop", 0.0116, 0.0168, hw - 0.0012, hw - 0.0008, shield), ("ShieldBot", 0.0116, 0.0168, -hw + 0.0008, -hw + 0.0012, shield),
                                    ("Marking", 0.0140, 0.0146, hw - 0.0007, hw - 0.0006, mark)):
        _tube(A, path + "/" + nm, r0, r1, z0, z1, mat)


def _tube(A, path, r0, r1, z0, z1, mat, n=64):
    """Visual tube with its two annular ends."""
    pts, faces = [], []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        P = lambda r, a, z: [r * math.cos(a), r * math.sin(a), z]
        for q in ([P(r1, a0, z0), P(r1, a1, z0), P(r1, a1, z1), P(r1, a0, z1)], [P(r0, a1, z0), P(r0, a0, z0), P(r0, a0, z1), P(r0, a1, z1)],
                  [P(r0, a0, z1), P(r1, a0, z1), P(r1, a1, z1), P(r0, a1, z1)], [P(r0, a1, z0), P(r1, a1, z0), P(r1, a0, z0), P(r0, a0, z0)]):
            i0 = len(pts); pts += q; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    return A.mesh(path, pts, faces, mat)


def add_bearings(A, spec):
    """The worn bearing on the bore's shoulder (rusty; its oily outer ring slides on the shoes at the hidden pull-out force; its
    rough inner ring grips well) and the new one on its stub in the parts tray."""
    b = spec["bearing"]; cx, cy = spec["housing"]["center_xy"]; sx, sy = b["stub_xy"]; zt = spec["tray"]["top_z"]; zk = b["stub_top_z"]
    rust = A.mat("BearingRust", (.36, .19, .09), .8, .3); grime = A.mat("ShieldGrime", (.16, .10, .06), .9, .1)
    steel = A.mat("BearingSteel", (.78, .79, .81), .15, 1.); shield = A.mat("Shield", (.12, .12, .13), .35, .4); red = A.mat("SealRed", (.55, .08, .06), .5)
    _bearing(A, PARTS["worn_bearing"], (cx, cy, spec["bore"]["shoulder_z"] + B_W / 2 + 0.0001), b["worn_yaw_deg"],
             A.pmat("worn_outer_ring", b["worn_outer_mu"], b["worn_outer_mu"], "min"), A.pmat("worn_inner_ring", .60, .55), rust, grime, grime)
    pmb = A.pmat("bearing", b["mu"], b["mu"] - .05)
    tray = A.mat("PartsTrayGrey", (.30, .32, .34), .55, .2); pmt = A.pmat("tray", .5, .45)
    _tight(S.ring_colliders(A, ROOT + "/Tray/Stub", (sx, sy), STUB["r_in"], STUB["r_out"], zt, zk, pmt, n=12, visual_mat=tray))
    _tight(S.ring_colliders(A, ROOT + "/Tray/StubCollar", (sx, sy), STUB["collar_r"], STUB["r_out"], zk, zk + STUB["collar_h"], pmt, n=24, visual_mat=tray))
    _bearing(A, PARTS["new_bearing"], (sx, sy, zk + B_W / 2 + 0.0001), b["new_yaw_deg"], pmb, pmb, steel, shield, red)
    return {"worn": PARTS["worn_bearing"], "new": PARTS["new_bearing"]}


def add_bin(A, spec):
    b = spec["bin"]; bx, by = b["center_xy"]; ix, iy = b["inner"]; h = b["wall_h"]; w = 0.004
    red = A.mat("ScrapBinRed", (.62, .12, .08), .5, .2); pm = A.pmat("bin", .5, .45)
    A.box(ROOT + "/Bin/Floor", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), red, .001)
    A.collider_box(ROOT + "/Bin/FloorCol", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), pm)
    for nm, c, sz in (("N", (bx, by + iy / 2 + w / 2), (ix + 2 * w, w)), ("S", (bx, by - iy / 2 - w / 2), (ix + 2 * w, w)),
                      ("E", (bx + ix / 2 + w / 2, by), (w, iy)), ("W", (bx - ix / 2 - w / 2, by), (w, iy))):
        A.box(ROOT + f"/Bin/Wall{nm}", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), red, .001)
        A.collider_box(ROOT + f"/Bin/Wall{nm}Col", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), pm)
    A.box(ROOT + "/Bin/Sign", (bx, by - iy / 2 - w - 0.0005, BENCH_Z + 0.030), (0.05, 0.001, 0.018), A.mat("SignWhite", (.92, .92, .9), .6), .0003)
    return {"bin": ROOT + "/Bin"}


def add_lights(A, spec):
    rects = [("ShopA", (-0.1, 0.0, 2.9), (1.2, 0.3), 1700., 5600.), ("ShopB", (1.1, 0.0, 2.9), (1.2, 0.3), 1500., 5600.),
             ("KeyFront", (1.7, 1.3, 2.0), (1.0, 0.8), 600., 4600.), ("FillLeft", (0.6, -1.4, 1.6), (0.8, 0.6), 250., 6000.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 450., 140.0))


def on_contact_wants(n0, n1):
    # The worn bearing used as a drift loads both rings of the new one, so its contact counts like a tool's.
    if "new_bearing" in (n0,n1) and "worn_bearing" in (n0,n1): return True
    return any(k in (n0,n1) for k in ("dust_cap","new_bearing","washer","nut")) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def _flush(env):
    st = getattr(env, "_brin", None)
    if st is not None and st["k"] is not None:
        st["peak"] = max(st["peak"], st["fz"] / PHYS_DT); st["imp"] += st["fz"]; st.update(k=None, fz=0.0)


def _off_axis(p, c, q):
    """Distance (m) of the point p from the axis of a ring that lies at c, turned by the quaternion q (wxyz)."""
    w, x, y, z = q; a = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)); d = [float(p[i]) - float(c[i]) for i in range(3)]
    return math.sqrt(max(0.0, sum(v * v for v in d) - sum(u * v for u, v in zip(a, d)) ** 2))


def measure_hardware_contacts(env):
    """The public log combines both fingers under one tool name. Keep each jaw's
    vector impulse separately and measure the signed moment on the nut itself."""
    from pxr import PhysicsSchemaTools
    step = env.world.current_time_step_index
    if getattr(env, "_hardware_step", None) == step:
        return
    env._hardware_step = step
    if not hasattr(env, "_washer_jaws"):
        env._washer_jaws, env._nut_impulse = {}, 0.
    if not hasattr(env, "_body_names"):
        env._body_names = {}
    def body(collider):
        if collider not in env._body_names:
            path = str(PhysicsSchemaTools.intToSdfPath(collider))
            name = env.name_of(path)
            link = path.split("/Franka/")[-1].split("/")[0]
            env._body_names[collider] = (name, link)
        return env._body_names[collider]
    headers, data, anchors = env.sim_if.get_full_contact_report()
    nut_pose = None
    for h in headers:
        if not h.num_contact_data:
            continue
        a, b = body(h.collider0), body(h.collider1)
        if b[0] in ("nut", "washer", "dust_cap"):
            a, b, sign = b, a, -1.
        else:
            sign = 1.
        if a[0] not in ("washer", "nut", "dust_cap") or not b[0].startswith(("robot:", "tool:")):
            continue
        if a[0] == "washer":
            bucket = env._washer_jaws.setdefault(b, np.zeros(3))
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                imp = data[i].impulse
                bucket += sign * np.array([imp[0],imp[1],imp[2]])
        elif a[0] == "dust_cap":
            top = getattr(env,"_crown_top",None)
            if top is None or not getattr(env,"_caster",{}).get("cap_removed"):
                continue
            bucket = env._crown_jaws.setdefault(b, np.zeros(3))
            for i in range(h.contact_data_offset, h.contact_data_offset + h.num_contact_data):
                d=data[i]
                if d.position[2]>=top and sign*d.impulse[2]<0.:
                    bucket += sign*np.array([d.impulse[k] for k in range(3)])
        else:
            if nut_pose is None:
                centre, rot, _ = link_pose(env, "nut")
                nut_pose = centre, rot[:,2]
            centre, axis = nut_pose
            for seq, start, count in ((data, h.contact_data_offset, h.num_contact_data),
                                      (anchors, h.friction_anchors_offset, h.num_friction_anchors_data)):
                for i in range(start, start + count):
                    d = seq[i]
                    p, f = d.position, d.impulse
                    x,y,z = p[0]-centre[0], p[1]-centre[1], p[2]-centre[2]
                    env._nut_impulse += sign * ((y*f[2]-z*f[1])*axis[0] +
                        (z*f[0]-x*f[2])*axis[1] + (x*f[1]-y*f[0])*axis[2])


def on_contact(env, n0, n1, points, friction=()):
    """Inner-ring axial load of the new bearing: |z| of the normal and of the friction impulses of the robot, its tools and the
    worn bearing at r < INNER_R from its axis, summed over all contact pairs of one physics step."""
    if not on_contact_wants(n0, n1):
        return
    if "washer" in (n0,n1) or "nut" in (n0,n1):
        measure_hardware_contacts(env)
        return
    if "dust_cap" in (n0,n1):
        # A closing snap needs a downward load on the crown in this trace interval.
        # Pairs arrive sorted by name. Absolute axial impulse at the upper face
        # measures compression from either collider ordering.
        state = getattr(env,"_caster",{})
        if not state.get("cap_removed") and state.get("snap_path"): return
        step = env.world.current_time_step_index
        if getattr(env,"_crown_step",None)!=step:
            env._crown_step,env._crown_sum=step,0.
            # Pressed near its edge the crown tips by up to 2 deg (0.8 mm) on the lip's pads.
            env._crown_top=env.parts["dust_cap"].get_world_pose()[0][2]+.0045
        impulse = abs(sum(i[2] for p,i in points if p[2]>=env._crown_top))
        env._crown_sum += impulse / PHYS_DT
        if state.get("cap_removed"):
            measure_hardware_contacts(env)
        env._crown_force=max(getattr(env,"_crown_force",0.),env._crown_sum)
        return
    k = env.world.current_time_step_index; st = getattr(env, "_brin", None)
    if st is None:
        st = env._brin = {"k": None, "fz": 0.0, "peak": 0.0, "imp": 0.0, "c": None}
    if st["k"] != k:
        _flush(env); st["k"] = k; b = env.part_state("new_bearing"); st["c"], st["q"] = b["pos"], b["quat_wxyz"]
    inner = lambda p: _off_axis(p, st["c"], st["q"]) < INNER_R
    st["fz"] += abs(sum(float(i[2]) for p, i in points if inner(p))) + abs(sum(float(i[2]) for p, i in friction if inner(p)))


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_35_mm_up": 21, "finger_thickness_35_mm_up": 24,
                         "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def name_of(p):
    for token, name in (("/Fixture/","fixture"),("/PumpBore","housing"),("/Mech/Shoe","shoe"),("/Bench/","bench"),("/Bin/","bin"),("/Tray/","tray")):
        if token in p: return name
    return None

def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _sectors(A, path, r_in, r_out, z0, z1, a0, a1, n, pm, offset=0.0003):
    """Collider sectors of the annulus r_in..r_out from angle a0 to a1 (degrees); the inner chords clear r_in."""
    da = (a1 - a0) / n
    ri = r_in / math.cos(math.radians(da) / 2)
    for k in range(n):
        b0, b1 = math.radians(a0 + da * k), math.radians(a0 + da * (k + 1))
        pts = [[r * math.cos(a), r * math.sin(a), z] for a in (b0, b1) for r in (ri, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, pm=pm, offset=offset)


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _art_root(A, path, iters=32):
    art = UsdGeom.Xform.Define(A.stage, path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(iters); pa.CreateSolverVelocityIterationCountAttr(4)


def _world_joint(stage, kind, path, part, pos, quat, brk=None, brk_t=None, in_art=False):
    """A joint world -> part at the part's pose pos, quat (Gf.Quatf)."""
    k = kind.Define(stage, path)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); k.CreateLocalRot0Attr(quat)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    if brk is not None:
        k.CreateBreakForceAttr(float(brk)); k.CreateBreakTorqueAttr(float(brk_t))
    k.CreateExcludeFromArticulationAttr(bool(in_art)); k.CreateJointEnabledAttr(True)
    return k


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def _set_enabled(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))

def add_hardware(A,spec):
    st=A.stage
    h=spec["housing"]
    sx,sy=h["center_xy"]
    z0=h["collar_z"]
    n=spec["nut"]
    zinc=A.mat("NutZinc",(.83,.73,.39),.29,.85)
    alu=A.mat("CollarAlu",(.32,.37,.4),.33,.8)
    silver=A.mat("CapPlastic",(.58,.66,.72),.52,.04)
    pm=A.pmat("machined_alu",.40,.35)
    smooth=A.pmat("dust_cap_oiled",.13,.10,"min")
    def tube(path,key,ri,ro,lo,hi,look,material,n=16):
        _tube(A,path+"/"+key,ri,ro,lo,hi,look)
        _sectors(A,path+"/"+key+"Col",ri,ro,lo,hi,0,360,n,material,.00015)

    def lands(path,r,z,t,look,material):
        # Three machined thrust lands define one plane without dozens of
        # coincident contacts between the flat polygonal annuli.
        for i in range(3):
            a=i*2*math.pi/3
            c=(r*math.cos(a),r*math.sin(a),z+t/2)
            sz=(.0035,.0035,t)
            A.box(path+f"/Land{i}",c,sz,look,.00008)
            A.collider_box(path+f"/LandCol{i}",c,sz,material,.00012)
    # A retaining collar keeps the nut captive when lifted from the stud.
    _art_root(A,CAP_ART)
    C=PARTS["collar"]
    cp=S._rigid(A,C,(sx,sy,z0),0.,.16)
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(6e-5,6e-5,5e-5))
    tube(C,"Foot",.0048,.0203,.00085,.005,alu,pm)
    lands(C+"/FootPads",.015,0,.00085,alu,pm)
    tube(C,"Web",.0048,.024,.005,.0098,alu,pm)
    tube(C,"Well",.012,.024,.0098,.0348,alu,pm)
    tube(C,"Lip",.012,.0198,.0348,.0421,alu,pm)
    lands(C+"/LipPads",.016,.0421,.0009,alu,pm)
    W=PARTS["washer"]
    S._rigid(A,W,(sx,sy,h["washer_z"]),0.,.0047)
    pw=A.pmat("washer",.32,.26)
    spring = A.mat("SpringSteel", (.65,.69,.74), .29, .86)
    for i in range(36):
        pts = []
        for j in (i,i+1):
            angle = 2*math.pi*j/36
            low = WAVE_RISE*(1-math.cos(3*angle))/2
            pts.extend([[r*math.cos(angle),r*math.sin(angle),z]
                        for r in (.0046,.0209) for z in (low,low+WAVE_T)])
        face = _fine_hull(A,W+f"/Wave{i}",pts,spring)
        A.make_collider(face,pw,.00008)
    K=PARTS["dust_cap"]
    S._rigid(A,K,(sx,sy,h["cap_z"]),0.,.035)
    tube(K,"Skirt",.0206,.0247,0,.004,silver,smooth)
    _prism_hull(A,K+"/Crown",_poly(.0247,48),.004,.006,silver,smooth,.0003)
    # A shallow fluted crown cannot hold a vacuum seal.
    for i in range(7):
        dy=(i-3)*.005
        half=math.sqrt(.021**2-dy**2)
        A.box(K+f"/Rib{i}",(0,dy,.0063),(2*half,.0015,.0006),silver,.0002)
    N = PARTS["nut"]; np_ = S._rigid(A, N, (sx, sy, z0 + NUT_Z), n["rest_deg"], 0.012)
    UsdPhysics.MassAPI(np_).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 2e-6))
    pn = A.pmat("greased_flats", .012, .01, "min")
    for k in range(6):
        a, b = math.radians(60 * k), math.radians(60 * (k + 1))
        pts = [[r * math.cos(t), r * math.sin(t), z] for t in (a, b) for r in (NUT_HOLE / math.cos(math.pi / 6), NUT_R) for z in (0.0, NUT_H)]
        _hull(A, N + f"/Col{k}", pts, pm=pn); _hull(A, N + f"/Vis{k}", pts, zinc)
    A.box(N+"/Witness",(NUT_R-.0013,0,NUT_H+.00004),(.0018,.0012,.00008),
          A.mat("WitnessRed",(.8,.03,.015),.6),0.)
    jt = UsdPhysics.RevoluteJoint.Define(st, NUT_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(C)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(N)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(NUT_Z))); jt.CreateLocalRot0Attr().Set(_q(n["rest_deg"]))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(0.02); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(n["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    jt.CreateLowerLimitAttr(-.02); jt.CreateUpperLimitAttr(.02)


def privileged_observation(env):
    sp=env.spec
    objs={}
    for k in PARTS:
        row=env.part_state(k)
        objs[k]={"pos":np.round(row["pos"],6).tolist(),"quat_wxyz":np.round(row["quat_wxyz"],7).tolist()}
    for k in ("new_bearing","worn_bearing"):
        objs[k]["size_m"]={"width":B_W,"outer_diameter":B_OD,"bore_diameter":B_ID}
    st=mechanism_state(env)
    for obj in objs.values(): obj["yaw_deg"]=_yaw(_R(obj["quat_wxyz"]))
    objs["dust_cap"].update(diameter_m=.0494,height_m=.0066,origin="underside of rolled rim")
    objs["washer"].update(outer_diameter_m=.0418,bore_m=.0092,thickness_m=WAVE_T,wave_height_m=WAVE_RISE,origin="underside")
    objs["collar"].update(height_m=.043,well_floor_m=.0098,well_diameter_m=.024,outer_diameter_m=.048)
    objs["nut"].update(h_m=NUT_H,across_flats_m=NUT_AF,turned_deg=round(st["angle"],2))
    # The in-process API also gets the wrist sensor used by the live service.
    force, moment = env.wrist_wrench()
    return {"wrist_wrench":{"force_N":force.tolist(),"torque_Nm":moment.tolist()},"objects":objs,"fixtures":{"housing":sp["housing"],"scrap_bin":sp["bin"],"dish":sp["dish"],"bench_top_z":BENCH_Z,"cap_rest":sp["cap_rest"]}}


def hold(stage,path,part,p,q,force=None,art=False):
    return _world_joint(stage,UsdPhysics.FixedJoint,path,part,p,q,force,1.e4,art)

def axial_seat(stage,path,part,p,q,force):
    j=_world_joint(stage,UsdPhysics.Joint,path,part,p,q,force,1.e4)
    lim=UsdPhysics.LimitAPI.Apply(j.GetPrim(),"transZ")
    lim.CreateLowAttr(-.010)
    lim.CreateHighAttr(.00005)
    for ax in ("rotX","rotY","rotZ"):
        lim=UsdPhysics.LimitAPI.Apply(j.GetPrim(),ax)
        lim.CreateLowAttr(1.)
        lim.CreateHighAttr(-1.)
    j.CreateCollisionEnabledAttr(True)
    return j

def cap_snap(stage,path,position,quat):
    # The snap flexes axially and rocks on the physical collar pads.
    # Its retaining lip clears when the spring reaches its breakaway extension.
    snap = _world_joint(stage,UsdPhysics.Joint,path,"dust_cap",position,quat)
    for axis in ("transX","transY"):
        play = UsdPhysics.LimitAPI.Apply(snap.GetPrim(),axis)
        play.CreateLowAttr(-.00085)
        play.CreateHighAttr(.00085)
    for axis in ("transZ","rotX","rotY"):
        drive = UsdPhysics.DriveAPI.Apply(snap.GetPrim(),axis)
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(SNAP_K if axis=="transZ" else .003)
        drive.CreateDampingAttr(12. if axis=="transZ" else .00035)
        drive.CreateTargetPositionAttr(0.)
    snap.CreateCollisionEnabledAttr(True)

def post_build(H,spec):
    stage=H["stage"]
    h=spec["housing"]; xy=h["center_xy"]
    hold(stage,THREAD_J,"collar",(*xy,h["collar_z"]),_q(0),art=True)
    axial_seat(stage,ROOT+"/Mech/Grease","washer",(*xy,h["washer_z"]),_q(0),spec["grease_N"])
    cap_snap(stage,ROOT+"/Mech/Snap",(*xy,h["cap_z"]),_q(0))
    return {"retention":[THREAD_J,ROOT+"/Mech/Grease",ROOT+"/Mech/Snap"]}

def mechanism_state(env):
    if not hasattr(env,"_caster"):
        env._caster={"prev":env.spec["nut"]["rest_deg"],"angle":0.,"thread":"engaged",
                     "nut_yaw":env.spec["nut"]["rest_deg"],"tightest":0.,"catch":0.,
                     "snap_path":ROOT+"/Mech/Snap", "snap_origin":np.array([*env.spec["housing"]["center_xy"],env.spec["housing"]["cap_z"]]),
                     "snap_axis":np.array([0.,0.,1.]),"cap_peak_deg":0., "cracked":False,"factory_nut":True,
                     "snap":True,"cap_away":False,"serial":0,"thread_path":THREAD_J}
    return env._caster

def link_pose(env, name):
    position, quat = env.parts[name].get_world_pose()
    return position, _R(quat), quat


def on_seat(pose, xy, z, lateral, axial, tilt=2.0):
    position, rotation, _ = pose
    return (math.hypot(position[0]-xy[0], position[1]-xy[1]) < lateral
            and abs(position[2]-z) < axial
            and rotation[2,2] > math.cos(math.radians(tilt)))


def anchor_link(env, state, name, path, pose):
    state["serial"] += 1
    path += str(state["serial"])
    position, _, quat = pose
    hold(env.stage, path, name, position, Gf.Quatf(*map(float,quat)), art=True)
    return path


def update_thread(env, state, h, collar):
    # Measure the nut relative to its carrier, so carrying them together adds no turns.
    position, rotation, _ = collar
    nut = link_pose(env,"nut")[1]
    angle = _yaw(rotation.T @ nut)
    state["angle"] += (angle-state["prev"]+180) % 360 - 180
    state["prev"] = angle
    sign = env.spec["nut"]["loosen_sign"]
    if state["factory_nut"] and state["torque"]*sign >= env.spec["nut"]["breakaway_Nm"]:
        j = UsdPhysics.RevoluteJoint.Get(env.stage, NUT_J)
        lo, hi = (-.5, LIMIT_DEG) if sign>0 else (-LIMIT_DEG, .5)
        j.GetLowerLimitAttr().Set(lo)
        j.GetUpperLimitAttr().Set(hi)
        state["factory_nut"] = False
        env.event("nut_broke_loose", torque_Nm=round(state["torque"]*sign,3))
    loose_deg = state["angle"] * sign
    yaw = _yaw(nut)
    tightened = -sign * ((yaw-state["nut_yaw"]+180) % 360 - 180)
    state["nut_yaw"] = yaw
    if state["thread"] in ("started","engaged"):
        state["tightest"] = min(state["tightest"],loose_deg)
        if loose_deg >= max(720,state["tightest"]+10):
            _set_enabled(env, state["thread_path"], False)
            state.update(thread="loose",catch=0.)
            env.event("thread_free", degrees=round(loose_deg,1))
        elif state["thread"] == "started" and loose_deg < 30:
            state["thread"] = "engaged"
        return round(loose_deg,2)
    # A free collar lifts off at any time. The thread catches when the nut, on its seat, turns the
    # tightening way over the stem (in the world: a free collar turns along with its nut). The stem lets
    # the collar lie up to 1.9 mm off its axis, and every such place counts. Straight after the release
    # more turn is needed, so that backing the socket off the nut does not catch it again.
    if state["thread"] == "loose" and position[2] > h["collar_z"] + .003:
        state["thread"] = "off"
    seated = on_seat(collar,h["center_xy"],h["collar_z"],.0021,.00055)
    state["catch"] = max(0.,state["catch"]+tightened) if seated else 0.
    if state["catch"] >= (10. if state["thread"]=="off" else 45.):
        state["thread_path"] = anchor_link(env,state,"collar",THREAD_J,collar)
        state.update(thread="started",tightest=loose_deg)
        env.event("thread_started")
    return round(loose_deg,2)


def update_snap(env, state, h, collar):
    cap = link_pose(env,"dust_cap")
    position, rotation, quat = cap
    if state["snap_path"]:
        tilt = math.degrees(math.acos(float(np.clip(np.dot(rotation[:,2],collar[1][:,2]),-1.,1.))))
        state["cap_peak_deg"] = max(state["cap_peak_deg"],tilt)
        if tilt > 4. and not state["cracked"]:
            state["cracked"] = True
            env.event("cap_cracked", tilt_deg=round(tilt,3))
        if np.dot(position-state["snap_origin"],state["snap_axis"])*SNAP_K < env.spec["snap_N"] and not state["cracked"]:
            return
        _set_enabled(env,state["snap_path"],False)
        state.update(snap_path=None,snap=False)
        env.event("snap_released", tilt_deg=round(tilt,3))
    if math.hypot(*(position[:2]-h["center_xy"])) >= .035:
        state["cap_removed"] = True
    # Off the lip: from now on a press can snap it on (again). On the lip it lies up to 3.1 mm off the
    # stem: 1.9 mm of the collar on the stem and 1.2 mm of the cap on the collar.
    if not on_seat(cap,h["center_xy"],h["cap_z"],.004,.002,5.0):
        state.update(snap=False,cap_away=True)
    pressed = getattr(env,"_crown_force",0.0)
    env._crown_force = 0.0
    if not state["cap_away"] or pressed < 8.0 or state["thread"] not in ("started","engaged"):
        return
    # The cap fits the actual installed lip. Its stand must never catch the snap.
    centre, frame, _ = collar
    local = frame.T @ (position-centre)
    if (np.linalg.norm(local[:2]) < .0016 and abs(local[2]-.039) < .0008
            and np.dot(frame[:,2],rotation[:,2]) > math.cos(math.radians(2.4))):
        state["serial"] += 1
        path = ROOT + f"/Mech/Snap{state['serial']}"
        cap_snap(env.stage,path,position,Gf.Quatf(*map(float,quat)))
        state.update(snap=True,snap_path=path,snap_origin=position.copy(),snap_axis=rotation[:,2].copy())
        state["cap_away"] = False
        env.event("cap_snapped",force_N=round(pressed,1))


def update_hardware(env):
    state = mechanism_state(env)
    h = env.spec["housing"]
    collar = link_pose(env,"collar")
    state["torque"] = getattr(env,"_nut_impulse",0.) * 30.
    env._nut_impulse = 0.
    washer = 30.*sum(np.linalg.norm(v) for v in getattr(env,"_washer_jaws",{}).values())
    env._washer_jaws = {}
    angle = update_thread(env,state,h,collar)
    update_snap(env,state,h,collar)
    press = 30.*sum(np.linalg.norm(v) for v in getattr(env,"_crown_jaws",{}).values())
    env._crown_jaws = {}
    return {"cap_press_N":round(press,4),"cap_held_tilt_deg":round(state["cap_peak_deg"],4),"cap_cracked":state["cracked"],
            "washer_load_N":round(washer,4),"nut_tightening_Nm":round(-env.spec["nut"]["loosen_sign"]*state["torque"],5),
            "nut_loosened_deg":angle,"thread":state["thread"],"snap":state["snap"]}


def extra_state(env):
    _flush(env)
    br = getattr(env,"_brin",None)
    imp = br["imp"] if br else 0.
    if br: br["imp"]=br["peak"]=0.
    return {**update_hardware(env),"inner_ring_axial_impulse_Ns":round(imp,7),
            "wrist_N":round(float(np.linalg.norm(env.wrist_wrench()[0])),3)}

def pip_focus(env):
    if env.focus is not None: return env.focus
    return [*env.spec["housing"]["center_xy"],env.spec["housing"]["seat_z"]+.018]

def CAMERAS(spec):
    return {"overview":MAIN_CAM,"housing_top":((.51,.025,1.15),(.5,.02,.88),40.),
            "rim_side":((.72,.25,1.01),(.50,.02,.91),40.),
            "parts":((.71,-.47,1.18),(.48,-.20,.81),34.)}
