"""Flat door leaf, removable security rose and serviceable mortise lock. Dimensions in metres."""
from collections import deque
import math
import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "change-the-door-lock"
TITLE = "Door lock change: rose, clamp screw and cylinder"
GOAL = "Replace the door cylinder, cycle the edge bolt and secure the rose."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
MECH = ROOT + "/Mech"
BENCH_Z = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
MAIN_CAM = ((.05, .96, 1.56), (.43, -.01, .862), 27.)
PIP_OFF = (-.10, .14, .13)
PIP_FOCAL = 40.
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = IK_SMOOTH = True
PARTS = {"cover": ROOT + "/Rose", "bolt": MECH + "/Edge/Bolt"}
for n in ("old", "new"):
    PARTS[n] = MECH + "/" + n + "/Cylinder"
    PARTS[n + "_key"] = MECH + "/" + n + "/Bow"
SEALABLE = {k: k == "cover" for k in PARTS}
VMECH = MECH + "/ClampScrew"
CLAMP = MECH + "/RoseClamp"
OLD_HOLD, FIT, NEW_HOLD = [MECH + "/" + n for n in ("OldClamp","Fit","NewClamp")]
DECLARED_JOINTS = [CLAMP, FIT, OLD_HOLD, NEW_HOLD, VMECH, MECH+"/Screw", MECH+"/Edge", MECH+"/old/", MECH+"/new/"]
COVER_R, COVER_T, RECESS_R = .045, .008, .0454
SCREW_R, HEAD_R, HEAD_H = .038, .005, .005
SCREW_MASS, SCREW_INERTIA = .05, 5e-6
SLOT_W, SLOT_D, SLOT_CH = .002, .0025, .0003
HEX_AF, HEX_HEAD_H, HEX_HEAD_GAP, HEX_DAMPING = .013, .0055, .001, 100.
NEW_FIT = MECH + "/InsertionFit"
DECLARED_JOINTS.append(NEW_FIT)
LENGTH = .060
POCKET_X = .031
LOOSE_DEG, TIGHT_DEG = 720., 30.
# M4 x 0.7 keeper screws and a 1 mm pitch clamp spindle.
KEEPER_SPREAD = 360.
SHOE_SNUG = 48.  # degrees of comparator rise from its unloaded reading
SHOE_YIELD = 100.
LEAF_YIELD_N = 8.
STRIKE = ROOT + "/Door/ProofBox"
DECLARED_JOINTS.append(STRIKE)
SHOE_STRIP = 36.
DIAL = ROOT + "/ClampIndicator"
DECLARED_JOINTS.append(DIAL)
KEY_IN = {"height": .002, "side": .002, "turn_deg": 15., "tilt_deg": 15.}   # a key put back this near its plug goes in
FOOTER = "Declared threads, key plugs, cylinder retention and bolt drive; tool changes at the station."
INTRO_LINE = "Find the free key direction, clamp thread hand and pull-out load by touch."

def make_spec(seed, variant=None):
    rng = np.random.default_rng(31800 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    top = .899
    case = {"center_xy":[.495+j(.011), .012+j(.014)], "yaw_deg":j(6),
            "top_z":top, "seat_z":top-COVER_T, "face_z":top-COVER_T-.009}
    spec = {"task":TASK_ID, "seed":int(seed), "worktop_z":BENCH_Z, "units":"m",
            "robot_base":[0.,0.,.812], "clear_top_z":top+.01, "case":case,
            "screws":{"r":SCREW_R,"angles_deg":[90.,270.], "slot_yaw_deg":[j(50),j(50)],
                      "friction_torque_Nm":.28+j(.055), "thread_hand":["right","right"]},
            "cover":{"mass":.28,"mu":.35,"slot_half_deg":12., "label":{"xy_local":[0.,0.],"size":[.014,.040]}},
            "tray":{"center_xy":[.323+j(.01),-.194+j(.012)], "top_z":.812, "yaw_deg":j(35)},
            "bin":{"center_xy":[.32+j(.01),.225+j(.01)], "inner":[.12,.10], "floor_z":.804, "wall_h":.073},
            "station":{"center_xy":[-.05,-.60], "top_z":1.10, "opening":[.25,.15], "depth":.27},
            "key_sign":int(rng.choice([-1,1])), "key_torque":.25+j(.10), "pull_N":12.+j(3.),
            "hidden":["key_sign","key_torque","pull_N","pocket.thread_hand","pocket.thread_friction_torque_Nm","screws.friction_torque_Nm"]}
    rim = case["seat_z"]
    ht = rim - (.057 + j(.003))
    spec["pocket"] = {"axis_xy":body_to_world(spec,[POCKET_X,0]), "rim_z":rim, "head_top_z":ht,
                      "pocket_floor_z":ht-.0081,"washer_t_m":.0016,"af_m":HEX_AF,"head_h_m":HEX_HEAD_H,
                      "mass_kg":.05,"mu":.4,"hex_yaw_deg":j(30.),"thread_hand":str(rng.choice(["left","right"])),
                      "thread_friction_torque_Nm":1.45+j(.23)}
    spec.update(cam_index_deg=spec["key_sign"]*float(rng.uniform(16.,78.)),
                cam_stop_m=float(rng.uniform(.006,.010)), insert_N=float(rng.uniform(3.,8.)))
    spec["hidden"] += ["cam_index_deg","cam_stop_m","insert_N"]
    # The threaded shoe fitted to the spare stands 0.20–0.85 mm proud.
    spec["shoe_pickup_deg"] = float(rng.uniform(72., 306.))
    spec["hidden"].append("shoe_pickup_deg")
    spec.update(shoe_tare_deg=float(rng.uniform(-180.,180.)),
                shoe_gain=float(rng.uniform(3.,9.)),
                strike_depth_mm=float(rng.uniform(18.4,20.2)))
    spec["hidden"] += ["shoe_gain","strike_depth_mm"]
    return spec

def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z, BENCH_Z + 0.70]}


def _rot(yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s], [s, c]])


def body_to_world(spec, xy):
    v = spec["case"]; return (np.array(v["center_xy"]) + _rot(v["yaw_deg"]) @ np.asarray(xy, float)).tolist()


def screw_xy(spec, k):
    a = math.radians(spec["screws"]["angles_deg"][k]); r = spec["screws"]["r"]
    return body_to_world(spec, [r * math.cos(a), r * math.sin(a)])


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


def add_screws(A, spec):
    """Two slotted screws, each the link of a fixed-base articulation: revolute joint (z), angular drive with
    stiffness 0, damping, max torque = friction torque (Coulomb friction), one-sided stop at the seat (tightening)."""
    st = A.stage; sc = spec["screws"]; v = spec["case"]; zt = v["top_z"]
    steel = A.mat("ScrewBlack", (.06, .06, .07), .35, .8)
    pm = A.pmat("screw_steel", .35, .30)
    out = []
    for k in range(2):
        sx, sy = screw_xy(spec, k)
        PM = ROOT + f"/Mech/Screw{k}"
        z_top = zt - 0.0005; z_bot = z_top - HEAD_H
        base = _fixed_base_articulation(A, PM, (sx, sy, z_bot - 0.004))
        PL = PM + "/Head"
        hy = sc["slot_yaw_deg"][k]
        hp = S._rigid(A, PL, (sx, sy, z_top), hy, SCREW_MASS)               # head frame yaw = slot yaw (slot along local y)
        # screw link = head + shank; explicit inertia: with the 4 g / 5e-8 kg m2 of the bare head, blade contacts on the
        # slot walls saturated at ~13 N (0.05 N m) against the heavy hand and the blade sank through the wall
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        # head collider (head frame): two half-cheese pieces either side of the slot (0.3 mm chamfer at the slot mouth)
        # + the floor under the slot
        w2 = SLOT_W / 2
        for side in (-1, 1):
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            arc = [[x, y] for x, y in arc if abs(x) >= w2]
            lo = [[side * w2, -math.sqrt(HEAD_R ** 2 - w2 ** 2)], [side * w2, math.sqrt(HEAD_R ** 2 - w2 ** 2)]] + arc
            hi = [[side * (w2 + SLOT_CH), -math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)], [side * (w2 + SLOT_CH), math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)]] + [[x, y] for x, y in arc if abs(x) >= w2 + SLOT_CH]
            pts = [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi]
            h = A.hull(PL + f"/Col/Half{'P' if side > 0 else 'M'}", pts, None); A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
        fl = A.hull(PL + "/Col/Floor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], None)
        A.make_collider(fl, pm, .0003); UsdGeom.Imageable(fl).MakeInvisible()
        # visual: cheese head with a dark slot
        A.prism(PL + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
        A.box(PL + "/VisSlot", (0, 0, -SLOT_D / 2 + 0.0001), (SLOT_W, 2 * HEAD_R - 0.0002, SLOT_D), A.mat("SlotDark", (.02, .02, .02), .7), .00005)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
        jt.CreateBody0Rel().SetTargets([base]); jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Z")
        qh = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(hy)).GetQuat()
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(HEAD_H + 0.004))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(qh.GetReal()), *map(float, qh.GetImaginary())))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateCollisionEnabledAttr(False)
        lo, hi = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(float(lo)); jt.CreateUpperLimitAttr(float(hi))   # seated: no turning in the tightening direction
        drv = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(20.0)
        drv.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
        # visual shank stub below the cover slot
        A.prism(PM + "/ShankVis", (sx, sy, z_bot - 0.004), 0.0025, 0.008, steel, 16)
        out.append(PL)
    return out


def add_cover(A, spec):
    """Flush security rose with open screw cutouts and a raised, unsealable crest."""
    st = A.stage; v = spec["case"]; cv = spec["cover"]; cx, cy = v["center_xy"]; yaw = v["yaw_deg"]
    zs = v["seat_z"]; zc = zs + COVER_T / 2 + 0.0001
    PC = PARTS["cover"]
    S._rigid(A, PC, (cx, cy, zc), yaw, cv["mass"])
    PhysxSchema.PhysxRigidBodyAPI(st.GetPrimAtPath(PC)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_steel", cv["mu"], cv["mu"] - .05)
    steel = A.mat("CoverSteel", (.62, .64, .66), .28, 1.)
    h2 = COVER_T / 2; r_in = SCREW_R - HEAD_R - 0.0012
    disc = A.hull(PC + "/Col/Core", [[x, y, z] for x, y in _poly(r_in, 48) for z in (-h2, h2)], steel)
    A.make_collider(disc, pm, .0002)
    sh = cv["slot_half_deg"]
    for nm, (a0, a1) in (("E", (-90.0 + sh, 90.0 - sh)), ("W", (90.0 + sh, 270.0 - sh))):
        arc = [[COVER_R * math.cos(math.radians(a)), COVER_R * math.sin(math.radians(a))] for a in np.linspace(a0, a1, 25)]
        h = A.hull(PC + f"/Col/{nm}", [[x, y, z] for x, y in arc + [[0.0, 0.0]] for z in (-h2, h2)], steel)
        A.make_collider(h, pm, .0002)
    lab = cv["label"]; lx, ly = lab["xy_local"]; sx_, sy_ = lab["size"]
    crest = A.mat("Relief", (.29, .22, .11), .25, .8)
    A.box(PC + "/Label", (lx, ly, h2 + 0.00045), (sx_, sy_, 0.0009), crest, .00005)
    A.make_collider(A.stage.GetPrimAtPath(PC + "/Label"), A.pmat("embossed_metal", .5, .45), .0002)
    for i, yy in enumerate((0.012, 0.006, 0.0, -0.006)):
        A.box(PC + f"/LabelText{i}", (lx, ly + yy, h2 + 0.00094), (sx_ * (0.7 if i else 0.8), 0.0018, 0.00002), A.mat("LabelInk", (.1, .1, .12), .8), .00001)
    A.box(PC + "/LabelTextRed", (lx, ly - 0.013, h2 + 0.00094), (sx_ * 0.6, 0.004, 0.00002), A.mat("ShieldAccent", (.76, .58, .24), .32, .7), .00001)
    # declared clamp: cover held to the world while the screws are tight
    cj = UsdPhysics.FixedJoint.Define(st, CLAMP)
    cj.CreateBody1Rel().SetTargets([PC])
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw)).GetQuat()
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(cx), float(cy), float(zc))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return {"cover": PC, "clamp": CLAMP}


def add_indicator(A, spec):
    """A mechanical test dial reads clamp shoe compression. Only its shell is solid."""
    xy = body_to_world(spec, [.085, .010])
    top = spec["case"]["top_z"]
    A.xform(DIAL, (*xy, top))
    cream = A.mat("DialIvory", (.94,.91,.80), .6)
    black = A.mat("DialBlack", (.025,.025,.025), .45)
    base = A.prism(DIAL+"/Case", (0,0,.003), .015, .006, cream, 48)
    A.make_collider(base, A.pmat("dial_case", .4,.35), .0002)
    for i, angle in enumerate(range(0,360,8)):
        tick = DIAL+f"/Tick{i}"
        A.xform(tick, (0,0,.0061), angle)
        A.box(tick+"/Ink", (.012,0,0), (.003 if i%5==0 else .0015,.00055,.0001), black, .00002)
    A.xform(DIAL+"/Pointer", (0,0,.0064))
    A.box(DIAL+"/Pointer/Needle", (.0056,0,0), (.0112,.0012,.0004), black, .0001)
    A.xform(DIAL+"/Pointer/Tip", (.0112,0,0))
    A.prism(DIAL+"/Hub", (0,0,.0066), .0014,.0006, black, 16)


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


def add_clamp_screw(A, spec):
    """A captive 13 mm hex at the bottom of the clamp pocket, with a one-sided seat stop."""
    st = A.stage; vt = spec["pocket"]
    ax, ay = vt["axis_xy"]
    zinc = A.mat("BoltZinc", (.72, .72, .70), .28, 1.0)
    # Origin at the top face for measuring hex seating depth.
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
    S._rigid(A, PB, (ax, ay, vt["head_top_z"]), vt["hex_yaw_deg"], vt["mass_kg"])
    pmb = A.pmat("clamp_steel", vt["mu"], vt["mu"] - .05)
    poly = _hex12(vt["af_m"])
    _polyprism(A, PB + "/Head", poly, -k_, 0.0, zinc, pmb)
    _polyprism(A, PB + "/TopChamfer", [[0.93 * x, 0.93 * y] for x, y in poly], -0.0003, 0.0002, zinc)
    A.prism(PB + "/WasherFace", (0, 0, -k_ - HEX_HEAD_GAP / 2), vt["af_m"] * 0.46, HEX_HEAD_GAP, zinc, 32)
    for i, (dx, dy) in enumerate([(-0.0022, 0.0), (0.0022, 0.0)]):
        A.box(PB + f"/Mark{i}", (dx, dy, 0.00022), (0.0012, 0.0025, 0.0001), A.mat("MarkDark", (.25, .25, .25), .6), .00003)
    j = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
    j.CreateBody0Rel().SetTargets([PM + "/Base"]); j.CreateBody1Rel().SetTargets([PB])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(k_ + 0.004)))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), vt["hex_yaw_deg"]).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(HEX_DAMPING)
    drv.CreateMaxForceAttr(float(vt["thread_friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.3, 7200.0) if vt["thread_hand"] == "right" else (-7200.0, 0.3)
    j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))       # seated: no turning in the tightening direction
    return {"head": PB, "thread_joint": PM + "/Thread"}


def clamp_sign(spec):
    """+1: right-hand clamp screw (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["pocket"]["thread_hand"] == "left" else 1.0


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _state(env):
    st = getattr(env, "_door_lock", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=ROOT + f"/Mech/Screw{k}/Head", name=f"rose_screw{k}"); h.initialize(); heads.append(h)
        y0 = [_yaw(np.asarray(h.get_world_pose()[1], float)) for h in heads]
        vh = SingleRigidPrim(prim_path=VMECH + "/Plug", name="clamp_head"); vh.initialize()
        vy0 = _yaw(np.asarray(vh.get_world_pose()[1], float))
        st = env._door_lock = {"heads": heads, "prev": y0, "acc": [0.0, 0.0], "max": [0.0, 0.0], "clamp": True, "clamp_path": CLAMP, "n_clamp": 0, "released_once": False,
                         "hex": vh, "vprev": vy0, "vacc": 0.0, "vmax": 0.0}
    return st


def clamp_angle(env):
    """Clamp screw loosening (deg, hand-aware: >= 720 = open, <= 30 = at its seat); st["vacc"] = raw head rotation
    (counter-clockwise from above positive), which is what observe() reports."""
    st = _state(env)
    y = _yaw(np.asarray(st["hex"].get_world_pose()[1], float))
    st["vacc"] += (y - st["vprev"] + 180.0) % 360.0 - 180.0; st["vprev"] = y
    a = clamp_sign(env.spec) * st["vacc"]; st["vmax"] = max(st["vmax"], a)
    return a


def screw_angles(env):
    """Loosening progress per screw (deg, hand-aware: >= 720 = backed out, <= 30 = at the seat). st["acc"] keeps the
    raw head rotation (counter-clockwise from above positive), which is what observe() reports."""
    st = _state(env)
    for k, h in enumerate(st["heads"]):
        y = _yaw(np.asarray(h.get_world_pose()[1], float))
        st["acc"][k] += (y - st["prev"][k] + 180.0) % 360.0 - 180.0; st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(env.spec, k) * st["acc"][k])
    return [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]


def cover_seated(env, tol_mm=0.4, tol_deg=4.0):
    sp = env.spec; v = sp["case"]; c = env.part_state("cover")
    p = np.array(c["pos"]); q = c["quat_wxyz"]
    lat = math.hypot(p[0] - v["center_xy"][0], p[1] - v["center_xy"][1]) * 1000
    dz = (p[2] - COVER_T / 2 - v["seat_z"]) * 1000
    w, x, y, z = q; tilt = math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))
    dyaw = (_yaw(q) - v["yaw_deg"] + 180.0) % 360.0 - 180.0
    dyaw = min(abs(dyaw), abs(abs(dyaw) - 180.0))         # the cover is symmetric under a half turn
    return bool(lat <= 1.0 and abs(dz) <= tol_mm and tilt < 1.0 and dyaw <= tol_deg), {"lat_mm": lat, "dz_mm": dz, "tilt_deg": tilt, "dyaw_deg": dyaw}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]

def rectangle(x0,x1,y0,y1):
    return [(x0,y0),(x1,y0),(x1,y1),(x0,y1)]

def circle(x,y,r,n=32):
    return [(x+a,y+b) for a,b in _poly(r,n)]

def profile(play=0.):
    # The narrow toe keys the round-ended shell to the case.
    w=.0085+play; toe=.0058+play
    return [(-toe,-.0165-play),(toe,-.0165-play),(toe,-.006-play),
            (w,-.006-play),(w,.0115+play),(.0055+play,.0165+play),
            (-.0055-play,.0165+play),(-w,.0115+play),(-w,-.006-play),
            (-toe,-.006-play)]


def slab(A,path,outline,holes,bottom,top,mat,pm):
    """Sweep horizontal chords between polygon vertices to leave real open bores."""
    rings=[outline]+holes
    levels=sorted(set(round(y,9) for ring in rings for _,y in ring))
    index=0
    for lo,hi in zip(levels,levels[1:]):
        mid=(lo+hi)/2
        crossings=[]
        for ring in rings:
            for (x,y),(u,v) in zip(ring,ring[1:]+ring[:1]):
                if min(y,v)<mid<max(y,v):
                    slope=(u-x)/(v-y)
                    crossings.append((x+(mid-y)*slope,x+(lo-y)*slope,x+(hi-y)*slope))
        crossings.sort()
        for left,right in zip(crossings[::2],crossings[1::2]):
            if right[0]-left[0]<1e-8: continue
            poly=[(left[1],lo),(right[1],lo),(right[2],hi),(left[2],hi)]
            name=path+f"/R{index}"
            if abs(left[1]-left[2])+abs(right[1]-right[2])<1e-9:
                center=((left[0]+right[0])/2,mid,(bottom+top)/2)
                size=(right[0]-left[0],hi-lo,top-bottom)
                A.box(name,center,size,mat,0.)
                A.collider_box(name+"Col",center,size,pm,.00012)
            else:
                _prism_hull(A,name,poly,bottom,top,mat,pm,.00012)
            index+=1

def box(A,path,center,size,mat,pm):
    A.box(path,center,size,mat,.0006)
    A.collider_box(path+"Col",center,size,pm,.00015)

def yaw_quat(deg):
    a=math.radians(deg)*.5
    return Gf.Quatf(math.cos(a),0.,0.,math.sin(a))

def world_hold(stage,path,body,pos,quat):
    joint=UsdPhysics.FixedJoint.Define(stage,path)
    joint.CreateBody1Rel().SetTargets([body])
    joint.CreateLocalPos0Attr(Gf.Vec3f(*map(float,pos)))
    joint.CreateLocalRot0Attr(quat)
    joint.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1,0,0,0))
    joint.CreateExcludeFromArticulationAttr(True)
    return joint

def add_door(A,s):
    c=s["case"]; yaw=c["yaw_deg"]; cx,cy=c["center_xy"]
    top,seat,face=c["top_z"],c["seat_z"],c["face_z"]
    fz=face-LENGTH
    P=ROOT+"/Door"
    A.xform(P,(cx,cy,0),yaw)
    oak=A.mat("HoneyOak",(.44,.24,.12),.43)
    edge=A.mat("Endgrain",(.34,.18,.09),.55)
    steel=A.mat("LockCase",(.38,.41,.43),.34,.85)
    pm=A.pmat("case",.30,.23)
    # The pocket and rose are machined in the same mortise. The service side faces up.
    xx=(-.053,.75); yy=(-.94,1.00); q=.052
    low=fz-.006
    for n,(xa,xb,ya,yb) in enumerate([(q,xx[1],*yy),(xx[0],q,yy[0],-q),(xx[0],q,q,yy[1])]):
        box(A,P+f"/Timber{n}",((xa+xb)/2,(ya+yb)/2,(low+top)/2),(xb-xa,yb-ya,top-low),oak,pm)
    # Shallow field panels and mouldings parallel to the long grain.
    for i,y in enumerate((-.64,-.07,.52)):
        for j,x in enumerate((.20,.51)):
            A.box(P+f"/Panel{i}{j}",(x,y,top+.0004),(.253,.45,.0008),edge,.0003)
            box(A,P+f"/Field{i}{j}",(x,y,top+.0015),(.241,.438,.003),oak,pm)
    case=rectangle(xx[0],q,-q,q)
    bore=profile(.0004)
    pocket=circle(POCKET_X,0,.014)
    pbot=s["pocket"]["pocket_floor_z"]
    slab(A,P+"/LowerCase",case,[],low,fz,steel,pm)
    # Each wall is a single uninterrupted guide down the length of the shell.
    # Splitting the case at the edge mortise and the screw well keeps their mesh
    # boundaries away from the profile, where a long shell can otherwise catch.
    middle=rectangle(-.016,.015,-q,q)
    relief=rectangle(-.014,.014,-.018,.018)
    # The upper bore clears the replacement cam disc. The two ends still guide the toe.
    cam_guide=[(.0062,-.0169),(.0062,-.0118),(.0119,-.0118),(.0119,.0118),
               (.0088,.0118),(.0059,.0169),(-.0059,.0169),(-.0088,.0118),
               (-.0119,.0118),(-.0119,-.0118),(-.0062,-.0118),(-.0062,-.0169)]
    for i,(bot,cap,cut) in enumerate(((fz,fz+.025,bore),(fz+.025,fz+.035,relief),(fz+.035,face,cam_guide))):
        slab(A,P+f"/Guide{i}",middle,[cut],bot,cap,steel,pm)
    stop_z=fz+.031+s["cam_stop_m"]
    underside=fz+.0345
    box(A,P+"/CamStop",(.0117,0,(stop_z+underside)/2),
        (.0044,.0010,stop_z-underside),steel,pm)
    right=rectangle(.015,q,-q,q)
    slab(A,P+"/WellBase",right,[],fz,pbot,steel,pm)
    slab(A,P+"/Well",right,[pocket],pbot,seat,steel,pm)
    ez=fz+.022
    left=rectangle(xx[0],-.016,-q,q)
    slab(A,P+"/EdgeLow",left,[],fz,ez,steel,pm)
    for i,(y0,y1) in enumerate(((-q,-.009),(.009,q))):
        slab(A,P+f"/EdgeSide{i}",rectangle(xx[0],-.016,y0,y1),[],ez,ez+.014,steel,pm)
    slab(A,P+"/EdgeHigh",left,[],ez+.014,seat,steel,pm)
    # A narrow central counterbore accepts a rotating 19 mm shank. The two
    # end clearances pass the long profile, but not the width of a stock finger.
    stations=[(-.0195,.0073),(-.012,.0073),(-.007,.0118),(-.003,.0118),
              (.003,.0118),(.007,.0118),(.012,.0095),(.018,.0078),(.0195,.0073)]
    throat=[(w,y) for y,w in stations]+[(-w,y) for y,w in reversed(stations)]
    slab(A,P+"/Counterbore",middle,[throat],face,seat,steel,pm)
    slab(A,P+"/RoseLip",case,[circle(0,0,RECESS_R,48)],seat,top,oak,pm)
    washer=A.prism(P+"/Washer",(POCKET_X,0,pbot+.0008),.0105,.0016,steel,32)
    A.make_collider(washer,pm,.0003)
    # The edge bolt slides through a cut-out which opens at the edge of the leaf.
    bx,by=body_to_world(s,[-.037,0]); bz=ez+.007
    bp=MECH+"/Edge"
    base=_fixed_base_articulation(A,bp,(bx,by,bz))
    # A loaded measuring reed must continue to report contact during a hold.
    PhysxSchema.PhysxArticulationAPI(A.stage.GetPrimAtPath(bp)).CreateSleepThresholdAttr(0.)
    S.rigid(A,PARTS["bolt"],(bx,by,bz),yaw,.085)
    box(A,PARTS["bolt"]+"/Tongue",(0,0,0),(.031,.015,.011),A.mat("BoltBrass",(.62,.40,.14),.25,.78),pm)
    j=UsdPhysics.PrismaticJoint.Define(A.stage,bp+"/Slide")
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([PARTS["bolt"]])
    j.CreateLocalRot0Attr(yaw_quat(yaw)); j.CreateAxisAttr("X")
    j.CreateLowerLimitAttr(-.022); j.CreateUpperLimitAttr(0.)
    drive=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"linear")
    drive.CreateStiffnessAttr(18000.); drive.CreateDampingAttr(60.)
    drive.CreateMaxForceAttr(80.); drive.CreateTargetPositionAttr(0.)
    # An opaque bench strike carries a replaceable spring feeler. Keep the
    # entrance and witness fixed as the hidden back of the pocket is adjusted.
    A.xform(STRIKE, (0,0,bz))
    left=-.0525
    for side in (-1,1):
        box(A,STRIKE+f"/Cheek{side+1}", (left-.014,side*.010,0),(.028,.003,.017),steel,pm)
    for name,z in (("Roof",.009),("Floor",-.009)):
        box(A,STRIKE+"/"+name,(left-.014,0,z),(.028,.023,.002),steel,pm)
    box(A,STRIKE+"/Back",(left-.027,0,0),(.002,.023,.018),steel,pm)
    box(A,STRIKE+"/Leaf",(left-s["strike_depth_mm"]/1000.-.0005,0,0),(.001,.016,.014),steel,pm)
    A.xform(STRIKE+"/Flag",(left-.015,0,.0104))
    A.box(STRIKE+"/Flag/Index",(0,0,0),(.005,.00055,.0006),A.mat("ProofWhite",(.98,.96,.85),.4),.0001)
    for i,y in enumerate((0.,.0008,.0024,.0064)):
        A.box(STRIKE+f"/Scale{i}",(left-.019,y,.0102),(.003,.00035,.0003),
              A.mat("ProofRed",(.85,.035,.02),.4) if i==3 else A.mat("ProofInk",(.01,.01,.02),.4),.00005)
    return P

def add_cylinder(A,s,n):
    c=s["case"]; old=n=="old"; tray=s["tray"]
    xy=c["center_xy"] if old else tray["center_xy"]
    yaw=c["yaw_deg"] if old else tray["yaw_deg"]
    z=c["face_z"]-LENGTH if old else tray["top_z"]+.00005
    P=PARTS[n]; art=MECH+"/"+n
    root=UsdGeom.Xform.Define(A.stage,art).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    phys=PhysxSchema.PhysxArticulationAPI.Apply(root)
    phys.CreateEnabledSelfCollisionsAttr(False); phys.CreateSolverPositionIterationCountAttr(48)
    shell=S.rigid(A,P,(*xy,z),yaw,.135)
    UsdPhysics.MassAPI(shell).CreateDiagonalInertiaAttr(Gf.Vec3f(.00006,.00006,.00002))
    metal=A.mat("OldBrass" if old else "SatinNickel",(.53,.35,.13) if old else (.65,.71,.73),.30,.82)
    pm=A.pmat("shell",.53,.43)
    slab(A,P+"/LowerShell",profile(),[],.002,.026,metal,pm)
    slab(A,P+"/UpperShell",profile(),[],.034,.044,metal,pm)
    core=A.prism(P+"/Bridge",(0,0,.030),.004,.008,metal,20)
    A.make_collider(core,pm,.00012)
    # Lead-in on the entering end, 1.3 mm radially over 2 mm axially.
    poly=profile()
    for i,(y0,y1,w0,w1) in enumerate(((-.0165,-.006,.0058,.0058),(-.006,.0115,.0085,.0085),(.0115,.0165,.0085,.0055))):
        band=[(-w0,y0),(w0,y0),(w1,y1),(-w1,y1)]
        h=A.hull(P+f"/Lead{i}",[(x*k,y*l,zz) for x,y in band for k,l,zz in [(.82,.91,0.),(1.,1.,.002)]],metal)
        A.make_collider(h,pm,.00012)
    holes=[circle(0,-.0113,.00315,8),circle(0,.0113,.00315,8)]
    slab(A,P+"/Crown",poly,holes,.044,LENGTH,metal,pm)
    plug=art+"/Plug"; key=PARTS[n+"_key"]
    kp=S.rigid(A,plug,(*xy,z+LENGTH),yaw,.024)
    UsdPhysics.MassAPI(kp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-5,2e-5,2e-5))
    cam=A.mat("CamSteel",(.14,.16,.17),.24,.82)
    if old:
        box(A,plug+"/Cam",(.005,0,-.030),(.014,.0048,.005),cam,pm)
    else:
        # Four convex sectors form a single notched disc. At home the disc is
        # below the stop in the existing relief and can turn freely with the bolt.
        PhysxSchema.PhysxRigidBodyAPI(kp).CreateEnableSpeculativeCCDAttr(True)
        angles=np.radians(np.linspace(14.-s["cam_index_deg"],346.-s["cam_index_deg"],41))
        rim=[(.0112*math.cos(a),.0112*math.sin(a)) for a in angles]
        for i in range(4):
            _prism_hull(A,plug+f"/Cam{i}",[(0.,0.)]+rim[10*i:10*i+11], -.029,-.027,cam,pm,.0001)
        # A saturated axial damper represents the final sliding fit.
        fit=UsdPhysics.Joint.Define(A.stage,NEW_FIT)
        fit.CreateBody1Rel().SetTargets([P])
        fit.CreateExcludeFromArticulationAttr(True)
        drive=UsdPhysics.DriveAPI.Apply(fit.GetPrim(),"transZ")
        drive.CreateTypeAttr("force"); drive.CreateStiffnessAttr(0.); drive.CreateDampingAttr(1e5)
        drive.CreateMaxForceAttr(float(s["insert_N"]+(.135+.024+.02)*9.81))
        drive.CreateTargetVelocityAttr(0.); fit.CreateJointEnabledAttr(False)
    A.prism(plug+"/Face",(0,0,.00018),.0056,.00036,metal,32)
    j=UsdPhysics.RevoluteJoint.Define(A.stage,art+"/Turn")
    j.CreateBody0Rel().SetTargets([P]); j.CreateBody1Rel().SetTargets([plug])
    j.CreateLocalPos0Attr(Gf.Vec3f(0,0,LENGTH)); j.CreateAxisAttr("Z")
    j.CreateLowerLimitAttr(-.5 if s["key_sign"]>0 else -92.)
    j.CreateUpperLimitAttr(92. if s["key_sign"]>0 else .5)
    d=UsdPhysics.DriveAPI.Apply(j.GetPrim(),"angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.); d.CreateDampingAttr(20.); d.CreateTargetVelocityAttr(0.)
    d.CreateMaxForceAttr(s["key_torque"])
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.)
    # The key transmits torque through the plug but can slide axially out under 3 N.
    # An external prismatic joint lets the bow separate without changing the plug articulation.
    kp=S.rigid(A,key,(*xy,z+LENGTH),yaw,.02)
    UsdPhysics.MassAPI(kp).CreateDiagonalInertiaAttr(Gf.Vec3f(2.e-5,2.e-5,2.e-5))
    box(A,key+"/Grip",(0,0,.003),(.0025,.014,.006),A.mat("KeyGold",(.83,.60,.21),.27,.78),A.pmat("key",.35,.30))
    slider=UsdPhysics.PrismaticJoint.Define(A.stage,art+"/Keyway")
    slider.CreateBody0Rel().SetTargets([plug]); slider.CreateBody1Rel().SetTargets([key])
    slider.CreateAxisAttr("Z"); slider.CreateLowerLimitAttr(0.); slider.CreateUpperLimitAttr(1.)
    slider.CreateExcludeFromArticulationAttr(True)
    drive=UsdPhysics.DriveAPI.Apply(slider.GetPrim(),"linear")
    drive.CreateStiffnessAttr(1000.); drive.CreateDampingAttr(20.); drive.CreateMaxForceAttr(3.); drive.CreateTargetPositionAttr(0.)
    # The bow's underside rests against the face; the blade in the keyway is implicit.
    from pxr import Sdf
    UsdPhysics.FilteredPairsAPI.Apply(kp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])
    if old:
        world_hold(A.stage,OLD_HOLD,P,(*xy,z),yaw_quat(yaw))
        fit=UsdPhysics.Joint.Define(A.stage,FIT)
        fit.CreateBody1Rel().SetTargets([P]); fit.CreateLocalPos0Attr(Gf.Vec3f(*map(float,(*xy,z))))
        fit.CreateExcludeFromArticulationAttr(True)
        lim=UsdPhysics.LimitAPI.Apply(fit.GetPrim(),"transZ")
        lim.CreateLowAttr(-.001); lim.CreateHighAttr(0.)
        fit.CreateBreakForceAttr(float(s["pull_N"])); fit.CreateBreakTorqueAttr(1.e4)
        fit.CreateJointEnabledAttr(False)
    return P

def build_scene(A,s,backdrop=True):
    pm=A.pmat("bench",.5,.45)
    oak=A.mat("TrestleAsh",(.59,.40,.22),.54)
    if backdrop:
        R="/World/Hall"
        A.box(R+"/Floor",(0,0,-.007),(8,6,.014),A.mat("Parquet",(.48,.30,.17),.56),.001)
        for i in range(21):
            A.box(R+f"/Board{i}",(-2.4+i*.22,0,.0001),(.0015,5,.0002),oak,.00002)
        paint=A.mat("HallPlaster",(.77,.81,.77),.8)
        for i,y in enumerate((-1.65,2.1)):
            A.box(R+f"/Wall{i}",(0,y,1.5),(8,.10,3),paint,.002)
            A.box(R+f"/Skirting{i}",(0,y+(.055 if i==0 else -.055),.08),(8,.025,.16),oak,.002)
        for i,x in enumerate((-.5,.4,1.3)):
            A.box(R+f"/Frame{i}",(x,-1.584,1.48),(.37,.024,.48),oak,.005)
            A.box(R+f"/Print{i}",(x,-1.566,1.48),(.325,.009,.436),A.mat(f"Print{i}",[(.30,.46,.46),(.75,.64,.43),(.43,.55,.42)][i],.8),.001)
    A.collider_box(ROOT+"/Ground",(0,0,-.025),(15,15,.05),pm)
    box(A,ROOT+"/Bench/Top",(.063,0,.78),(.72,.75,.04),oak,pm)
    A.box(ROOT+"/Bench/Riser",(0,0,.806),(.23,.23,.012),A.mat("Pad",(.10,.12,.13),.4,.6),.002)
    for i,x in enumerate((-.23,.355)):
        for j,y in enumerate((-.32,.32)):
            A.box(ROOT+f"/Bench/Leg{i}{j}",(x,y,.38),(.045,.045,.76),oak,.003)
    for i,y in enumerate((-.56,.58)):
        for j,x in enumerate((.65,1.08)):
            A.box(ROOT+f"/Stand/Leg{i}{j}",(x,y,.405),(.050,.06,.81),oak,.003)
        A.box(ROOT+f"/Stand/Rail{i}",(.865,y,.802),(.67,.075,.029),oak,.002)
    add_door(A,s); add_clamp_screw(A,s); add_screws(A,s); add_cover(A,s)
    add_indicator(A,s); add_bin(A,s)
    xy=s["tray"]["center_xy"]
    box(A,ROOT+"/Tray/Floor",(*xy,.806),(.093,.095,.012),A.mat("TrayTeal",(.12,.38,.39),.48),pm)
    for n in ("old","new"): add_cylinder(A,s,n)
    return {"station":S.add_station(A,s,floor_z=0.,cabinet=True)}

def add_lights(A,s):
    return S.add_rect_lights(A,[("Hall",(.35,0,2.6),(1.4,1.),1250.,4600.),
          ("Window",(.4,1.4,1.8),(1.2,.8),650.,5700.),("Fill",(1.3,-1.1,1.7),(.8,.7),420.,4600.)],
          (.45,0,.88),dome=(HDRI,320.,100.))

def name_of(p):
    if "/ClampIndicator/" in p: return "door"
    if "/ProofBox/Leaf" in p: return "strike_leaf"
    if "/Door/CamStop" in p: return "cam_stop"
    if "/Mech/new/Plug/Cam" in p: return "new_cam"
    if "/Mech/ClampScrew/Plug" in p: return "clamp_screw"
    if "/Mech/Screw" in p: return "screw"+p.split("/Mech/Screw")[1][0]
    for path,name in [("/Door/","door"),("/Tray/","tray"),("/Bench/","bench"),("/Bin/","bin")]:
        if path in p: return name
    return None

def CAMERAS(s):
    return {"overview":MAIN_CAM,"face":((.508,.025,1.09),(.495,.012,.878),38.),
            "strike":((.445,.030,.987),(.430,.013,.860),30.),
            "indicator":((.615,.010,1.085),(.580,.022,.905),34.),
            "edge":((.22,.16,.966),(.45,.015,.862),37.),
            "parts":((.56,-.03,1.19),(.321,.015,.83),23.)}

def pip_focus(env):
    if env.focus is not None: return env.focus
    return [*env.spec["case"]["center_xy"],env.spec["case"]["top_z"]]

def key_angle(env,n):
    st=_state(env)
    if n+"_art" not in st:
        from isaacsim.core.prims import SingleArticulation
        art=SingleArticulation(prim_path=MECH+"/"+n,name=n+"_plug")
        art.initialize()
        st[n+"_art"]=art
        st[n+"_dof"]=art.get_dof_index("Turn")
    return math.degrees(float(st[n+"_art"].get_joint_positions()[st[n+"_dof"]]))

def seat_measure(env):
    c=env.spec["case"]; s=env.part_state("new"); pos=s["pos"]; q=s["quat_wxyz"]
    lat=math.dist(pos[:2],c["center_xy"])*1000
    dz=(pos[2]+LENGTH-c["face_z"])*1000
    tilt=math.degrees(math.acos(np.clip(1-2*(q[1]**2+q[2]**2),-1.,1.)))
    yaw=abs((_yaw(q)-c["yaw_deg"]+180)%360-180)
    return lat, dz, tilt, yaw

def hold_here(env,path,n):
    s=env.part_state(n); q=s["quat_wxyz"]
    world_hold(env.stage,path,PARTS[n],s["pos"],Gf.Quatf(*map(float,q)))

def enabled(env,path,value):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).CreateJointEnabledAttr().Set(value)

def key_seats(env,n,st):
    """The key leaves its plug when it is drawn out by 8 mm. Put back upright on the plug, with the bow along the
    plug's slot (either way round), its blade enters the keyway again and turns the plug as before."""
    from robodiy_sim.env import quat_to_mat
    shell=env.part_state(n); key=env.part_state(n+"_key"); S_=quat_to_mat(shell["quat_wxyz"])
    # Projection onto the shell axis works even for a discarded cylinder on its side.
    x,y,z=S_.T@(np.array(key["pos"])-shell["pos"]); travel=float(z)-LENGTH
    joint=MECH+"/"+n+"/Keyway"; pairs=UsdPhysics.FilteredPairsAPI(env.stage.GetPrimAtPath(PARTS[n+"_key"])).GetFilteredPairsRel()
    if not st.get(n+"_slipped"):
        if travel>.008:
            enabled(env,joint,False); st[n+"_slipped"]=True; pairs.ClearTargets(True)
            env.event("key_slipped_out",cylinder=n)
        return
    R=S_.T@quat_to_mat(key["quat_wxyz"]); tilt=math.degrees(math.acos(np.clip(R[2,2],-1.,1.)))
    turn=math.degrees(math.atan2(R[1,0],R[0,0]))-key_angle(env,n)
    off=(turn+90.)%180.-90.; flipped=abs((turn-off+180.)%360.-180.)>90.
    if abs(travel)<=KEY_IN["height"] and math.hypot(x,y)<=KEY_IN["side"] and tilt<=KEY_IN["tilt_deg"] and abs(off)<=KEY_IN["turn_deg"]:
        UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(joint)).CreateLocalRot0Attr().Set(yaw_quat(180. if flipped else 0.))
        pairs.SetTargets([PARTS[n]]); enabled(env,joint,True); st[n+"_slipped"]=False
        env.event("key_back_in_plug",cylinder=n,side_mm=1000*math.hypot(x,y),turn_deg=off,tilt_deg=tilt)

def on_contact_wants(a,b):
    return any(k in ("old_key","new_key") for k in (a,b)) and any(k.startswith(("robot:","tool:")) for k in (a,b))

def on_contact(env,a,b,points):
    # The common hook sorts the labels and merges both jaws. Read the original
    # collider order and link paths to recover signed wrenches for each jaw.
    from pxr import PhysicsSchemaTools
    st=_state(env); tick=env.world.current_time_step_index
    if st.get("wrench_tick")==tick: return
    st["wrench_tick"]=tick
    headers,data,anchors=env.sim_if.get_full_contact_report()
    cache=st.setdefault("body_cache",{})
    acc=st.setdefault("key_impulses",{})
    for h in headers:
        if not h.num_contact_data: continue
        bodies=[]
        for cid in (h.collider0,h.collider1):
            if cid not in cache:
                path=str(PhysicsSchemaTools.intToSdfPath(cid))
                label=env.name_of(path)
                link=path.partition("/Franka/")[2].split("/")[0]
                cache[cid]=(label,(label,link))
            bodies.append(cache[cid])
        (p,link0),(q,link1)=bodies
        if not on_contact_wants(p,q): continue
        first=p.endswith("_key")
        key,link=(p,link1) if first else (q,link0)
        sign=1. if first else -1.
        center=np.array(env.part_state(key)["pos"])
        buf=acc.setdefault((key,link),np.zeros(6))
        for source,start,count,normal in ((data,h.contact_data_offset,h.num_contact_data,True),
                                          (anchors,h.friction_anchors_offset,h.num_friction_anchors_data,False)):
            for i in range(start,min(start+count,len(source))):
                point=source[i]; impulse=sign*np.array(tuple(point.impulse))
                if normal: buf[:3]+=impulse
                buf[3:]+=np.cross(np.array(tuple(point.position))-center,impulse)

def damage(env,st):
    from robodiy_sim.env import quat_to_mat
    loads={"old_key":[0.,0.],"new_key":[0.,0.],"cam":[0.]}
    for (key,link),w in st.pop("key_impulses",{}).items():
        if st.get(key[:-4]+"_slipped"): continue
        axis=quat_to_mat(env.part_state(key[:-4])["quat_wxyz"])[:,2]
        f,m=30*w[:3],30*w[3:]
        loads[key][0]+=float(np.linalg.norm(f-axis*np.dot(f,axis)))
        loads[key][1]+=float(np.dot(m,axis))
    contact=env.contact_tick.get("cam_stop|new_cam")
    if contact: loads["cam"][0]=max(0.,-contact["net"][2]/8.)
    for name,limits in (("old_key",(6.,.8)),("new_key",(6.,.8)),("cam",(25.,))):
        vals=list(map(abs,loads[name]))
        hist=st.setdefault(name+"_history",deque(maxlen=3)); hist.append(vals)
        if len(hist)<3 or st.get(name+"_broken"): continue
        med=list(map(float,np.median(hist,axis=0)))
        if any(x>limit for x,limit in zip(med,limits)):
            st[name+"_broken"]=True
            env.event(name+"_fractured",median=med)
            if name=="cam":
                for i in range(4):
                    prim=env.stage.GetPrimAtPath(MECH+f"/new/Plug/Cam{i}")
                    UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Set(False)
                    UsdGeom.Imageable(prim).MakeInvisible()
            else:
                n=name[:-4]; enabled(env,MECH+"/"+n+"/Keyway",False)
                st[n+"_slipped"]=True
                UsdPhysics.FilteredPairsAPI(env.stage.GetPrimAtPath(PARTS[name])).GetFilteredPairsRel().ClearTargets(True)
    return {name:{"loads":list(map(abs,vals)),"intact":not st.get(name+"_broken",False)}
            for name,vals in loads.items()}

def threaded_parts(env, st, sd, ca, seated, clear):
    # Both displacements follow actual head travel, including backlash and slip.
    # A released or stationary tool cannot accumulate screw travel.
    spread = abs(min(LOOSE_DEG,max(0.,sd[0])) - min(LOOSE_DEG,max(0.,sd[1])))
    if seated and st.get("old_free") and ca >= LOOSE_DEG:
        st["shoe_engaged"] = True
    elif clear:
        st["shoe_engaged"] = False
    compression = max(0., env.spec["shoe_pickup_deg"] - ca) if st.get("shoe_engaged") else 0.
    rise = compression * env.spec["shoe_gain"]
    report = {}
    for name, value, limit in (("keeper",spread,KEEPER_SPREAD),("shoe",compression,SHOE_STRIP),("shoe_spring",rise,SHOE_YIELD)):
        history = st.setdefault(name+"_travel", deque(maxlen=3))
        history.append(float(value))
        if len(history)==3 and sorted(history)[1]>limit and not st.get(name+"_broken"):
            st[name+"_broken"] = True
            env.event(name+"_fractured", travel_deg=sorted(history)[1])
        report[name] = {"loads":[float(value)], "intact":not st.get(name+"_broken",False)}
    # A stripped shoe loses its spring preload; the pointer falls back to zero.
    if st.get("shoe_spring_broken"):
        st["shoe_broken"] = True
        report["shoe"]["intact"] = False
    pointer = env.spec["shoe_tare_deg"] + (0. if st.get("shoe_broken") else round(rise,2))
    if pointer != st.get("pointer"):
        UsdGeom.XformCommonAPI(env.stage.GetPrimAtPath(DIAL+"/Pointer")).SetRotate(Gf.Vec3f(0,0,pointer))
        st["pointer"] = pointer
    # The spring shoe loads the spindle as it compresses. Retain the old running
    # resistance during disassembly and remove the preload when it strips.
    extra = round(min(rise, SHOE_YIELD)*.0045, 2) if not st.get("shoe_broken") else 0.
    if extra != st.get("shoe_drag",0.):
        drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(VMECH+"/Thread"),"angular")
        drive.GetMaxForceAttr().Set(env.spec["pocket"]["thread_friction_torque_Nm"] + extra)
        st["shoe_drag"] = extra
    return rise, report


def strike_load(env, st):
    pair = env.contact_tick.get("bolt|strike_leaf")
    load = round(math.hypot(*pair["net"])/8.,3) if pair else 0.
    history = st.setdefault("leaf_history", deque(maxlen=3))
    history.append(load)
    filtered = sorted(history)[1] if len(history)==3 else 0.
    if filtered>LEAF_YIELD_N and not st.get("leaf_broken"):
        st["leaf_broken"] = True
        leaf=env.stage.GetPrimAtPath(STRIKE+"/Leaf")
        UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(STRIKE+"/LeafCol")).GetCollisionEnabledAttr().Set(False)
        UsdGeom.Imageable(leaf).MakeInvisible()
        env.event("strike_leaf_bent",median_N=filtered)
    # The magnifying lever moves its index 0.8 mm per newton of reed load.
    reading = LEAF_YIELD_N if st.get("leaf_broken") else min(filtered,LEAF_YIELD_N)
    displacement = round(.0008*reading,6)
    if displacement!=st.get("leaf_flag",0.):
        flag=UsdGeom.XformCommonAPI(env.stage.GetPrimAtPath(STRIKE+"/Flag"))
        flag.SetTranslate(Gf.Vec3d(-.0675,displacement,.0104))
        st["leaf_flag"]=displacement
    # Reflect the bolt reaction at the plug through its 21 mm / quarter-turn drive.
    drag=round(.021/(math.pi/2)*filtered,3) if st.get("new_held") and not st.get("leaf_broken") else 0.
    if drag!=st.get("leaf_drag",0.):
        drive=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"/new/Turn"),"angular")
        drive.GetMaxForceAttr().Set(env.spec["key_torque"]+drag)
        st["leaf_drag"]=drag
    return {"loads":[load],"intact":not st.get("leaf_broken",False)}


def extra_state(env):
    st=_state(env); c=env.spec["case"]; sd=screw_angles(env); ca=clamp_angle(env)
    old=key_angle(env,"old"); new=key_angle(env,"new")
    lat,dz,tilt,yaw=seat_measure(env)
    seated=lat<=.75 and abs(dz)<=.65 and tilt<1.5 and yaw<3.
    rise, thread_report = threaded_parts(env, st, sd, ca, seated, lat>4. or dz>3.)
    if st["clamp"] and (min(sd)>=LOOSE_DEG or st.get("keeper_broken")):
        enabled(env,st["clamp_path"],False)
        st["clamp"]=False; st["released_once"]=True
        env.event("rose_released",turns_deg=sd)
    elif not st["clamp"] and not st.get("keeper_broken") and max(sd)<=TIGHT_DEG and cover_seated(env)[0]:
        st["n_clamp"]+=1; st["clamp_path"]=CLAMP+str(st["n_clamp"])
        hold_here(env,st["clamp_path"],"cover"); st["clamp"]=True
        env.event("rose_secured",turns_deg=sd)
    aligned=old*env.spec["key_sign"]>=84.
    if not st.get("old_free") and ca>=720 and aligned:
        enabled(env,FIT,True); enabled(env,OLD_HOLD,False); st["old_free"]=True
        env.event("cylinder_clamp_released",key_deg=old,clamp_deg=ca)
    elif st.get("old_free") and (not aligned or ca<=30.) and math.dist(env.part_state("old")["pos"],[*c["center_xy"],c["face_z"]-LENGTH])<.0005:
        enabled(env,OLD_HOLD,True); st["old_free"]=False
    fit_active=lat<2. and -.7<=dz<env.spec["cam_stop_m"]*1000.-1.5 and not st.get("new_held")
    if fit_active!=st.get("fit_active",False):
        enabled(env,NEW_FIT,fit_active); st["fit_active"]=fit_active
    if seated and st.get("old_free") and not st.get("new_held") and not st.get("shoe_broken") and rise>=SHOE_SNUG:
        path=NEW_HOLD+str(st.get("new_count",0))
        hold_here(env,path,"new"); st.update(new_held=True,new_path=path,new_count=st.get("new_count",0)+1)
        env.event("replacement_secured",clamp_deg=ca)
    elif st.get("new_held") and (rise<SHOE_SNUG or st.get("shoe_broken")):
        enabled(env,st["new_path"],False); st["new_held"]=False
    for n in ("old","new"):
        if not st.get(n+"_key_broken"): key_seats(env,n,st)
    brittle=damage(env,st)
    brittle.update(thread_report)
    brittle["leaf"]=strike_load(env,st)
    # A newly installed tailpiece can take up the retracted follower only
    # within free travel. Clamping a preturned plug cannot preload the reed.
    throw_fraction=float(np.clip(new*env.spec["key_sign"]/90,0.,1.))
    if not st.get("new_held"):
        st["bolt_coupled"]=False
    elif 21.*throw_fraction<=18.:
        st["bolt_coupled"]=True
    fraction=throw_fraction if st.get("bolt_coupled") else 0.
    target=round(-.021*float(fraction),5)
    if st.get("bolt_cmd")!=target:
        drive=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"/Edge/Slide"),"linear")
        drive.GetTargetPositionAttr().Set(target); st["bolt_cmd"]=target
    bp=env.part_state("bolt")["pos"]; local=_rot(-c["yaw_deg"])@(np.array(bp[:2])-c["center_xy"])
    return {"fragile":brittle,"rose_clamp":st["clamp"],"rose_released":st["released_once"],"screw_deg":sd,
            "old_free":bool(st.get("old_free")),"new_clamped":bool(st.get("new_held")),
            "old_key_deg":old,"new_key_deg":new,"clamp_deg":ca,"bolt_mm":1000*(-.037-local[0]),
            "new_seat_mm_deg":[lat,dz,tilt,yaw],"new_key_slipped":bool(st.get("new_slipped")),
            "wrist_N":round(float(np.linalg.norm(env.wrist_wrench()[0])),3)}

def privileged_observation(env):
    st=_state(env); s=env.spec; c=s["case"]; pocket=s["pocket"]
    objects={}
    for n in PARTS:
        o=env.part_state(n)
        objects[n]={"pos":np.round(o["pos"],6).tolist(),"quat_wxyz":np.round(o["quat_wxyz"],7).tolist()}
    for n in ("old","new"):
        objects[n].update(size_m=[.017,.033,LENGTH],origin="bottom centre",bores_y_m=[-.0113,.0113],bore_diameter_m=.0063)
        objects[n+"_key"]["turned_deg"]=round(key_angle(env,n),2)
    heads=[]
    for i,h in enumerate(st["heads"]):
        pos,q=h.get_world_pose()
        heads.append({"head_top_center_xyz":np.round(pos,6).tolist(),"slot_yaw_deg":_yaw(q),"turned_deg":round(st["acc"][i],2),"slot_width_m":SLOT_W,"slot_depth_m":SLOT_D,"note":"the slot runs along slot_yaw_deg + 90 deg"})
    pos,q=st["hex"].get_world_pose()
    fx={"screws":heads,"clamp_screw":{"pocket_axis_xy":pocket["axis_xy"],"pocket_rim_z":pocket["rim_z"],
        "head_top_center_xyz":np.round(pos,6).tolist(),"hex_yaw_deg":_yaw(q),"turned_deg":round(st["vacc"],2),
        "across_flats_m":.013,"pocket_diameter_m":.028},"case":c,"scrap_bin":s["bin"],"parts_tray":s["tray"],
        "bench_top_z":BENCH_Z,"profile_clearance_m":.0004,"bore_floor_z":c["face_z"]-LENGTH,
        "tool_station_center_xy":s["station"]["center_xy"]}
    # Survey the visible geometry, just like the bolt or screw head. Both
    # endpoints are stationary until the seated spare actually loads the shoe.
    xf = UsdGeom.XformCache()
    fx["indicator"] = {name: list(xf.GetLocalToWorldTransform(env.stage.GetPrimAtPath(path)).ExtractTranslation())
                       for name,path in (("pivot_xyz",DIAL+"/Pointer"),("tip_xyz",DIAL+"/Pointer/Tip"))}
    fx["strike_index_xyz"]=list(xf.GetLocalToWorldTransform(env.stage.GetPrimAtPath(STRIKE+"/Flag")).ExtractTranslation())
    return {"objects":objects,"fixtures":fx}
