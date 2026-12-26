"""Scene module of the RoboDIY Exam task change-the-milling-collet (long-running, hard): lock the spindle of a small milling
machine, undo its round collet nut, pull the stub of the broken cutter and the old collet, fish a chip out of the bore, seat a
new collet on the spindle's key, set a new cutter at its height, tighten the nut and unlock the spindle.

Coordinates: metres, Z up, robot base on the bench (top z = 0.80). The spindle stands nose up in a bench fixture; Z_FACE is the
height of its face. Everything a part can touch is a real PhysX collider; the bay round the bench is visual only.
Declared mechanisms (runtime switches are logged as events):
  * spindle: a link of a fixed-base articulation, revolute about its axis with a light bearing drag; the lock turns the drag into a
    stiff hold at the present angle;
  * nut thread: an invisible, collision-free thread link of the same articulation (revolute on the spindle, Coulomb friction torque:
    the hidden break-away torque at the seat, a smaller running torque above it, a one-sided stop at the seat). The nut, a free
    rigid body, is held to it by a fixed joint while it is on the thread: switched off 1.5 turns above the seat, made again when the
    nut lies on the spindle's face, anywhere inside the guard ring, and is turned clockwise; over the next 60 deg the thread draws it
    to the middle and down. No other axial travel is modelled;
  * lock button: a spring slide; pushed to its click point it toggles the lock (and stays a little lower while the lock is in);
  * holds: the stub in the old collet, the old collet in the spindle, the new collet in the last 12 mm above its seat and the new
    cutter in the collet's bore are each held by dry friction along the spindle's axis: a joint world -> part that is free in every
    direction but z, with a stiff spring drive whose force is capped at the friction force and whose anchor follows when it slips.
    The cutter's anchor also moves with the collet that holds it.
"""
import math

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "change-the-milling-collet"
TITLE = "Milling spindle: broken cutter, collet and new cutter at a set height"
GOAL = ("Change the collet and the broken cutter of the milling spindle: lock the spindle, undo the collet nut, put the stub of the "
        "broken cutter, the old collet and the steel chip under it into the scrap bin, seat the new collet on the spindle's key, set "
        "the new cutter 25 mm above the collet's face, tighten the nut again and unlock the spindle.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = ("Tool change and 3D print = assumed black-box service · spindle lock, button and nut thread = declared joints · stub, collets and "
          "cutter = declared dry-friction holds along the spindle's axis (hidden forces)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 6 prints). Hidden: the click force, the nut's break-away torque, the pull-out and press forces."
BENCH_Z = BT = 0.80
Z_FACE = BENCH_Z + 0.085                      # the spindle's face

Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.22, -0.62, 1.50), (0.44, 0.01, 0.88), 27.0)
PIP_OFF = (0.095, -0.115, 0.205)
PIP_FOCAL = 42.0
PARTS = {"nut": ROOT + "/Nut", "stub": ROOT + "/Stub", "old_collet": ROOT + "/OldCollet", "chip": ROOT + "/Chip",
         "new_collet": ROOT + "/NewCollet", "new_cutter": ROOT + "/NewCutter"}
SEALABLE = {k: False for k in PARTS}          # rings, small ends and a chip: no flat patch for a cup
ART = ROOT + "/Mech/Spindle"
SPINDLE, THREAD = ART + "/Body", ART + "/ThreadLink"
BUTTON = ROOT + "/Mech/Button/Cap"
DECLARED_JOINTS = [ROOT + "/Mech/Spindle", ROOT + "/Mech/Button", ROOT + "/Mech/NutCoupling", ROOT + "/Mech/Hold"]
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True                          # sleeves of convex sectors give many shape pairs per step
FRICTION_ANCHORS = True                       # a press or a pull through a bore acts by friction too
IK_SMOOTH = True
PHYS_DT = 1.0 / 240.0

# ---- spindle, its key, the guard ring round its nose, the lock button's hole
BORE_R, LEAD_R, LEAD_D, MOUTH_CH, BORE_D = 0.0102, 0.0105, 0.009, 0.001, 0.045     # collet seat: a ledge 45 mm below the face
NOSE_R, DECK_R, GUARD_RI, GUARD_RO, GUARD_H = 0.0185, 0.0190, 0.0200, 0.0245, 0.030
KEY_W, KEY_R, KEY_D0, KEY_D1 = 0.0030, 0.0086, 0.010, 0.022                          # width, reach, depth of its top and bottom
HOLE_R, HOLE_D, HOLE_LOCAL = 0.0045, 0.035, (0.062, 0.0)
CLICK_D, LATCH_D, BTN_TRAVEL = 0.0020, 0.0012, 0.0040       # push to the click (from rest), how much lower a locked button rests
FIX_X, FIX_Y = 0.090, 0.110                                                           # fixture block
# ---- collet nut
NUT_R, NUT_RI, NUT_H, NUT_GAP = 0.0170, 0.0085, 0.012, 0.0001
SLOT_R0, SLOT_R1, SLOT_W, SLOT_D = 0.0100, 0.0150, 0.0044, 0.004
RELEASE_DEG, TIGHT_DEG, RUN_NM = 540.0, 20.0, 0.30
CATCH_H, CATCH_R, CATCH_TILT, DRAW_DEG = 0.0010, 0.0035, 3.0, 60.0   # the thread takes a nut that lies on the face: the guard ring leaves it 3 mm
                                              # of play, and a collet that leans in its bore lifts it a few tenths; drawn to its place within 60 deg
# ---- collets (depths from the top face): counterbore, bore with a groove, slit for the key; the old one is a shorter pattern
C_R, CB_R, CB_D, C_BORE_R, GR_R, GR_D0, GR_D1, SLIT_HALF_DEG, SLIT_R = 0.0100, 0.0082, 0.005, 0.00410, 0.0057, 0.009, 0.012, 13.0, 0.0080
L_OLD, L_NEW = 0.0425, 0.0450
# ---- cutters, the stub, the chip
CUT_L, SHANK_R, HEAD_R, HEAD_L, CUT_OUT = 0.060, 0.0040, 0.0060, 0.011, 0.025
STUB_L = 0.025
CHIP = (0.009, 0.003, 0.002)
RACK_H, RACK_PITCH, RACK_HOLE_R, RACK_HOLE_D = 0.040, 0.042, 0.0043, 0.032
HOLD_K, HOLD_C = 1.0e6, 500.0                 # the friction holds' spring: slips after 0.03 mm


def make_spec(seed, variant=None):
    """The scene of a seed. Hidden: the button's click force, the nut's break-away torque and every holding force."""
    rng = np.random.default_rng(51000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: float(rng.uniform(a, b))   # noqa: E731
    c = [0.50 + j(0.012), 0.02 + j(0.012)]; yaw = j(10.0)
    rack = [0.545 + j(0.008), -0.245 + j(0.008)]
    ca, sa = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    hole = [c[0] + ca * HOLE_LOCAL[0] - sa * HOLE_LOCAL[1], c[1] + sa * HOLE_LOCAL[0] + ca * HOLE_LOCAL[1]]
    slots = [[rack[0] + sx * RACK_PITCH / 2, rack[1] + sy * RACK_PITCH / 2] for sx in (-1, 1) for sy in (-1, 1)]
    ch_r, ch_a = u(0.0, 0.0015), u(0.0, 2 * math.pi)
    return {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        "clear_top_z": Z_FACE + GUARD_H + 0.02,
        "spindle": {"axis_xy": c, "fixture_yaw_deg": yaw, "face_z": Z_FACE, "ledge_z": Z_FACE - BORE_D, "key_yaw_deg": u(-180.0, 180.0),
                    "guard_top_z": Z_FACE + GUARD_H, "drag_Nm": 0.04},
        "lock": {"hole_xy": hole, "hole_top_z": Z_FACE, "button_top_z": Z_FACE - HOLE_D, "click_N": u(8.0, 16.0)},
        "nut": {"start_yaw_deg": j(45.0), "break_Nm": u(1.2, 2.2), "run_Nm": RUN_NM, "release_deg": RELEASE_DEG, "mass": 0.064, "mu": 0.40},
        "stub": {"length": STUB_L, "hold_N": u(10.0, 20.0), "mass": 0.016},
        "old_collet": {"length": L_OLD, "hold_N": u(20.0, 35.0), "mass": 0.080},
        "chip": {"size": list(CHIP), "offset_xy": [ch_r * math.cos(ch_a), ch_r * math.sin(ch_a)], "yaw_deg": u(-90.0, 90.0), "mass": 0.003},
        "tray": {"center_xy": [0.395 + j(0.010), -0.170 + j(0.010)], "top_z": BENCH_Z + 0.012},
        "new_collet": {"length": L_NEW, "slit_yaw_deg": u(-180.0, 180.0), "press_N": u(15.0, 30.0), "mass": 0.085},
        "rack": {"center_xy": rack, "top_z": BENCH_Z + RACK_H, "slots_xy": slots, "target": int(rng.integers(0, 4))},
        "new_cutter": {"length": CUT_L, "yaw_deg": u(-180.0, 180.0), "hold_N": u(3.0, 6.0), "mass": 0.054, "stick_out": CUT_OUT},
        "mat": {"center_xy": [0.60, 0.25], "size": [0.14, 0.12], "top_z": BENCH_Z + 0.002},
        "bin": {"center_xy": [0.36 + j(0.01), 0.26 + j(0.01)], "inner": [0.12, 0.09], "wall_h": 0.045, "floor_z": BENCH_Z + 0.004},
        "station": {"center_xy": [-0.05, -0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "limits": {"button_N": 60.0, "press_N": 120.0, "flutes_N": 5.0},
        "hidden": ["lock.click_N", "nut.break_Nm", "stub.hold_N", "old_collet.hold_N", "new_collet.press_N", "new_cutter.hold_N"],
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z, BENCH_Z + 0.70]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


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



def _sector_hull(A, path, a0, a1, prof, mat=None):
    """Convex annulus sector between the angles a0..a1 (deg); prof = [(r_in, r_out, z), ...]; its inner flat is tangent to r_in."""
    half = math.radians((a1 - a0) / 2)
    pts = [[r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z] for a in (a0, a1)
           for ri, ro, z in prof for r in (ri / math.cos(half), ro)]
    return _fine_hull(A, path, pts, mat)


def _xform_link(A, path, pos, yaw, mass, inertia):
    p = S.rigid(A, path, pos, yaw, mass)
    UsdPhysics.MassAPI(p).CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    PhysxSchema.PhysxRigidBodyAPI(p).CreateEnableSpeculativeCCDAttr(True)
    return p


def _qz(deg):
    return Gf.Quatf(math.cos(math.radians(deg) / 2), 0.0, 0.0, math.sin(math.radians(deg) / 2))


def _revolute(A, path, b0, b1, pos0, yaw0, cap, damping, lo=None, hi=None):
    """Articulation joint about z with a velocity-0 drive capped at `cap` (N m): dry friction."""
    jt = UsdPhysics.RevoluteJoint.Define(A.stage, path)
    jt.CreateBody0Rel().SetTargets([b0]); jt.CreateBody1Rel().SetTargets([b1]); jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, pos0))); jt.CreateLocalRot0Attr().Set(_qz(yaw0))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    if lo is not None:
        jt.CreateLowerLimitAttr(float(lo)); jt.CreateUpperLimitAttr(float(hi))
    d = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(float(damping)); d.CreateMaxForceAttr(float(cap))
    d.CreateTargetVelocityAttr(0.0); d.CreateTargetPositionAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    return jt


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



def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.32, .33, .36), stripe=(.85, .45, .05), cabinet=True)
    info["fixture"] = add_fixture(A, spec)
    info["spindle"] = add_spindle(A, spec)
    info["button"] = add_button(A, spec)
    info["nut"] = add_nut(A, spec)
    info["worn"] = add_worn(A, spec)
    info["new"] = add_new(A, spec)
    info["bin"] = add_bin(A, spec)
    m = spec["mat"]
    A.box(ROOT + "/Mat/Pad", (*m["center_xy"], BENCH_Z + 0.001), (*m["size"], 0.002), A.mat("MatGreen", (.10, .32, .20), .85), .0005)
    A.collider_box(ROOT + "/Mat/PadCol", (*m["center_xy"], BENCH_Z + 0.001), (*m["size"], 0.002), A.pmat("mat", .7, .6))
    return info


def add_bench(A, spec):
    """Steel bench with a plated top on square legs; the robot stands on a riser plate."""
    P = ROOT + "/Bench"; top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85); frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    c, sz = ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04)
    A.box(P + "/Top", c, sz, top, .003, .5); A.collider_box(P + "/TopCol", c, sz, A.pmat("bench", .5, .45))
    for i, x in enumerate((x0 + 0.04, x1 - 0.04)):
        for k, y in enumerate((y0 + 0.04, y1 - 0.04)):
            A.box(P + f"/Leg{i}{k}", (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, .003)
    A.box(P + "/Shelf", (c[0], c[1], 0.16), (sz[0] - 0.06, sz[1] - 0.06, 0.02), frame, .002)
    A.box(P + "/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)


# ------------------------------------------------------------------------------------------------ fixture, spindle, button
def add_fixture(A, spec):
    """Static: the block that holds the spindle upright, the guard ring round its nose, the boss with the lock button's hole."""
    s = spec["spindle"]; cx, cy = s["axis_xy"]; P = ROOT + "/Fixture"
    paint = A.mat("MachineGreyBlue", (.24, .33, .40), .45, .3); mach = A.mat("Machined", (.66, .68, .70), .22, 1.); guard = A.mat("GuardYellow", (.86, .60, .05), .45, .1)
    dark = A.mat("HoleDark", (.05, .05, .06), .7, .2); pm = A.pmat("cast_iron", .35, .30)
    A.xform(P, (cx, cy, 0.0), s["fixture_yaw_deg"])
    z0, zd, zb = BENCH_Z, Z_FACE - 0.002, Z_FACE - BORE_D - 0.012              # the deck is 2 mm below the spindle's face
    X, Y, q = FIX_X / 2, FIX_Y / 2, 0.026
    A.box(P + "/Base", (0, 0, (z0 + zb) / 2), (2 * X, 2 * Y, zb - z0), paint, .001)
    A.collider_box(P + "/BaseCol", (0, 0, (z0 + zb) / 2), (2 * X, 2 * Y, zb - z0), pm)
    for nm, c, sz in (("W", (-(X + q) / 2, 0), (X - q, 2 * Y)), ("E", ((X + q) / 2, 0), (X - q, 2 * Y)),
                      ("S", (0, -(Y + q) / 2), (2 * q, Y - q)), ("N", (0, (Y + q) / 2), (2 * q, Y - q))):
        A.box(P + "/Wall" + nm, (c[0], c[1], (zb + zd) / 2), (*sz, zd - zb), paint, .0005)
        A.collider_box(P + f"/Wall{nm}Col", (c[0], c[1], (zb + zd) / 2), (*sz, zd - zb), pm)
    S.ring_colliders(A, P + "/Sleeve", (0, 0), DECK_R, q * 1.40, zb, zd - 0.0002, pm, n=36, visual_mat=mach)
    S.ring_colliders(A, P + "/Guard/Wall", (0, 0), GUARD_RI, GUARD_RO, zd - 0.0002, Z_FACE + GUARD_H - 0.002, pm, n=36, visual_mat=guard)
    S.cone_ring_colliders(A, P + "/Guard/Mouth", (0, 0), GUARD_RI, GUARD_RI + 0.002, GUARD_RO, Z_FACE + GUARD_H - 0.002, Z_FACE + GUARD_H, pm, n=36, visual_mat=guard)
    hx, hy = HOLE_LOCAL; zh = Z_FACE - HOLE_D - 0.014
    A.xform(P + "/Lock", (hx, hy, 0.0))
    A.prism(P + "/Lock/Foot", (0, 0, (z0 + zh) / 2), 0.0165, zh - z0, paint, 32)
    A.collider_box(P + "/Lock/FootCol", (0, 0, (z0 + zh) / 2), (0.024, 0.024, zh - z0), pm)
    S.ring_colliders(A, P + "/Lock/Hole", (0, 0), HOLE_R, 0.0165, zh, Z_FACE, pm, n=24, visual_mat=mach)
    A.prism(P + "/Lock/Bottom", (0, 0, zh + 0.0003), HOLE_R, 0.0006, dark, 24)
    A.box(P + "/Lock/Tag", (-0.0245, 0.0, Z_FACE - 0.0015), (0.010, 0.022, 0.002), A.mat("TagRed", (.75, .10, .06), .5), .0003)
    return {"fixture": P}


def add_spindle(A, spec):
    """The spindle (articulation link, origin on its face, local +x toward its key): bore with a lead-in, ledge, key."""
    s = spec["spindle"]; cx, cy = s["axis_xy"]; ky = s["key_yaw_deg"]
    steel = A.mat("SpindleSteel", (.60, .62, .65), .2, 1.); dark = A.mat("LedgeSteel", (.34, .35, .37), .4, .8); red = A.mat("KeyMark", (.80, .08, .05), .5)
    pm = A.pmat("spindle_oiled", .15, .12)
    zb = Z_FACE - BORE_D - 0.008
    base = _fixed_base_articulation(A, ART, (cx, cy, zb - 0.002))
    _xform_link(A, SPINDLE, (cx, cy, Z_FACE), ky, 0.8, (4e-4, 4e-4, 2e-4))
    B = SPINDLE + "/Col"
    fl = A.hull(B + "/Ledge", [[x, y, z] for x, y in _poly(NOSE_R, 36) for z in (-BORE_D - 0.008, -BORE_D)], dark); A.make_collider(fl, pm, .0003)
    _tight(S.ring_colliders(A, B + "/Low", (0, 0), BORE_R, NOSE_R, -BORE_D, -LEAD_D, pm, n=36, visual_mat=steel))
    _tight(S.ring_colliders(A, B + "/Lead", (0, 0), LEAD_R, NOSE_R, -LEAD_D, -MOUTH_CH, pm, n=36, visual_mat=steel))
    _tight(S.cone_ring_colliders(A, B + "/Mouth", (0, 0), LEAD_R, LEAD_R + MOUTH_CH, NOSE_R, -MOUTH_CH, 0.0, pm, n=36, visual_mat=steel))
    w, r0, r1 = KEY_W / 2, KEY_R, BORE_R + 0.001                         # the key, its top a 2 mm wedge that finds the slit
    k = _fine_hull(A, B + "/Key", [[r, y, z] for r in (r0, r1) for y, z in ((-w, -KEY_D1), (w, -KEY_D1), (-w, -KEY_D0 - 0.002), (w, -KEY_D0 - 0.002), (-0.0005, -KEY_D0), (0.0005, -KEY_D0))], red)
    A.make_collider(k, pm, .0001)
    A.box(SPINDLE + "/Mark", (0.0150, 0, 0.00005), (0.005, 0.0012, 0.0001), red, .00002)          # on the face: which way the key faces
    _revolute(A, ART + "/Spin", base, SPINDLE, (0, 0, Z_FACE - zb + 0.002), ky, s["drag_Nm"], 5.0)
    return {"spindle": SPINDLE}


def add_button(A, spec):
    """Lock button at the bottom of its hole: a cap on a spring slide (0 to -4 mm); its click point is at 2 mm."""
    k = spec["lock"]; hx, hy = k["hole_xy"]; h = 0.006; zt = k["button_top_z"]
    UsdGeom.Xform.Define(A.stage, ROOT + "/Mech/Button")
    p = _xform_link(A, BUTTON, (hx, hy, zt), 0.0, 0.02, (1e-6, 1e-6, 1e-6))
    c = A.hull(BUTTON + "/Body", [[x, y, z] for x, y in _poly(HOLE_R - 0.0004, 20) for z in (-h, 0.0)], A.mat("ButtonRed", (.85, .08, .05), .4))
    A.make_collider(c, A.pmat("button", .4, .35), .0003)
    UsdPhysics.FilteredPairsAPI.Apply(p).CreateFilteredPairsRel().SetTargets([Sdf.Path(ROOT + "/Fixture/Lock")])          # it slides in its own seat
    jt = UsdPhysics.Joint.Define(A.stage, ROOT + "/Mech/Button/Slide"); jp = jt.GetPrim()
    jt.CreateBody1Rel().SetTargets([BUTTON])
    for ax in ("transX", "transY", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(jp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)                              # locked
    la = UsdPhysics.LimitAPI.Apply(jp, "transZ"); la.CreateLowAttr(-BTN_TRAVEL); la.CreateHighAttr(0.0)
    d = UsdPhysics.DriveAPI.Apply(jp, "transZ"); d.CreateTypeAttr("force"); d.CreateStiffnessAttr(k["click_N"] / CLICK_D); d.CreateDampingAttr(20.0); d.CreateTargetPositionAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(jp)
    jt.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(zt))); jt.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    jt.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0)); jt.CreateJointEnabledAttr(True)
    return {"button": BUTTON}


# ------------------------------------------------------------------------------------------------ parts
def _coupling(stage, path, pos0, q0):
    """Fixed joint thread link -> nut (not a member of the articulation)."""
    cj = UsdPhysics.FixedJoint.Define(stage, path)
    cj.CreateBody0Rel().SetTargets([THREAD]); cj.CreateBody1Rel().SetTargets([PARTS["nut"]])
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, pos0))); cj.CreateLocalRot0Attr().Set(q0)
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    cj.CreateCollisionEnabledAttr(False); cj.CreateExcludeFromArticulationAttr(True); cj.CreateJointEnabledAttr(True)
    return path


def add_nut(A, spec):
    """Round collet nut (origin at its underside): 34 mm across, a 17 mm hole, four closed radial slots in its top face."""
    n = spec["nut"]; s = spec["spindle"]; cx, cy = s["axis_xy"]; y0 = n["start_yaw_deg"]
    _xform_link(A, THREAD, (cx, cy, Z_FACE), y0, 0.02, (1e-5, 1e-5, 1e-5))
    _revolute(A, ART + "/Thread", SPINDLE, THREAD, (0, 0, 0), y0 - s["key_yaw_deg"], n["break_Nm"], 20.0, -0.3, 7200.0)
    P = PARTS["nut"]; mat = A.mat("NutSteel", (.46, .47, .50), .30, .9); pm = A.pmat("nut_steel", n["mu"], n["mu"] - .05)
    _xform_link(A, P, (cx, cy, Z_FACE + NUT_GAP), y0, n["mass"], (2e-5, 2e-5, 2e-5))
    zs = NUT_H - SLOT_D; N = 24
    for k in range(N):
        a0, a1 = 360.0 * k / N, 360.0 * (k + 1) / N
        for nm, ri, ro, z0, z1 in (("Low", NUT_RI, NUT_R, 0.0, zs), ("In", NUT_RI, SLOT_R0, zs, NUT_H), ("Out", SLOT_R1, NUT_R, zs, NUT_H)):
            A.make_collider(_sector_hull(A, P + f"/Col/{nm}{k:02d}", a0, a1, [(ri, ro, z0), (ri, ro, z1)], mat), pm, .0002)
    e0, e1 = (math.degrees(math.asin(SLOT_W / 2 / r)) for r in (SLOT_R0, SLOT_R1))
    for q in range(4):                                            # the lands between the slots (the slots have parallel sides)
        for m, (i0, o0, i1, o1) in enumerate(((e0, e1, 30, 30), (30, 30, 60, 60), (60, 60, 90 - e0, 90 - e1))):
            pts = [[r * math.cos(math.radians(90 * q + a)), r * math.sin(math.radians(90 * q + a)), z] for r, a in ((SLOT_R0, i0), (SLOT_R1, o0), (SLOT_R0, i1), (SLOT_R1, o1)) for z in (zs, NUT_H)]
            A.make_collider(_fine_hull(A, P + f"/Col/Land{q}{m}", pts, mat), pm, .0002)
    UsdGeom.Scope.Define(A.stage, ROOT + "/Mech/NutCoupling")
    _coupling(A.stage, ROOT + "/Mech/NutCoupling/C0", (0, 0, NUT_GAP), Gf.Quatf(1, 0, 0, 0))
    return {"nut": P, "thread": ART + "/Thread"}


def _collet(A, path, xyz, yaw, L, mass, mat, slit_mat, pm):
    """Collet (origin at the centre of its lower end, slit toward local +x), one rigid body of convex sectors."""
    _xform_link(A, path, xyz, yaw, mass, (2.5e-5, 2.5e-5, 1e-5))
    secs = [("Rim", [(CB_R, C_R, 0.0), (CB_R, C_R, -CB_D)]), ("Lip", [(C_BORE_R + 0.0008, C_R, -CB_D), (C_BORE_R, C_R, -CB_D - 0.0010), (C_BORE_R, C_R, -GR_D0)]),
            ("Groove", [(GR_R, C_R, -GR_D0), (GR_R, C_R, -GR_D1)]), ("Tail", [(C_BORE_R, C_R, -GR_D1), (C_BORE_R, C_R, -L + 0.0015), (C_BORE_R, C_R - 0.0010, -L)])]
    n = 22; h = SLIT_HALF_DEG; st = (360.0 - 2 * h) / n
    for nm, prof in secs:
        if nm == "Lip":                                                     # the mouth cone and the bore are not one convex piece
            pieces = [("LipCone", prof[:2]), ("Lip", prof[1:])]
        else:
            pieces = [(nm, prof)]
        for pn, pr in pieces:
            pr = [(ri, ro, z + L) for ri, ro, z in pr]
            for k in range(n):
                A.make_collider(_sector_hull(A, path + f"/Col/{pn}{k:02d}", h + k * st, h + (k + 1) * st, pr, mat), pm, .0001)
            if nm != "Rim":                                                  # behind the slit the wall is thinner; the rim is cut through
                A.make_collider(_sector_hull(A, path + f"/Col/{pn}Slit", -h, h, [(ri, SLIT_R, z) for ri, ro, z in pr], slit_mat), pm, .0001)
    return path


def add_worn(A, spec):
    """What is in the spindle at the start: the old collet, flush with the face, the stub of the broken cutter, the chip under them."""
    s = spec["spindle"]; cx, cy = s["axis_xy"]; ky = s["key_yaw_deg"]
    brown = A.mat("OldColletBrown", (.30, .21, .15), .55, .7); dark = A.mat("SlitDark", (.07, .06, .06), .7, .3)
    _collet(A, PARTS["old_collet"], (cx, cy, Z_FACE - L_OLD), ky, L_OLD, spec["old_collet"]["mass"], brown, dark, A.pmat("old_collet", .15, .12))
    zs = Z_FACE - CB_D - (STUB_L - 0.005)
    P = PARTS["stub"]; _xform_link(A, P, (cx, cy, zs), 0.0, spec["stub"]["mass"], (5e-6, 5e-6, 2e-6))
    h = A.hull(P + "/Body", [[x, y, z] for x, y in _poly(SHANK_R, 24) for z in (0.0, STUB_L)], A.mat("StubSteel", (.62, .63, .66), .3, 1.)); A.make_collider(h, A.pmat("stub", .60, .55), .0002)
    A.prism(P + "/Break", (0, 0, STUB_L + 0.0001), SHANK_R * 0.8, 0.0002, A.mat("BreakGrey", (.30, .30, .31), .9, .3), 9)
    c = spec["chip"]; P = PARTS["chip"]; a = math.radians(ky)
    ox, oy = c["offset_xy"]
    _xform_link(A, P, (cx + ox, cy + oy, Z_FACE - BORE_D + CHIP[2] / 2 + 0.0001), c["yaw_deg"], c["mass"], (3e-7, 3e-7, 3e-7))
    h = A.box(P + "/Body", (0, 0, 0), CHIP, A.mat("ChipBlue", (.25, .38, .75), .25, .9), .0002)
    A.make_collider(h, A.pmat("chip", .45, .40), .0002)
    return {k: PARTS[k] for k in ("old_collet", "stub", "chip")}


def _cutter(A, path, head, shank, pm=None, static_xy=None):
    """Cutter geometry (origin at the shank's end): smooth shank 8 mm across, fluted head 12 mm across."""
    ch = 0.001
    a = A.hull(path + "/Shank", [[x * f, y * f, z] for x, y in _poly(SHANK_R, 24) for f, z in ((1 - ch / SHANK_R, 0.0), (1, ch), (1, CUT_L - HEAD_L))], shank)
    b = A.hull(path + "/Head", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (CUT_L - HEAD_L, CUT_L)], head)
    for h in (a, b):
        A.make_collider(h, pm, .0002)
    dark = A.mat("FluteDark", (.10, .09, .08), .5, .6)
    for k in range(4):                                                      # flutes (visual)
        for m in range(4):
            t = math.radians(90 * k + 22 * m); z = CUT_L - HEAD_L + (m + 0.5) * HEAD_L / 4
            A.prism(path + f"/Flute{k}{m}", (HEAD_R * 0.93 * math.cos(t), HEAD_R * 0.93 * math.sin(t), z), 0.0012, HEAD_L / 4 + 0.0003, dark, 8)


def add_new(A, spec):
    """The new collet on its stand in the parts tray; the cutter rack with the new cutter (gold head) and three others (static)."""
    t = spec["tray"]; tx, ty = t["center_xy"]; zt = t["top_z"]; grey = A.mat("PartsTrayGrey", (.30, .32, .34), .55, .2); pm = A.pmat("tray", .5, .45)
    A.box(ROOT + "/Tray/Base", (tx, ty, BENCH_Z + 0.006), (0.09, 0.09, 0.012), grey, .002); A.collider_box(ROOT + "/Tray/BaseCol", (tx, ty, BENCH_Z + 0.006), (0.09, 0.09, 0.012), pm)
    S.ring_colliders(A, ROOT + "/Tray/Collar", (tx, ty), C_R + 0.0004, 0.0150, zt, zt + 0.007, pm, n=24, visual_mat=A.mat("StandBlue", (.10, .28, .58), .5))
    c = spec["new_collet"]
    _collet(A, PARTS["new_collet"], (tx, ty, zt + 0.0001), c["slit_yaw_deg"], L_NEW, c["mass"], A.mat("NewColletSteel", (.80, .81, .83), .14, 1.), A.mat("SlitShade", (.18, .19, .21), .5, .6), A.pmat("new_collet", .15, .12))
    r = spec["rack"]; zr = r["top_z"]; blue = A.mat("RackBlue", (.10, .28, .58), .5); dark = A.mat("HoleDark", (.05, .05, .06), .7, .2); pr = A.pmat("rack_pp", .3, .25)
    gold = A.mat("CutterGold", (.85, .62, .16), .25, 1.); grey_h = A.mat("CutterGrey", (.36, .37, .40), .3, 1.); shank = A.mat("CutterShank", (.80, .81, .84), .12, 1.)
    pc = A.pmat("cutter", .35, .30); w = RACK_PITCH
    A.box(ROOT + "/Rack/Block", (*r["center_xy"], BENCH_Z + (RACK_H - 0.0002) / 2), (2 * w, 2 * w, RACK_H - 0.0002), blue, .001)
    for k, (x, y) in enumerate(r["slots_xy"]):
        A.prism(ROOT + f"/Rack/HoleVis{k}", (x, y, zr), RACK_HOLE_R, 0.0003, dark, 24)
        if k == r["target"]:
            A.collider_box(ROOT + f"/Rack/Floor{k}", (x, y, BENCH_Z + (RACK_H - RACK_HOLE_D) / 2), (w, w, RACK_H - RACK_HOLE_D), pr)
            S.ring_colliders(A, ROOT + f"/Rack/Hole{k}", (x, y), RACK_HOLE_R, w / 2, zr - RACK_HOLE_D, zr, pr, n=24)
        else:
            A.collider_box(ROOT + f"/Rack/Cell{k}", (x, y, BENCH_Z + RACK_H / 2), (w, w, RACK_H), pr)
            Q = ROOT + f"/OtherCutters/C{k}"; A.xform(Q, (x, y, zr - RACK_HOLE_D)); _cutter(A, Q, grey_h, shank, pc)
    c = spec["new_cutter"]; x, y = r["slots_xy"][r["target"]]; P = PARTS["new_cutter"]
    _xform_link(A, P, (x, y, zr - RACK_HOLE_D + 0.0001), c["yaw_deg"], c["mass"], (2e-5, 2e-5, 4e-6))
    _cutter(A, P, gold, shank, pc)
    return {"new_collet": PARTS["new_collet"], "new_cutter": P, "rack": ROOT + "/Rack"}


# ------------------------------------------------------------------------------------------------ friction holds (declared)
HOLDS = {"stub": ("hold_N", True), "old_collet": ("hold_N", True), "new_collet": ("press_N", False), "new_cutter": ("hold_N", False)}


def post_build(H, spec):
    """The four dry-friction holds: joints world -> part, free but for a force-capped spring drive along the spindle's axis."""
    st = H["stage"]; cx, cy = spec["spindle"]["axis_xy"]; UsdGeom.Scope.Define(st, ROOT + "/Mech/Hold")
    z0 = {"stub": -CB_D - STUB_L + 0.005, "old_collet": -L_OLD}
    for k, (key, on) in HOLDS.items():
        jt = UsdPhysics.Joint.Define(st, ROOT + "/Mech/Hold/" + k); jt.CreateBody1Rel().SetTargets([PARTS[k]]); jp = jt.GetPrim()
        d = UsdPhysics.DriveAPI.Apply(jp, "transZ"); d.CreateTypeAttr("force"); d.CreateStiffnessAttr(HOLD_K); d.CreateDampingAttr(HOLD_C)
        d.CreateMaxForceAttr(float(spec[k][key])); d.CreateTargetPositionAttr(float(z0.get(k, 0.0)))
        PhysxSchema.PhysxJointAPI.Apply(jp)
        jt.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(Z_FACE))); jt.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
        jt.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
        jt.CreateCollisionEnabledAttr(True); jt.CreateExcludeFromArticulationAttr(True); jt.CreateJointEnabledAttr(bool(on))
    return {"holds": ROOT + "/Mech/Hold"}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.), ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.), ("TaskLamp", (0.55, 0.05, 1.75), (0.30, 0.20), 260., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Button" in p: return "button"
    if "/Mech/Spindle" in p: return "spindle"
    if "/Fixture/Guard" in p: return "guard_ring"
    if "/Fixture" in p: return "fixture"
    if "/OtherCutters" in p: return "other_cutter"
    if "/Rack" in p: return "rack"
    if "/Tray" in p: return "tray"
    if "/Bin/" in p: return "bin"
    if "/Mat/" in p: return "mat"
    if "/Bench/" in p: return "bench"
    return None


def on_contact_wants(n0, n1):
    a = "new_cutter" if "new_cutter" in (n0, n1) else "new_collet" if "new_collet" in (n0, n1) else None
    o = n1 if n0 == a else n0
    return a is not None and (o.startswith(("tool:", "robot:")) or (a == "new_cutter" and o in ("nut", "guard_ring")))


def on_contact(env, n0, n1, points, friction=()):
    """Impulses summed over a trace row: any contact on the new cutter's fluted head; the axial load (normal + friction) that the
    robot and its tools put on the new collet."""
    if not on_contact_wants(n0, n1):
        return
    a = getattr(env, "_load", None)
    if a is None:
        a = env._load = {"flutes": 0.0, "press": 0.0}
    if "new_cutter" in (n0, n1):
        o, ax = _cutter_before(env)
        for p, i in points:
            h = sum((p[k] - o[k]) * ax[k] for k in range(3)) - (CUT_L - HEAD_L); f = math.sqrt(sum(float(c) ** 2 for c in i))
            # on the head's side, or on its underside: pushed along the axis. A grip on the shank, however close below the head, pushes across it
            if h > 0.00005 or (h > -0.0003 and abs(sum(float(i[k]) * ax[k] for k in range(3))) > 0.7 * f):
                a["flutes"] += f
    else:
        a["press"] += sum(float(i[2]) for _, i in points) + sum(float(i[2]) for _, i in friction)


def _cutter_before(env):
    """The new cutter's origin and axis before the last physics step: the contact points belong to that moment. Against the pose after the step they
    stand too high on a cutter that is carried down (0.3 mm at 75 mm/s), and a grip on the shank read as a grip on the flutes."""
    k = env.world.current_time_step_index; m = getattr(env, "_cutter_pose", None)
    if m is None or m[0] != k:
        s = env.part_state("new_cutter"); now = (s["pos"], _axis(s["quat_wxyz"]))
        m = env._cutter_pose = (k, now, m[1] if m is not None and m[0] == k - 1 else now)
    return m[2]


def _axis(q):
    w, x, y, z = q
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def _state(env):
    st = getattr(env, "_mill", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        b = {}
        for k, p in (("spindle", SPINDLE), ("thread", THREAD), ("button", BUTTON)):
            b[k] = SingleRigidPrim(prim_path=p, name="mill_" + k); b[k].initialize()
        ys, yt = (_yaw(np.asarray(b[k].get_world_pose()[1], float)) for k in ("spindle", "thread"))
        g = lambda n, a: UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(n), a)   # noqa: E731
        st = env._mill = {"b": b, "ys": ys, "spin": 0.0, "rel": _wrap(yt - ys), "nut": 0.0, "nut_max": 0.0, "engaged": True, "couple": ROOT + "/Mech/NutCoupling/C0",
                          "n": 0, "free_at": RELEASE_DEG, "released_once": False, "cw": None, "draw": None, "carried": 0.0, "low_torque": False,
                          "locked": False, "armed": True, "locks": 0, "spin_drive": g(ART + "/Spin", "angular"), "thread_drive": g(ART + "/Thread", "angular"),
                          "btn_drive": g(ROOT + "/Mech/Button/Slide", "transZ"),
                          "hold": {k: {"on": on, "drive": g(ROOT + "/Mech/Hold/" + k, "transZ"), "joint": UsdPhysics.Joint(env.stage.GetPrimAtPath(ROOT + "/Mech/Hold/" + k)),
                                       "target": env.part_state(k)["pos"][2] - Z_FACE, "slip": env.spec[k][HOLDS[k][0]] / HOLD_K} for k, (_, on) in HOLDS.items()}}
    return st


def _offset(env, k):
    """Of a part: its height over the spindle's face, the distance of its origin from the spindle's axis, its tilt (deg)."""
    s = env.part_state(k); c = env.spec["spindle"]["axis_xy"]
    return s["pos"][2] - Z_FACE, math.hypot(s["pos"][0] - c[0], s["pos"][1] - c[1]), math.degrees(math.acos(max(-1.0, min(1.0, _axis(s["quat_wxyz"])[2]))))


def _button(env, st):
    """The lock: pushed 2 mm from its rest the button clicks and toggles it; it must come back up before it counts again."""
    d = env.spec["lock"]["button_top_z"] - float(st["b"]["button"].get_world_pose()[0][2])
    rest = LATCH_D if st["locked"] else 0.0
    if st["armed"] and d >= rest + CLICK_D - 1e-5:
        st["locked"] = not st["locked"]; st["armed"] = False; st["locks"] += int(st["locked"])
        st["btn_drive"].GetTargetPositionAttr().Set(-LATCH_D if st["locked"] else 0.0)
        sd = st["spin_drive"]
        if st["locked"]:                                 # stiff hold at the present angle
            sd.GetTargetPositionAttr().Set(float(st["spin"])); sd.GetStiffnessAttr().Set(100.0); sd.GetMaxForceAttr().Set(100.0)
        else:
            sd.GetStiffnessAttr().Set(0.0); sd.GetMaxForceAttr().Set(float(env.spec["spindle"]["drag_Nm"]))
        env.event("spindle_locked" if st["locked"] else "spindle_unlocked", spindle_deg=round(st["spin"], 1), label="declared: the lock button clicked")
    elif not st["armed"] and d <= rest + 0.0005:
        st["armed"] = True
    return d


def _nut_thread(env, st):
    """Thread bookkeeping: the nut's angle above its seat (deg, loosening counter-clockwise), its friction torque, release and re-engagement."""
    ys, yt = (_yaw(np.asarray(st["b"][k].get_world_pose()[1], float)) for k in ("spindle", "thread"))
    st["spin"] += _wrap(ys - st["ys"]); st["ys"] = ys
    r = _wrap(yt - ys); st["nut"] += _wrap(r - st["rel"]); st["rel"] = r
    if st["engaged"]:
        st["nut_max"] = max(st["nut_max"], st["nut"])
        low = st["nut"] > 8.0
        if low != st["low_torque"]:                      # break-away torque at the seat, running torque above it
            st["low_torque"] = low; st["thread_drive"].GetMaxForceAttr().Set(RUN_NM if low else float(env.spec["nut"]["break_Nm"]))
        if st["draw"] is not None:                       # the thread draws the nut to the middle and down as it is turned on
            f, x, y, z, a0 = st["draw"]; g = min(f, max(0.0, 1.0 - (a0 - st["nut"]) / DRAW_DEG))
            if g < f:
                UsdPhysics.Joint(env.stage.GetPrimAtPath(st["couple"])).GetLocalPos0Attr().Set(Gf.Vec3f(g * x, g * y, NUT_GAP + g * (z - NUT_GAP)))
                st["draw"] = (g, x, y, z, a0) if g > 0.0 else None
        if st["nut"] >= st["free_at"]:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(st["couple"])).GetJointEnabledAttr().Set(False)
            st.update(engaged=False, released_once=True, cw=None, draw=None)
            env.event("nut_released", nut_deg=round(st["nut"], 1), label="declared: the nut is off its thread (1.5 turns)")
        return
    dz, lat, tilt = _offset(env, "nut")
    if abs(dz) > CATCH_H or lat > CATCH_R or tilt > CATCH_TILT:
        st["cw"] = None; return
    s = env.part_state("nut"); y = _wrap(_yaw(s["quat_wxyz"]) - ys)
    if st["cw"] is None:
        st["cw"] = [y, 0.0]
    st["cw"][1] = max(st["cw"][1] - _wrap(y - st["cw"][0]), 0.0); st["cw"][0] = y      # turned clockwise on its face
    if st["cw"][1] >= 3.0:                               # the thread takes it: a new coupling at the present pose
        p, q = st["b"]["thread"].get_world_pose(); p, a = np.asarray(p, float), math.radians(-yt)
        d = np.asarray(s["pos"], float) - p; st["n"] += 1; st["couple"] = ROOT + f"/Mech/NutCoupling/C{st['n']}"
        # its yaw and its place are taken over: the coupling lays the nut flat, then the thread draws it to its place
        at = (float(d[0] * math.cos(a) - d[1] * math.sin(a)), float(d[0] * math.sin(a) + d[1] * math.cos(a)), float(max(d[2], NUT_GAP)))
        _coupling(env.stage, st["couple"], at, _qz(_yaw(s["quat_wxyz"]) - yt))
        st.update(engaged=True, free_at=max(RELEASE_DEG, st["nut"] + 8.0), draw=(1.0, *at, st["nut"]))
        env.event("nut_engaged", nut_deg=round(st["nut"], 1), off_axis_mm=round(1000 * lat, 2), label="declared: the nut is on its thread again")


def _hold(env, st, k, inside, z):
    """Dry friction: the spring's anchor follows once the capped force slips; the joint is on only while the part is in its bore."""
    h = st["hold"][k]
    if h["on"] != inside:
        h["on"] = inside; h["target"] = z; h["drive"].GetTargetPositionAttr().Set(float(z)); h["joint"].GetJointEnabledAttr().Set(bool(inside))
        env.event("hold_" + ("on" if inside else "off"), part=k, height_mm=round(1000 * z, 2), label="declared: friction of the bore " + ("grips" if inside else "lets go of") + " the part")
    elif inside and abs(z - h["target"]) > 1.05 * h["slip"]:
        h["target"] = z + math.copysign(h["slip"], h["target"] - z); h["drive"].GetTargetPositionAttr().Set(float(h["target"]))


def extra_state(env):
    st = _state(env); _nut_thread(env, st); btn = _button(env, st); sp = env.spec
    on = {k: st["hold"][k]["on"] for k in HOLDS}
    z, lat, _ = _offset(env, "stub"); _hold(env, st, "stub", on["stub"] and z < -GR_D0, z)
    z, lat, _ = _offset(env, "old_collet"); _hold(env, st, "old_collet", on["old_collet"] and z < -0.004, z)
    zc, lat, tilt = _offset(env, "new_collet"); _hold(env, st, "new_collet", lat < 0.0008 and tilt < 1.5 and zc < (-0.032 if on["new_collet"] else -0.033), zc)
    top = zc + L_NEW; z, lat, tilt = _offset(env, "new_cutter")
    _hold(env, st, "new_cutter", lat < 0.0015 and tilt < 2.0 and abs(top) < 0.003 and z < top - CB_D - (0.002 if on["new_cutter"] else 0.003), z)
    # the collet carries the cutter: laid flat by the nut, a leaning collet goes down a few tenths of a millimetre, and the cutter with it
    h = st["hold"]["new_cutter"]
    if not h["on"]:
        st["carried"] = zc
    elif abs(zc - st["carried"]) > 2e-6:
        h["target"] += zc - st["carried"]; st["carried"] = zc; h["drive"].GetTargetPositionAttr().Set(float(h["target"]))
    a = getattr(env, "_load", None) or {}
    f, p = a.get("flutes", 0.0), abs(a.get("press", 0.0)); env._load = {"flutes": 0.0, "press": 0.0}
    dt = 8 * PHYS_DT
    return {"spindle_deg": round(st["spin"], 2), "spindle_locked": bool(st["locked"]), "locks": st["locks"], "button_in_mm": round(1000 * btn, 3),
            "nut_deg": round(st["nut"], 2), "nut_engaged": bool(st["engaged"]), "nut_released_once": bool(st["released_once"]),
            "flutes_N": round(f / dt, 3), "collet_axial_N": round(p / dt, 2)}


def hud(env):
    st = getattr(env, "_mill", None)
    if st is None: return ""
    return (f"Measured: spindle {'LOCKED' if st['locked'] else 'free'} · nut {st['nut']:+.0f}° above its seat ({'on' if st['engaged'] else 'off'} its thread) · "
            f"new cutter {1000 * (_offset(env, 'new_cutter')[0] - _offset(env, 'new_collet')[0] + CUT_L - L_NEW):+.2f} mm above the new collet's face")


def pip_focus(env):
    c = env.spec["spindle"]["axis_xy"]; return np.array([c[0], c[1], Z_FACE + 0.01])


def privileged_observation(env):
    sp = env.spec; s = sp["spindle"]; st = _state(env); r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    o = {k: {"pos": r5(env.part_state(k)["pos"]), "quat_wxyz": r5(env.part_state(k)["quat_wxyz"])} for k in PARTS}
    col = {"outer_diameter_m": 2 * C_R, "rim_counterbore": {"diameter_m": 2 * CB_R, "depth_m": CB_D}, "bore_diameter_m": 2 * C_BORE_R,
           "groove": {"diameter_m": 2 * GR_R, "top_below_face_m": GR_D0, "bottom_below_face_m": GR_D1}}
    o["nut"].update(size_m={"outer_diameter": 2 * NUT_R, "hole_diameter": 2 * NUT_RI, "height": NUT_H}, turned_deg=round(st["nut"], 1), on_thread=bool(st["engaged"]),
                    slots={"count": 4, "inner_radius_m": SLOT_R0, "outer_radius_m": SLOT_R1, "width_m": SLOT_W, "depth_m": SLOT_D},
                    note="pos = centre of its underside; the slots lie along its local +-x and +-y; turned_deg = its angle on the spindle's thread above its first seat "
                         "(counter-clockwise from above positive); 540 deg above the seat it is off the thread")
    o["stub"].update(size_m={"diameter": 2 * SHANK_R, "length": STUB_L}, note="pos = centre of its lower end; its top stands 5 mm above the floor of the old collet's counterbore")
    o["old_collet"].update(length_m=L_OLD, **col, note="pos = centre of its lower end; a shorter pattern than the new one")
    o["new_collet"].update(length_m=L_NEW, **col, slit_width_m=round(2 * C_R * math.sin(math.radians(SLIT_HALF_DEG)), 5), note="pos = centre of its lower end; its slit faces its local +x")
    o["chip"].update(size_m=list(CHIP), note="pos = centre; its long side is its local x")
    o["new_cutter"].update(size_m={"length": CUT_L, "shank_diameter": 2 * SHANK_R, "head_diameter": 2 * HEAD_R, "head_length": HEAD_L},
                           note="pos = centre of the shank's end; local z points to the fluted head (gold)")
    k = sp["lock"]; b = sp["bin"]
    fx = {"spindle": {"axis_xy": r5(s["axis_xy"]), "face_z": round(Z_FACE, 5), "ledge_z": round(s["ledge_z"], 5), "bore_diameter_m": 2 * BORE_R,
                      "lead_in": {"diameter_m": 2 * LEAD_R, "depth_m": LEAD_D}, "turned_deg": round(st["spin"], 1),
                      "key": {"yaw_deg": round(_wrap(st["ys"]), 2), "width_m": KEY_W, "inner_radius_m": KEY_R, "top_below_face_m": KEY_D0, "bottom_below_face_m": KEY_D1}},
          "guard_ring": {"inner_diameter_m": 2 * GUARD_RI, "outer_diameter_m": 2 * GUARD_RO, "top_z": round(s["guard_top_z"], 5)},
          "lock_button": {"hole_xy": r5(k["hole_xy"]), "hole_top_z": round(k["hole_top_z"], 5), "hole_diameter_m": 2 * HOLE_R,
                          "button_top_z": round(float(st["b"]["button"].get_world_pose()[0][2]), 5), "spindle_locked": bool(st["locked"])},
          "fixture_yaw_deg": round(s["fixture_yaw_deg"], 2),
          "collet_stand": {"center_xy": r5(sp["tray"]["center_xy"]), "top_z": sp["tray"]["top_z"]},
          "cutter_rack": {"slots_xy": [r5(x) for x in sp["rack"]["slots_xy"]], "new_cutter_slot": sp["rack"]["target"], "top_z": round(sp["rack"]["top_z"], 5), "hole_depth_m": RACK_HOLE_D},
          "mat": {"center_xy": sp["mat"]["center_xy"], "size_m": sp["mat"]["size"], "top_z": sp["mat"]["top_z"]},
          "scrap_bin": {"center_xy": r5(b["center_xy"]), "inner_size_m": b["inner"], "floor_z": b["floor_z"], "wall_height_m": b["wall_h"]},
          "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": o, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_above_35_mm": 21,
                         "finger_thickness_above_35_mm": 24, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 6 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "spindle": ((0.66, -0.13, Z_FACE + 0.26), (0.50, 0.02, Z_FACE), 38.0),
        "spindle_top": ((0.52, 0.02, Z_FACE + 0.30), (0.51, 0.02, Z_FACE), 45.0),        # straight down the bore
        "collet_and_rack": ((0.74, -0.42, BENCH_Z + 0.34), (0.47, -0.21, BENCH_Z + 0.03), 30.0),
        "mat_and_bin": ((0.80, 0.10, BENCH_Z + 0.42), (0.47, 0.255, BENCH_Z + 0.01), 26.0),
    }

