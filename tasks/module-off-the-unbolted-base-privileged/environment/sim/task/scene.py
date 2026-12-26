"""Switchgear socket with independent transport locks and contact detents.

Two square shoulders prevent accidental withdrawal under vibration. The
retaining springs in the seat still resist extraction after the buttons
are depressed. All four links belong to a free, unbolted base.
"""
from __future__ import annotations
import math
import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

ROOT = S.ROOT                                # every task prim lives under /World/Cell

TASK_ID = "module-off-the-unbolted-base"
TITLE = 'Plug-in module off its unbolted base'
GOAL = "Lift the plug-in module off its socket base and stand it on the staging riser, without lifting the base off the bench."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service · spring dogs and transport locks in the base's seat · nothing is bolted down"

# ---------------------------------------------------------------------------------------------- geometry
BENCH_Z = 0.86
EAR_TOP = BENCH_Z + 0.025                 # the base's reaction ears: the ONLY exposed up-facing base surface
ORIGIN = (0.385, 0.015)                   # world xy of the assembly's local origin (the module's -x land edge)
# local x is measured from that origin, +x toward the ears; local y is centred on the assembly
BASE_X = (-0.014, 0.056)                  # the socket body / seat footprint (70 x 56 mm: x from BASE_X, y from BASE_Y)
BASE_Y = (-0.028, 0.028)                  # 56 mm wide: MEASURED, a printed finger_pair tool's local y=0
                                          # plane sits 4.0 mm INBOARD of the nominal jaw half-opening, so at
                                          # jaws 74 its innermost material is at |y| = 33 -- 5 mm clear of this
                                          # wall, while the ear band and the rib fin stand 6 mm proud of it
FLANGE_X = (0.056, 0.086)                 # mounting tab at BENCH level (6 mm thick): it extends the base's
FLANGE_H = 0.006                          # footprint to x = 86 so the bench reaction can migrate past the
                                          # foot's press, which cuts the needed hold-down 57.6 N -> 30.0 N
EAR_X = (0.038, 0.053)                    # B0 = 38, Wear = 15   -> with the rib, pins L to [22, 43] mm.
                                          # Wear >= the foot excursion E, so the ridge never has to slide
EAR_Y = (0.034, 0.050)
RIB_X = (0.010, 0.016)                    # G0 = 10, Wrib = 6
RIB_Y = (0.034, 0.050)                    # 16 mm proud: the SAME y band as the ear (see FINDINGS: a printed
                                          # finger's y=0 plane is not at the nominal jaw half-opening)
RIB_H = 0.040                             # >= range(v) = 40 mm: closes the multi-crest comb hedge
RIB_BELOW_TOP = 0.050                     # nominal only; the per-seed value is the HIDDEN scalar (see RB_RANGE)
MOD_H = 0.120
LAND_Y = (0.022, 0.027)
# ---- the latch is COLLINEAR with the lifting rib: the dogs sit at the rib's x, so for ANY rocking mode the
# ---- lip's rise equals the ridge's lift (pivot-independent) and the retention is NOT force-amplified.
DOG_X = (0.009, 0.017)
POCKET_X = (0.005, 0.021)                 # the module's slab is built around this; roof at seat + 10 mm
TAN25 = 0.4663077                         # the latch flank: 25 deg from vertical
Y0 = 0.0130                               # the DOG's flank plane: y = Y0 - TAN25*(z - seat)
DOG_FACE = 0.0050                         # dog flank spans z = seat .. seat+5.0 mm
LIP_LO, LIP_HI = 0.0035, 0.0055           # lip flank spans z = seat+3.5 .. seat+5.5 mm
R_RELEASE = DOG_FACE - LIP_LO             # 1.5 mm of lip rise ends the FACE OVERLAP and frees the dog
DOG_OUT = 0.0175                          # nose outboard face: at full travel it reaches 0.0235, still 0.5 mm
                                          # clear of the module's bearing land at |y| >= LAND_Y[0] = 0.022
DOG_TRAVEL = 0.0030                       # needed: TAN25*R_RELEASE = 0.70 mm of cam travel
DOG_K = 1000.0                            # SOFT on purpose: the retention grows only 0.7 N between seating and
                                          # release, so one retention number describes the detent
DOG_OVER = 0.0000                         # the dog rests on its own inboard JOINT LIMIT, its 25-deg face exactly
                                          # coplanar with the lip's and carrying no load at rest.  Built 1 mm off
                                          # the stop instead (first design), the spring drove the nose 1 mm INTO
                                          # the lip; the nose's horizontal top face lies inside the lip's 2 mm z
                                          # span, so the shortest depenetration direction was vertical and PhysX
                                          # lifted the module off its lands and opened the latch before t=0
                                          # (measured: roll 1.85 deg, the whole m*g carried by the latch contact).
                                          # A sprung link must rest on a hard stop of its OWN body, never on a
                                          # coincident face of the body it is there to retain.
Y0_LIP = Y0 + DOG_OVER                    # == Y0: lip face coplanar with the nose face at the nose's stop
BLADE_X = (0.030, 0.042)                  # the socket's blade terminals: PAINTED ONLY.  The authoring API has no
BLADE_Y = 0.014                           # CSG subtract, so a protruding blade would interpenetrate the solid
BLADE_DEEP = 0.000                        # block (measured: the module levitated 1.66 mm and the latch opened).
BLADE_CLEAR = 0.0010                      # The module's x is restrained by the latch pocket walls instead.
# The staging riser, and its size is forced by the tool, not chosen for looks.  The lifter carries the module by
# its side walls with the ridges 70 mm above the module's underside, so its two feet -- a finger_pair is always
# mirrored, so there are two of everything -- hang 43 mm BELOW the module's underside at |y| 28..44 from the
# module's centre line.  A flat mat on the bench is therefore unreachable: the feet ground 43 mm before the
# module lands, on both sides at once, so no bench-edge trick helps.  The riser is 55 mm tall (feet clear the
# bench by 12 mm) and 44 mm wide in y (feet clear its sides by 6 mm), and the module overhangs it by 6 mm each
# side with its centre of mass well inside.
RISER = {"size": (0.090, 0.044, 0.055), "top_pad": 0.004, "xy": (0.345, -0.215)}
# The bench everything stands on (x0, x1, y0, y1). At module level so checks/check_layout.py can test the seeds'
# placements against it: scene.workspace() is the ROBOT's reach and is much larger than the furniture, so passing
# that says nothing about whether a part is still on the bench. Review M4 widened both placements to +-20 mm.
BENCH_XY = (-0.30, 0.85, -0.48, 0.48)

RISER_C = 0.044                           # the socket's riser, FIXED and public: the seat plane is published, so
                                          # the module's seated height carries no hidden information
# THE HIDDEN SCALAR: how far the side rib's underside sits below the module's TOP face.  v = rib underside above
# the ear plane = RISER_C + MOD_H - rb, so rb in 0.050..0.090 gives v in 0.074..0.114, the same range as before.
# It lives on the MODULE's own body rather than in the seat height for a leak reason that is measured, not
# theoretical: `report.txt` prints the 25 strongest contact pairs with z_min at 4 dp even under NO_FEEDBACK, and
# with the riser hidden the pair `module|socket_base` printed z = 0.9290 -- the seat plane, hence the riser --
# in a nop episode, with no tool and no insight.  Nothing public touches the rib, so nothing public carries rb.
# rb is drawn continuously, never snapped to a millimetre grid, and the tool ladder's rungs are 1.0 mm apart, so the
# residual gap g = v - v_tool that pick_rung() leaves is spread over [1.0, 2.0) mm at every seed instead of landing on
# one point of the window. Both scalars come from this seed's generator alone: no per-seed table, no lookup.
RB_RANGE = (0.050, 0.090)                 # how far the rib's underside sits below the module's top face: HIDDEN
PRELOAD_RANGE = (8.0, 14.0)               # N per dog: HIDDEN. Retention = 2 * 0.892 * P = 14.3 .. 25.0 N, against
                                          # the base's own 5 N, so pulling on the module lifts the whole base
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.22, -1.00, 1.58), (0.33, 0.0, 0.98), 25.0)
PIP_OFF = (0.17, -0.19, 0.13)
PIP_FOCAL = 40.0
PARTS = {"module": ROOT + "/Module"}      # the base is a declared scene mechanism, not a graded part handle
SEALABLE = {"module": True}               # the module's top face is a flat 70 x 56 plate: a cup could seal it
DECLARED_JOINTS = [ROOT + "/Base/DogJoint", ROOT + "/Base/LockJoint"]
HDRI = S.SKIES + "/Indoor/carpentry_shop_01_4k.hdr"
PHYS_DT = 1.0 / 240.0
IK_SMOOTH = True
FAST_CONTACTS = True
FRICTION_ANCHORS = False


def make_spec(seed, variant=None):
    rng = np.random.default_rng(7700 + seed)
    j = lambda s: float(rng.uniform(-s, s))
    c = RISER_C
    rb = float(rng.uniform(*RB_RANGE))
    pre = float(rng.uniform(*PRELOAD_RANGE))
    seat_z = EAR_TOP + c
    v = c + (MOD_H - rb)                                 # rib underside above the ear plane: 0.074 .. 0.114
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z,
        "robot_base": [0.0, 0.0, BENCH_Z + 0.012], "clear_top_z": seat_z + MOD_H + 0.05,
        # review M4: the placement was +/-8 mm and +/-2 deg, which a fixed program covered without looking. The turn
        # stops at +/-6 deg rather than going further because the module already overhangs the riser by 6 mm in y and
        # the riser's top is 44 mm wide: rotating the module on it by much more walks a bearing land off the edge, so a
        # bigger turn needs the carry to square the module to the riser before setting it down.
        "base": {"origin_xy": [ORIGIN[0] + j(0.020), ORIGIN[1] + j(0.020)], "yaw_deg": j(6.0),
                 "riser_c": c, "seat_z": seat_z, "ear_top_z": EAR_TOP, "mass": 0.50,
                 "x": list(BASE_X), "y": list(BASE_Y), "ear_x": list(EAR_X), "ear_y": list(EAR_Y),
                 "flange_x": list(FLANGE_X), "mu_ear": 0.20, "mu_feet": 0.80, "mu": 0.45},
        "module": {"mass": 0.30, "height": MOD_H, "rib_x": list(RIB_X), "rib_y": list(RIB_Y), "rib_h": RIB_H,
                   "rib_below_top": rb, "rib_underside_above_ear": v, "mu": 0.40},
        "locks": {"stroke": .0076, "overlap": .003, "button_face": .053, "x": [.006, .020],
                  "ledge_inner": .040, "ledge_outer": .050, "ledge_height": .007,
                  "clearance": .0006, "nose_thickness": .006, "button_z_above_ear": [.012, .027]},
        "dogs": {"n": 2, "preload_N": pre, "k_N_per_m": DOG_K, "travel": DOG_TRAVEL, "mu": 0.30,
                 "flank_deg_from_vertical": 25.0, "engagement": R_RELEASE, "x": list(DOG_X),
                 "retention_N": round(2 * 0.892 * pre, 2),              # vertical hold of the two 25-deg flanks
                 "travel_needed": TAN25 * R_RELEASE,                   # 0.70 mm of the 3.0 mm stroke
                 "lift_to_release": R_RELEASE},                         # collinear: ridge lift == lip rise
        "mat": {"size": list(RISER["size"]), "xy": [RISER["xy"][0] + j(0.020), RISER["xy"][1] + j(0.020)],
                "top_z": BENCH_Z + RISER["size"][2], "kind": "module staging riser (rubber-capped steel block)"},
        "station": {"center_xy": [-0.02, 0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "limits": {"base_rise_mm": 2.0, "base_shift_mm": 5.0, "base_tilt_deg": 2.0},
        # The LEAK TEST's list, not task.toml's hidden_property list. dogs.preload_N stays here because nothing
        # published may be a function of it, but review M4 moved it out of hidden_property: it only changes how wrong
        # approaches fail, so card.md section 9 lists it as a parameter that varies.
        "hidden": ["module.rib_below_top (how far the side rib's underside sits below the module's top face)",
                   "dogs.preload_N"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.70]}


def _lbox(A, path, xr, yr, zr, mat, pm=None, bevel=0.0008, visual=True, dz=0.0):
    """Box given as local ranges (x from the local origin, y centred, world z).  Written under a yawed parent
    Xform, so every child is axis-aligned in the parent frame and the collider boxes rotate with it."""
    c = ((xr[0] + xr[1]) / 2, (yr[0] + yr[1]) / 2, (zr[0] + zr[1]) / 2 - dz)
    w = (xr[1] - xr[0], yr[1] - yr[0], zr[1] - zr[0])
    if visual:
        A.box(path, c, w, mat, bevel)
    if pm is not None:
        A.collider_box(path + "Col", c, w, pm)
    return c


def _flank_hull(A, path, xr, z0, z1, y_out, seat, sgn, mat, pm, y0=None):
    """One latch flank: a trapezoid whose working face lies on the 25-deg plane y = y0 - TAN25*(z - seat)."""
    y0 = Y0 if y0 is None else y0
    pts = []
    for x in xr:
        for (yy, zz) in ((y0 - TAN25 * (z0 - seat), z0), (y0 - TAN25 * (z1 - seat), z1), (y_out, z1), (y_out, z0)):
            pts.append([x, sgn * yy, zz])
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, 0.0004)
    return h


def build_scene(A, spec, backdrop=True):
    info = {}
    A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("EpoxyGrey", (.32, .34, .36), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = A.mat("BenchTop", (.74, .75, .77), .35, .6); frame = A.mat("BenchBlue", (.12, .26, .46), .45, .2)
    x0, x1, y0, y1 = BENCH_XY
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.25, .27, .30), stripe=(.95, .55, .05), cabinet=True)
    info["mat"] = add_mat(A, spec)
    info["base"] = add_base(A, spec)
    info["module"] = add_module(A, spec)
    return info


def add_mat(A, spec):
    """The module staging riser: a steel block with a bonded rubber cap, where plug-in modules are stood so their
    blade terminals never touch the bench.  Its height and its narrow y width are what let the lifter put the
    module down at all -- see the RISER comment."""
    m = spec["mat"]; sx, sy, sz = m["size"]; cap = RISER["top_pad"]
    x, y = m["xy"]
    A.box(ROOT + "/Mat/Block", (x, y, BENCH_Z + (sz - cap) / 2), (sx, sy, sz - cap),
          A.mat("RiserSteel", (.38, .40, .43), .35, .45), .0015)
    A.box(ROOT + "/Mat/Cap", (x, y, BENCH_Z + sz - cap / 2), (sx, sy, cap), A.mat("MatBlack", (.07, .07, .08), .75), .0008)
    A.collider_box(ROOT + "/MatCol", (x, y, BENCH_Z + sz / 2), (sx, sy, sz), A.pmat("rubber_mat", .95, .85))
    return {"mat": ROOT + "/Mat", "top_z": BENCH_Z + sz}


def add_base(A, spec):
    """Free socket with two detents and two transport slides on a floating articulation.
    No joint attaches it to the world -- that is the whole premise."""
    st = A.stage; b = spec["base"]; d = spec["dogs"]; seat = b["seat_z"]
    P = ROOT + "/Base"
    root = A.xform(P, (b["origin_xy"][0], b["origin_xy"][1], 0.0), b["yaw_deg"]).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(root)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root)
    pa.CreateEnabledSelfCollisionsAttr(False)                     # the dog noses sit on the seat plane
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    grey = A.mat("SocketGrey", (.78, .78, .74), .55); dark = A.mat("SocketDark", (.18, .19, .20), .5)
    brass = A.mat("Brass", (.72, .60, .28), .3, .8)
    pm = A.pmat("socket_body", b["mu"], b["mu"] - .05)
    pm_ear = A.pmat("ear_cap", b["mu_ear"], b["mu_ear"] - .03)            # plated reaction band: the tool's foot
    pm_feet = A.pmat("base_feet", b["mu_feet"], b["mu_feet"] - .05)       # rubber feet: hold the base against the
                                                                         # foot's drag (0.2*N_f vs 0.8*(N_f-F_s))
    B_ = P + "/Body"
    A.xform(B_, (0, 0, 0))
    UsdPhysics.RigidBodyAPI.Apply(st.GetPrimAtPath(B_))
    ma = UsdPhysics.MassAPI.Apply(st.GetPrimAtPath(B_)); ma.CreateMassAttr(float(b["mass"]))
    ma.CreateDiagonalInertiaAttr(Gf.Vec3f(4.0e-4, 3.0e-4, 5.0e-4))
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(B_))
    rb.CreateSolverPositionIterationCountAttr(32); rb.CreateSolverVelocityIterationCountAttr(8)
    rb.CreateSleepThresholdAttr(0.0); rb.CreateMaxDepenetrationVelocityAttr(0.5)
    PhysxSchema.PhysxContactReportAPI.Apply(st.GetPrimAtPath(B_)).CreateThresholdAttr(0.0)
    # The main block ends at the seat. Only the moving catches and detents rise above it.
    _lbox(A, B_ + "/Block", BASE_X, BASE_Y, (BENCH_Z, seat), grey, pm, 0.0012)
    _lbox(A, B_ + "/Skirt", (BASE_X[0], BASE_X[1]), (BASE_Y[0], BASE_Y[1]), (BENCH_Z, BENCH_Z + 0.004), dark, pm_feet, 0.0008)
    # mounting tab: AT BENCH LEVEL, never at seat level, so it exposes no surface whose height leaks the riser
    _lbox(A, B_ + "/Flange", FLANGE_X, (-0.022, 0.022), (BENCH_Z, BENCH_Z + FLANGE_H), grey, pm_feet, 0.0010)
    A.prism(B_ + "/FlangeHole", ((FLANGE_X[0] + FLANGE_X[1]) / 2 + 0.004, 0.0, BENCH_Z + FLANGE_H - 0.0005),
            0.0045, 0.001, dark, 20)
    for sgn in (1, -1):
        nm = "P" if sgn > 0 else "M"
        yr = (sgn * EAR_Y[0], sgn * EAR_Y[1]) if sgn > 0 else (sgn * EAR_Y[1], sgn * EAR_Y[0])
        _lbox(A, B_ + f"/LugWeb{nm}", EAR_X, band(sgn, BASE_Y[1], EAR_Y[0]),
              (BENCH_Z, BENCH_Z + FLANGE_H), grey, pm_feet, .0005)
        _lbox(A, B_ + f"/Ear{nm}", EAR_X, yr, (BENCH_Z, EAR_TOP - 0.0015), grey, pm_feet, 0.0010)
        _lbox(A, B_ + f"/EarCap{nm}", EAR_X, yr, (EAR_TOP - 0.0015, EAR_TOP), brass, pm_ear, 0.0006)  # reaction band
        A.prism(B_ + f"/EarHole{nm}", ((EAR_X[0] + EAR_X[1]) / 2, sgn * 0.042, EAR_TOP - 0.0005), 0.0025, 0.001, dark, 16)
        # blade sockets (visual slots) + a brass contact band, all under the module's footprint
        _lbox(A, B_ + f"/Slot{nm}", BLADE_X, (sgn * (BLADE_Y - 0.0016), sgn * (BLADE_Y + 0.0016)), (seat - 0.006, seat), dark, None, 0.0004)
        A.box(B_ + f"/Terminal{nm}", ((BASE_X[0] + 0.006), sgn * 0.020, seat - 0.004), (0.008, 0.008, 0.006), brass, .0005)
    info = {"base": B_, "seat_z": seat, "ear_top_z": EAR_TOP, "dogs": []}
    # ---- the declared latch: two spring dogs, prismatic along +-y, noses 7.5 mm above the seat ----
    for sgn in (1, -1):
        nm = "P" if sgn > 0 else "M"
        DP = P + f"/Dog{nm}"
        A.xform(DP, (0, 0, 0.0))
        # the link is built ON its inboard limit (DOG_OVER = 0): the spring load is carried by the joint's own
        # hard stop, so at rest the latch face touches the lip with zero force and nothing can creep (FINDINGS 11a)
        UsdGeom.XformCommonAPI(UsdGeom.Xform(st.GetPrimAtPath(DP))).SetTranslate(Gf.Vec3d(0, sgn * DOG_OVER, 0))
        UsdPhysics.RigidBodyAPI.Apply(st.GetPrimAtPath(DP))
        md = UsdPhysics.MassAPI.Apply(st.GetPrimAtPath(DP)); md.CreateMassAttr(0.05)
        md.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 1e-5))
        # the dogs need the SAME solver treatment as the free bodies.  Created with RigidBodyAPI alone they ran on
        # PhysX's default 4 position iterations while every other body here used 32, and a stock pinch then pulled
        # the module's lip straight THROUGH the nose: measured cam travel 0.004 mm against the 0.699 mm that
        # release requires, i.e. the detent was not enforced at all under a fast pull (run ysr_stock1).
        rbd = PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(DP))
        rbd.CreateSolverPositionIterationCountAttr(64); rbd.CreateSolverVelocityIterationCountAttr(16)
        rbd.CreateSleepThresholdAttr(0.0); rbd.CreateMaxDepenetrationVelocityAttr(0.05)
        rbd.CreateEnableSpeculativeCCDAttr(True)
        PhysxSchema.PhysxContactReportAPI.Apply(st.GetPrimAtPath(DP)).CreateThresholdAttr(0.0)
        _flank_hull(A, DP + "/Nose", DOG_X, seat, seat + DOG_FACE, DOG_OUT, seat, sgn, dark, A.pmat("dog", d["mu"], d["mu"] - .05))
        j = UsdPhysics.PrismaticJoint.Define(st, P + "/DogJoint" + nm)
        j.CreateBody0Rel().SetTargets([B_]); j.CreateBody1Rel().SetTargets([DP])
        j.CreateAxisAttr("Y")
        j.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        lo, hi = (0.0, DOG_TRAVEL) if sgn > 0 else (-DOG_TRAVEL, 0.0)
        j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))
        j.CreateCollisionEnabledAttr(False)
        dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
        dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(float(DOG_K)); dr.CreateDampingAttr(60.0)
        # target set so the spring force equals preload_N exactly at the stop, q = 0, where the dog rests
        dr.CreateTargetPositionAttr(float(sgn * (DOG_OVER - d["preload_N"] / DOG_K)))
        dr.CreateMaxForceAttr(500.0)
        info["dogs"].append({"link": DP, "joint": str(j.GetPath())})
    add_locks(A, spec, B_, dark, brass)
    return info


def band(sign, inner, outer):
    return (inner, outer) if sign > 0 else (-outer, -inner)


def add_locks(A, spec, body_path, dark, brass):
    """Each side button, stem and nose translate as a single slider."""
    lock = spec["locks"]
    seat = spec["base"]["seat_z"]
    bottom = seat + lock["ledge_height"] + lock["clearance"]
    pm = A.pmat("lock_slide", .16, .13, "min")
    low, high = (EAR_TOP + z for z in lock["button_z_above_ear"])
    for sign, side in ((1, "P"), (-1, "M")):
        path = ROOT + "/Base/Lock" + side
        prim = S.rigid(A, path, (0, 0, 0), 0, .045)
        PhysxSchema.PhysxRigidBodyAPI(prim).CreateEnableSpeculativeCCDAttr(True)
        # Sliding stem extends into the base. The internal bore is represented by the joint.
        _lbox(A, path + "/Plunger", (.009, .017), band(sign, .026, .036),
              (low + .004, high - .004), dark)
        _lbox(A, path + "/Button", lock["x"], band(sign, .036, lock["button_face"]),
              (low, high), brass, pm, .0006)
        _lbox(A, path + "/Stem", lock["x"], band(sign, .036, .0385),
              (high, bottom), dark, pm, .0003)
        _lbox(A, path + "/Nose", lock["x"], band(sign, .036, lock["ledge_inner"] + lock["overlap"]),
              (bottom, bottom + lock["nose_thickness"]), brass, pm, .0003)
        joint = UsdPhysics.PrismaticJoint.Define(A.stage, ROOT + "/Base/LockJoint" + side)
        joint.CreateBody0Rel().SetTargets([body_path])
        joint.CreateBody1Rel().SetTargets([path])
        joint.CreateAxisAttr("Y")
        joint.CreateLowerLimitAttr(-lock["stroke"] if sign > 0 else 0.0)
        joint.CreateUpperLimitAttr(0.0 if sign > 0 else lock["stroke"])
        joint.CreateCollisionEnabledAttr(False)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "linear")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(450.0)
        drive.CreateDampingAttr(10.0)
        drive.CreateTargetPositionAttr(sign * .003)
        drive.CreateMaxForceAttr(15.0)


def add_module(A, spec):
    """Plug-in module: a PLAIN free rigid body, referenced by no joint.  Its footprint covers the base's seat
    entirely; its underside bears on two 1.2 mm lands spanning x 0..52, and its latch lips sit in a pocket at
    the SAME x as the lifting rib, so any rocking mode raises lip and rib by the same amount."""
    b = spec["base"]; m = spec["module"]; seat = b["seat_z"]; rb = float(m["rib_below_top"])
    M = ROOT + "/Module"
    S._rigid(A, M, (b["origin_xy"][0], b["origin_xy"][1], 0.0), b["yaw_deg"], m["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(M)).CreateEnableSpeculativeCCDAttr(True)
    body = A.mat("ModuleBody", (.22, .24, .28), .5); face = A.mat("ModuleFace", (.86, .84, .78), .45)
    red = A.mat("ModuleRed", (.60, .10, .08), .5); brass = A.mat("BladeBrass", (.74, .62, .30), .25, .85)
    pm = A.pmat("module_body", m["mu"], m["mu"] - .05)
    z1 = seat + 0.0012                                        # underside of the body (1.2 mm relief)
    zp = seat + 0.010                                         # top of the latch pocket
    # lower slab, built around the two latch pockets at x POCKET_X, |y| in [0.002, 0.024]
    _lbox(A, M + "/LowIn",  (BASE_X[0], POCKET_X[0]), BASE_Y, (z1, zp), body, pm, 0.0010)
    _lbox(A, M + "/LowOut", (POCKET_X[1], BASE_X[1]), BASE_Y, (z1, zp), body, pm, 0.0008)
    _lbox(A, M + "/LowMid", POCKET_X, (-0.002, 0.002), (z1, zp), body, pm, 0.0006)
    for sgn in (1, -1):
        nm = "P" if sgn > 0 else "M"
        yr = (sgn * 0.021, sgn * 0.028) if sgn > 0 else (sgn * 0.028, sgn * 0.021)
        _lbox(A, M + f"/LowSide{nm}", POCKET_X, yr, (z1, zp), body, pm, 0.0006)
        yl = (sgn * LAND_Y[0], sgn * LAND_Y[1]) if sgn > 0 else (sgn * LAND_Y[1], sgn * LAND_Y[0])
        _lbox(A, M + f"/Land{nm}", (0.0, 0.052), yl, (seat, z1), body, pm, 0.0004)          # bearing land
        yrib = (sgn * RIB_Y[0], sgn * RIB_Y[1]) if sgn > 0 else (sgn * RIB_Y[1], sgn * RIB_Y[0])
        _lbox(A, M + f"/Rib{nm}", RIB_X, yrib, (seat + MOD_H - rb, seat + MOD_H - rb + RIB_H), face, pm, 0.0008)
        # The return web lies behind the slider. The nose runs in the
        # open channel between the module body and the ledge.
        lock = spec["locks"]
        ledge_z = (z1, seat + lock["ledge_height"])
        _lbox(A, M + "/Web" + nm, (-.002, .003), band(sgn, BASE_Y[1], lock["ledge_outer"]),
              ledge_z, body, pm, .0004)
        _lbox(A, M + "/Shoulder" + nm, (.003, .023), band(sgn, lock["ledge_inner"], lock["ledge_outer"]),
              ledge_z, face, pm, .0004)
        _lbox(A, M + "/RibRoot" + nm, RIB_X, band(sgn, BASE_Y[1], RIB_Y[0]),
              (seat + MOD_H - rb, seat + MOD_H - rb + RIB_H), body, pm, .0004)
        # the latch lip inside the pocket, and the web that ties it to the slab
        _flank_hull(A, M + f"/Lip{nm}", DOG_X, seat + LIP_LO, seat + LIP_HI, sgn * 0.004, seat, sgn, body, pm, y0=Y0_LIP)
        _lbox(A, M + f"/LipWeb{nm}", DOG_X, (sgn * 0.002, sgn * 0.006) if sgn > 0 else (sgn * 0.006, sgn * 0.002), (seat + LIP_HI, zp), body, pm, 0.0004)
    _lbox(A, M + "/Body", BASE_X, BASE_Y, (zp, seat + MOD_H), body, pm, 0.0015)
    A.box(M + "/Label", ((BASE_X[0] + BASE_X[1]) / 2, 0, seat + MOD_H - 0.0004), (0.040, 0.020, 0.001), face, .0003)
    A.box(M + "/Lever", (0.046, 0, seat + MOD_H - 0.0006), (0.014, 0.024, 0.0014), red, .0003)
    return {"module": M, "top_z": seat + MOD_H, "rib_underside_z": seat + MOD_H - rb}


def add_lights(A, spec):
    rects = [("HighBayA", (-0.2, 0.1, 2.9), (1.0, 1.0), 1500., 4700.), ("HighBayB", (1.0, 0.1, 2.9), (1.0, 1.0), 1500., 4700.),
             ("KeyFront", (1.8, -1.6, 2.0), (1.2, 0.9), 650., 5000.), ("RimBack", (-1.0, 0.8, 2.0), (0.8, 0.6), 350., 4200.)]
    return S.add_rect_lights(A, rects, (0.38, 0.0, 0.95), dome=(HDRI, 500., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Base/Lock" in p: return "socket_base_lock"
    if "/Base/Dog" in p: return "socket_base_latch"
    if "/Base/Body/Ear" in p: return "socket_base_ear"
    if "/Base/" in p: return "socket_base"
    if "/Mat" in p: return "rubber_mat"
    if "/Bench/" in p: return "bench"
    return None


def _handles(env):
    h = getattr(env, "_ysr", None)
    if h is None:
        from isaacsim.core.prims import SingleRigidPrim
        P = ROOT + "/Base"
        h = env._ysr = {"base": SingleRigidPrim(prim_path=P + "/Body", name="ysr_base"),
                        "dogP": SingleRigidPrim(prim_path=P + "/DogP", name="ysr_dogP"),
                        "lockP": SingleRigidPrim(prim_path=P + "/LockP", name="lock_plus"),
                        "lockM": SingleRigidPrim(prim_path=P + "/LockM", name="lock_minus"),
                        "dogM": SingleRigidPrim(prim_path=P + "/DogM", name="ysr_dogM"),
                        "module": SingleRigidPrim(prim_path=ROOT + "/Module", name="ysr_module"),
                        "ref": None, "max_rise": 0.0, "max_shift": 0.0, "max_tilt": 0.0}
    return h


def _pose(rp):
    p, q = rp.get_world_pose()
    return np.asarray(p, float), np.asarray(q, float)


def _tilt_deg(q):
    w, x, y, z = [float(v) for v in q]
    return float(np.degrees(2.0 * np.arcsin(min(1.0, float(np.hypot(x, y))))))


def extra_state(env):
    """Trajectory state for the verifier: the base must never rise, shift or tilt (P4), and the latch must end
    free (P5).  The dog joint coordinate is read as the link's y offset in the base frame, so no articulation
    view is needed.  None of this reaches the agent -- observe() exposes only privileged_observation."""
    h = _handles(env)
    bp, bq = _pose(h["base"])
    # the base's rise and shift must be read at a MATERIAL point, not at the prim origin: the origin sits 0.89 m
    # below the base's own material, so 0.8 deg of tilt alone reports as a 12 mm "shift" (measured, ysr_engage5).
    datum = np.array([0.021, 0.0, BENCH_Z], float)
    bref = bp + _rot(bq, datum)
    if h["ref"] is None:
        h["ref"] = (bref.copy(), bq.copy())
    r0, q0 = h["ref"]
    rise = float(bref[2] - r0[2]); shift = float(np.hypot(bref[0] - r0[0], bref[1] - r0[1])); tilt = _tilt_deg(bq) - _tilt_deg(q0)
    h["max_rise"] = max(h["max_rise"], rise); h["max_shift"] = max(h["max_shift"], shift)
    h["max_tilt"] = max(h["max_tilt"], abs(tilt))
    out = {"base_rise_mm": round(1000 * rise, 4), "base_rise_max_mm": round(1000 * h["max_rise"], 4),
           "base_shift_mm": round(1000 * shift, 4), "base_shift_max_mm": round(1000 * h["max_shift"], 4),
           "base_tilt_deg": round(tilt, 4), "base_tilt_max_deg": round(h["max_tilt"], 4),
           "base_datum_xyz": np.round(bref, 6).tolist(),
           "base_xyz": np.round(bp, 6).tolist(), "base_quat_wxyz": np.round(bq, 9).tolist()}
    a = math.radians(env.spec["base"]["yaw_deg"])
    for k, sgn in (("dogP", 1), ("dogM", -1)):
        dp, _ = _pose(h[k])
        dy = (dp - bp); q = float(-dy[0] * math.sin(a) + dy[1] * math.cos(a))      # local y offset of the link
        # both dogs read the same way: 0 = on the inboard stop (engaged, zero load), + = cammed outboard by a
        # rising lip.  Release needs TAN25*R_RELEASE = 0.70 mm of cam travel, so the trajectory maximum is the
        # positive evidence that the latch was WORKED rather than bypassed (P5).
        cam = 1000 * sgn * q
        out[k + "_cam_mm"] = round(cam, 4)
        h["max_cam"] = max(h.get("max_cam", 0.0), cam)
    lateral = _rot(bq, np.array([0., 1., 0.]))
    for name, sign in (("lockP", 1), ("lockM", -1)):
        pos, _ = _pose(h[name])
        out[name + "_mm"] = round(-1000 * sign * float((pos - bp) @ lateral), 4)
    out["dog_cam_max_mm"] = round(h.get("max_cam", 0.0), 4)
    # ---- landmarks.  Both free bodies are authored in world z under an Xform at z=0, so the rigid body's prim
    # origin sits ~0.94 m below its own material: a 1.9 deg roll swings the reported pos by 32 mm (measured).
    # Every position predicate therefore reads a landmark transformed out of the body pose, never pos itself.
    seat = float(env.spec["base"]["seat_z"]); mh = float(env.spec["module"]["height"])
    mp, mq = _pose(_handles(env)["module"])
    for nm, loc in (("mod_seat", (0.021, 0.0, seat)), ("mod_top", (0.021, 0.0, seat + mh)),
                    ("mod_landP", (0.026, 0.0245, seat)), ("mod_landM", (0.026, -0.0245, seat))):
        w = mp + _rot(mq, np.asarray(loc, float))
        out[nm + "_xyz"] = np.round(w, 6).tolist()
    bseat = bp + _rot(bq, np.asarray((0.021, 0.0, seat), float))
    out["base_seat_xyz"] = np.round(bseat, 6).tolist()
    lift = min(out["mod_landP_xyz"][2], out["mod_landM_xyz"][2]) - float(bseat[2])
    out["mod_lift_mm"] = round(1000 * lift, 4)
    h["max_lift"] = max(h.get("max_lift", -9.9), lift)
    out["mod_lift_max_mm"] = round(1000 * h["max_lift"], 4)
    out["mod_tilt_deg"] = round(_tilt_deg(mq) - _tilt_deg(bq), 4)
    # STANDOFF ON THE RISER, measured over the actual CONTACT rectangle: the module's x extent intersected with
    # the riser's narrower y extent.  Taking it at the bottom-face CENTRE instead makes the height criterion a
    # tilt criterion in disguise -- the module rests on a riser edge at |y| 22, so the centre sits 22*sin(theta)
    # below it, which is exactly the 0.611 mm measured at 1.591 deg.  Height and tilt must decouple.
    rt = float(env.spec["mat"]["top_z"]); ry = float(env.spec["mat"]["size"][1]) / 2.0
    zs = [float((mp + _rot(mq, np.array([0.021 + sx * 0.035, sy * ry, seat], float)))[2])
          for sx in (-1, 1) for sy in (-1, 1)]
    out["mod_bearing_above_riser_mm"] = round(1000.0 * (min(zs) - rt), 4)
    return out


def _rot(q, v):
    """Rotate v by the quaternion q = (w, x, y, z)."""
    w, x, y, z = [float(t) for t in q]
    u = np.array([x, y, z], float)
    return v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def hud(env):
    try:
        s = env.spec; st = env.part_state("module"); x = extra_state(env)
        return (f"Measured: module {1000 * (st['pos'][2] - (s['base']['seat_z'] + MOD_H / 2)):+.1f} mm above seated · "
                f"base rise {x['base_rise_mm']:+.2f} mm (max {x['base_rise_max_mm']:+.2f}, limit 2.00)")
    except Exception:
        return ""


def on_contact_wants(n0, n1):
    return False


def on_contact(env, n0, n1, points, friction=()):
    return


def privileged_observation(env):
    """Reported: the module's xy and yaw, its top-face height, the seat plane, the base's pose and published
    geometry, the ear plane, all read from the live bodies (the base is loose: its pose at the start is not enough).
    WITHHELD: how far the side rib's underside sits below the module's top face, and
    the dogs' preload.  The lever's vertical offset v is therefore not reported but IS measurable, by two guarded
    touches -- one on an ear cap, one on a rib underside -- which is the intended way to get it (FINDINGS 12b).
    The seat plane is published on purpose: it is the surface the module rests on, so every contact-reporting
    channel prints it anyway, and a hidden scalar must not live on a surface that public contact touches."""
    sp = env.spec; b = sp["base"]; m = sp["module"]; st = env.part_state("module")
    # the body's prim origin is ~0.94 m below its own material, so report a TRANSFORMED landmark: the centre of
    # the module's bottom face.  Reporting pos directly would swing the agent's xy by 32 mm per 1.9 deg of roll.
    seat = float(b["seat_z"]); bp, bq = _pose(_handles(env)["base"]); w, x, y, z = [float(v) for v in bq]
    mod_at = lambda *p: np.asarray(st["pos"], float) + _rot(np.asarray(st["quat_wxyz"], float), np.array(p, float))
    base_at = lambda *p: bp + _rot(bq, np.array(p, float))
    ctr = mod_at(0.021, 0.0, seat)
    base_yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return {"objects": {"module": {"bottom_center_z": round(float(ctr[2]), 6), "pos_xy": [round(float(ctr[0]), 5), round(float(ctr[1]), 5)],
                                   "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                                   "size_m": {"footprint": [0.070, 0.056], "height": MOD_H},
                                   "geometry_mm": {"side_rib": "6 wide (x) x 40 tall, one on each side face, x 10-16 from "
                                                               "the module's datum edge and y 34-50 from its centre (the y "
                                                               "band is given explicitly: it is not the module's 28 mm "
                                                               "half-width plus the 16 mm the rib stands proud).  The same "
                                                               "y band as the base's lug caps.  How far its UNDERSIDE sits "
                                                               "below the module's top face is NOT reported",
                                                   "latch_lip": "inside a pocket in the underside, 9-17 from the datum edge -- "
                                                                "the SAME span as the side rib, directly below it; the dog's "
                                                                "flank overlaps it by 1.5 vertically.  The pocket is closed on "
                                                                "every side but the bottom",
                                                   "bearing_land": "two 1.2 mm lands spanning 0-52 from the datum edge",
                                                   "blade_terminals": "flush with the underside, 30-42 from the datum edge"},
                                   "top_face_z": round(float(mod_at(0.021, 0.0, seat + MOD_H)[2]), 5),
                                   "note": "pos_xy = centre of the footprint, top_face_z = centre of the top face, both as "
                                           "they are now.  The module's top face and the seat plane "
                                           "it stands on are both reported; the rib's height above them is not."}},
            "fixtures": {"socket_base": {"datum_edge_xy": [round(float(v), 5) for v in base_at(0.0, 0.0, seat)[:2]],
                                         "yaw_deg": round(base_yaw, 3), "quat_wxyz": np.round(bq, 5).tolist(),
                                         "transport_locks_m": dict(sp["locks"]),
                                         "footprint_m": [0.070, 0.056],
                                         "ear_top_z": round(float(base_at(sum(EAR_X) / 2, 0.0, EAR_TOP)[2]), 5),
                                         "ear_band_mm": {"x_from_datum": [38, 53], "y_from_centre": [34, 50], "thickness": 25,
                                                         "cap": "1.5 mm plated cap, low friction"},
                                         "seat_plane_z": round(float(base_at(0.021, 0.0, seat)[2]), 5),
                                         "note": "The pose is the base's pose now, not at the start: datum_edge_xy and yaw_deg, "
                                                 "quat_wxyz, seat_plane_z (middle of the seat) and ear_top_z (midway between "
                                                 "the two lug caps) follow the base when it moves.  "
                                                 "NOT bolted down and NOT screwed to its backplate: it is a free body on the "
                                                 "bench, main body mass 0.50 kg. The two brass side buttons retract independent "
                                                 "square catches when pressed toward the centre. "
                                                 "the module covers the rest of its top; a 6 mm mounting tab reaches out to 86 "
                                                 "from the datum edge at bench level.  The module is held down by TWO spring-"
                                                 "loaded dogs in the seat, 9-17 mm from the datum edge (directly under the side "
                                                 "ribs), 25 deg flanks, 1.5 mm of vertical overlap on the module's lip; the dog "
                                                 "springs' preload is not reported.  Each dog RESTS on its own inboard stop, "
                                                 "touching the lip with no load; raising the lip cams it outboard, and 1.5 mm "
                                                 "of lift ends the overlap and frees the detent when the side locks are clear.  "
                                                 "The seat plane is 44 mm above the lug-cap plane and is reported."},
                         "rubber_mat": {"center_xy": [round(v, 5) for v in sp["mat"]["xy"]], "size_m": sp["mat"]["size"],
                                        "top_z": round(sp["mat"]["top_z"], 5), "kind": sp["mat"]["kind"],
                                        "note": "the module staging riser: 90 x 44 top, 55 mm proud of the bench.  The "
                                                "module overhangs it by 6 mm in y."},
                         "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
                         "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def public_inventory(open_set=True):
    """inventory.json: the tools at the station and their public metadata (open set: the stock fingers plus the
    printer). The jaw drive pushes with up to its force limit in EITHER direction, closing or opening."""
    return [
        {"id": "T00", "name": "stock fingers", "kind": "parallel_jaw",
         "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "finger_thickness": 15,
                         "further_up": "19 wide x 18 thick 12 mm above the tip, 21 x 24 from 35 mm above it on",
                         "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "notes": "Franka Hand, 0-80 mm opening; default end effector at episode start. The jaw drive pushes with up "
                  "to its force limit in either direction (closing or opening). A PRINTED finger_pair design mounts "
                  "on the finger carriage with its own y=0 on the gripping plane, so world |y| = half the jaw "
                  "opening + local y."},
        {"id": "printer", "name": "3D printer", "kind": "printer",
         "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ (once "
                 "per design, 60 s charged to the episode clock, at most 3 prints per episode) and mounts it",
         "notes": "mounts finger_pair / flange_tool, materials PA12 / TPU95A; see the workspace's printer notes"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a real cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform.

    Two close-ups, not one, and they cannot be merged: the ear caps read as a pair only down the +x axis, where the
    ribs on the +-y faces go edge-on, and the ribs resolve only obliquely, where the far ear is hidden. One view
    would drop either the premise or the feature that carries the hidden scalar."""
    px, py = ORIGIN; seat = EAR_TOP + RISER_C              # the nominal place, not this seed's; wide enough for +-20 mm, +-6 deg
    return {
        "overview": MAIN_CAM,
        "assembly": ((px + 0.15, py - 0.17, seat + MOD_H + 0.09), (px + 0.02, py, seat + 0.04), 24.0),
        "ear": ((px + 0.235, py + 0.005, EAR_TOP + 0.085), (px + 0.045, py, EAR_TOP + 0.014), 24.0),
    }
