"""One-arm PC service bench. Geometry is in metres, with z up."""
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "upgrade-the-desktop-pc"
TITLE = "Desktop PC upgrade: side panel, graphics card and SSD"
GOAL = "Install the SSD and replacement graphics card, park the old card in the red tray and close the case."
LEVEL = "hard"
ROOT = S.ROOT
MECH = ROOT + "/Mech"
CLAMP_J = MECH + "/PanelClamp"
PARTS = {k: ROOT + "/" + k.title().replace("_","") for k in ("cover","old_card","new_card","ssd","latch")}
SEALABLE = {k: k == "cover" for k in PARTS}
DECLARED_JOINTS = [MECH + "/"]
TOOL_NAMES = {"T00": "stock fingers"}
FAST_CONTACTS = IK_SMOOTH = True
BT = 0.78
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.32,-0.80,1.63),(0.37,0.01,0.85),26.0)
PIP_OFF, PIP_FOCAL = (0.012,-0.068,0.204), 34.0
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
REST_AREA = (0.46,0.405)
BIN_IN, BIN_WALL, BIN_H, BIN_FLOOR = (0.180,0.193),0.004,0.038,0.004
BOARD_TOP = 0.012
CARD_L, CARD_W, CARD_H = 0.150,0.034,0.100
TONGUE_X, TONGUE_DEPTH = -0.014,0.014
SSD_L, SSD_W, SSD_T = 0.080,0.022,0.0035
SSD_ANGLE = 22.5
# The gold edge engages anywhere within SEAT_REACH of its seat and is drawn to within SEAT_PLAY of it (the verifier allows 2 mm).
SEAT_REACH, SEAT_DEEP, SEAT_PLAY, SEAT_SQUARE = 0.0020, 0.00075, 0.0013, 3.0
NODE = (0.260, 0.360, 0.135)                  # outer x, y, tall
WALL, NFLOOR = 0.004, 0.004
COVER = (0.250, 0.350, 0.003)
# The recess is only RECESS deep and its sides are 45 deg slopes, PLAY from the cover's edges at the bottom: one call of the
# robot moves the hand up to 1 mm sideways, and against an upright wall that broke the vacuum seal in a lift by small steps.
# PLAY x 1.41 < 2 mm < PLAY + RECESS: a cover in the recess is within the closing tolerance, one lying on the rim is not.
RECESS, PLAY = 0.0012, 0.0013
COVER_MASS, COVER_MU = 0.33, 0.35             # aluminium composite sheet (3.8 kg/m2): held off its middle, the far edge must not hang onto the ledge
LEDGE_W, LEDGE_T = 0.006, 0.003
LABEL = (0.060, 0.025)                        # paper label on the cover
SCREW_X = 0.116                               # the captive screws at (+-SCREW_X, 0)
NOTCH_X, NOTCH_Y = 0.107, 0.0085              # the cover's open notches round them: from this |x| out, this half width
HEAD_R, HEAD_H = 0.0050, 0.005                # slotted cheese head
HEAD_TOP = COVER[2] - RECESS - 0.0005         # its top above the rim: 0.5 mm below the cover's top (it also stops the cover from being slid off)
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
LOOSE_DEG, TIGHT_DEG = 86.0, 12.0
SEAT_TOL = {"xy_mm": 2.0, "z_mm": 0.8, "tilt_deg": 1.0, "yaw_deg": 2.0}
def _qz(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = [float(v) for v in q]
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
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
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


def _poly(r, n):
    return [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)] for k in range(n)]


def _solid(A, path, lo, hi, look, pm, bevel=.0005, offset=.0005):
    """A box from lo to hi: a visual (bevelled) and an exact collider named <path>Col."""
    c, s = tuple((a + b) / 2 for a, b in zip(lo, hi)), tuple(b - a for a, b in zip(lo, hi))
    A.box(path, c, s, look, bevel)
    A.collider_box(path + "Col", c, s, pm, offset)
    return path + "Col"


def _hull(A, path, pts, look, pm, offset=.0003):
    """A convex hull that is seen and collides."""
    h = A.hull(path, np.asarray(pts, float), look); A.make_collider(h, pm, offset)
    return path

def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    UsdGeom.Scope.Define(A.stage, MECH)
    add_node(A, spec); add_slot(A, spec); add_ssd(A, spec); add_bench_parts(A, spec)
    add_screws(A, spec); add_cover(A, spec)
    return info

def add_node(A, spec):
    """Fixed case, panel ledge, sloping rim, cam posts and motherboard."""
    nx, ny = spec["node"]["center_xy"]; X, Y, H = NODE; P = ROOT + "/Node"
    A.xform(P, (nx, ny, BT))
    steel = A.mat("NodeSteel", (.42, .44, .47), .42, .55); dark = A.mat("NodeDark", (.10, .11, .12), .5, .3); pm = A.pmat("node", .35, .30)
    ix, iy = X / 2 - WALL, Y / 2 - WALL
    _solid(A, P + "/Floor", (-X / 2, -Y / 2, 0), (X / 2, Y / 2, NFLOOR), steel, pm)
    z1 = H - RECESS; zw = z1 - 0.0001; z0 = z1 - LEDGE_T; nh = 0.008                  # the walls end a hair below the ledge: no seam to catch on
    for n, lo, hi in [("WallXn", (-X / 2, -Y / 2, NFLOOR), (-ix, Y / 2, zw)), ("WallXp", (ix, -Y / 2, NFLOOR), (X / 2, Y / 2, zw)), ("WallYp", (-ix, iy, NFLOOR), (ix, Y / 2, zw)),
                      ("WallYn", (-ix, -Y / 2, NFLOOR), (ix,-iy,zw))]:
        _solid(A, P + "/" + n, lo, hi, steel, pm, .0002)
    lip = A.pmat("rim_trim", .15, .12, combine="min"); trim = A.mat("RimTrim", (.13, .14, .16), .4, .2)
    for n, ax, half, run in (("LipX", 0, X / 2, Y / 2), ("LipY", 1, Y / 2, COVER[0] / 2 + PLAY + RECESS + 0.001)):      # 45 deg inside, flat on top
        foot = COVER[ax] / 2 + PLAY - 0.0001; sec = ((foot, zw), (foot + H - zw, H), (half, H), (half, zw))
        for s in (-1, 1):
            pts = [[s * u, v, z] if ax == 0 else [v, s * u, z] for u, z in sec for v in (-run, run)]
            _hull(A, P + f"/{n}{'np'[(s + 1) // 2]}", pts, trim, lip)
    # the ledge, open round the screws
    for n, lo, hi in [("LedgeYp", (-ix, iy - LEDGE_W, z0), (ix, iy, z1)), ("LedgeYn", (-ix, -iy, z0), (ix, -iy + LEDGE_W, z1))] + \
            [(f"LedgeX{a}{b}", (min(s * ix, s * (ix - LEDGE_W)), lo_, z0), (max(s * ix, s * (ix - LEDGE_W)), hi_, z1))
             for a, s in (("n", -1), ("p", 1)) for b, lo_, hi_ in (("a", -iy + LEDGE_W, -nh), ("b", nh, iy - LEDGE_W))]:
        _solid(A, P + "/" + n, lo, hi, dark, pm, .0003)
    for k, s in enumerate((-1, 1)):
        _solid(A, P + f"/Post{k}", (s * SCREW_X - 0.007, -0.007, NFLOOR), (s * SCREW_X + 0.007, 0.007, H + HEAD_TOP - HEAD_H - 0.001), dark, pm)
    pcb = A.mat("BoardGreen", (.04, .22, .11), .45, .1)
    _solid(A, P + "/Board", (-0.107, -0.150, NFLOOR), (0.107, 0.174, BOARD_TOP), pcb, pm)

def add_bench_parts(A, spec):
    pm = A.pmat("bench_parts", .6, .5)
    b = spec["bin"]; P = ROOT + "/RedBin"; A.xform(P, (*b["center_xy"], BT)); red = A.mat("BinRed", (.62, .10, .07), .5, .1); ix, iy = BIN_IN[0] / 2, BIN_IN[1] / 2; w = BIN_WALL
    for n, lo, hi in (("Floor", (-ix - w, -iy - w, 0), (ix + w, iy + w, BIN_FLOOR)), ("Xn", (-ix - w, -iy - w, 0), (-ix, iy + w, BIN_H)), ("Xp", (ix, -iy - w, 0), (ix + w, iy + w, BIN_H)),
                      ("Yn", (-ix, -iy - w, 0), (ix, -iy, BIN_H)), ("Yp", (-ix, iy, 0), (ix, iy + w, BIN_H))):
        _solid(A, P + "/" + n, lo, hi, red, pm, .001)
    tape = A.mat("RestTape", (.90, .70, .05), .6); rx, ry = REST_AREA; hx, hy = COVER[0] / 2 + 0.015, COVER[1] / 2 + 0.015
    for n, c, s in (("N", (rx, ry + hy), (2 * hx + 0.012, 0.012)), ("S", (rx, ry - hy), (2 * hx + 0.012, 0.012)), ("E", (rx + hx, ry), (0.012, 2 * hy)), ("W", (rx - hx, ry), (0.012, 2 * hy))):
        A.box(ROOT + "/TapeArea/" + n, (*c, BT + 0.0003), (*s, 0.0006), tape, .0001)

def add_screws(A, spec):
    """Two slotted captive screws, each the link of a fixed-base articulation: a revolute joint (z) whose drive (stiffness 0,
    damping, capped torque) is the thread's Coulomb friction, with a one-sided stop at the seat."""
    st = A.stage; sc = spec["screws"]; steel = A.mat("ScrewBlack", (.62, .60, .55), .35, .8); pm = A.pmat("screw_steel", .35, .30); zt = sc["head_top_z"]
    for k, (sx, sy) in enumerate(sc["xy"]):
        PM = MECH + f"/Screw{k}"; PL = PM + "/Head"; hy = sc["slot_yaw_deg"][k]; bz = zt - HEAD_H - 0.004
        root = UsdGeom.Xform.Define(st, PM); UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
        pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
        pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
        base = A.xform(PM + "/Base", (sx, sy, bz)).GetPrim(); UsdPhysics.RigidBodyAPI.Apply(base)
        mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
        fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([PM + "/Base"])
        fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(sx), float(sy), float(bz))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        hp = S.rigid(A, PL, (sx, sy, zt), hy, SCREW_MASS)                       # the head's yaw = its slot's (slot along local y)
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        w2, wc = SLOT_W / 2, SLOT_W / 2 + SLOT_CH
        for side in (-1, 1):                                                    # two half cheeses beside the slot, chamfered at its mouth
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            lo = [[side * w2, s * math.sqrt(HEAD_R ** 2 - w2 ** 2)] for s in (-1, 1)] + [p for p in arc if abs(p[0]) >= w2]
            hi = [[side * wc, s * math.sqrt(HEAD_R ** 2 - wc ** 2)] for s in (-1, 1)] + [p for p in arc if abs(p[0]) >= wc]
            _hull(A, PL + f"/Half{side + 1}", [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi], steel, pm)
        _hull(A, PL + "/SlotFloor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], A.mat("SlotDark", (.02, .02, .02), .7), pm)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread"); jt.CreateBody0Rel().SetTargets([PM + "/Base"]); jt.CreateBody1Rel().SetTargets([PL])
        jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, HEAD_H + 0.004)); jt.CreateLocalRot0Attr().Set(_qz(hy))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        lo, hi = (-0.3, 90.5) if sc["thread_hand"][k] == "right" else (-90.5, 0.3)
        jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)                # seated: no turning the tightening way
        dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular"); dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0)
        dr.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); dr.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)

def add_cover(A, spec):
    """The cover: a flat plate (a rigid body, origin = its middle) with an open notch round each screw and a paper label (a
    collider named Label: the platform's seal check fails on it)."""
    c = spec["cover"]; PC = PARTS["cover"]; hx, hy, hz = (v / 2 for v in COVER)
    prim = S.rigid(A, PC, tuple(c["seat_xyz"]), 0.0, COVER_MASS); PhysxSchema.PhysxRigidBodyAPI(prim).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("cover_steel", COVER_MU, COVER_MU - .05); look = A.mat("CoverSteel", (.66, .68, .71), .32, .85)
    _solid(A, PC + "/Core", (-NOTCH_X, -hy, -hz), (NOTCH_X, hy, hz), look, pm, .0001, .0003)
    for k, (x0, x1) in enumerate(((-hx, -NOTCH_X), (NOTCH_X, hx))):
        for n, y0, y1 in (("a", -hy, -NOTCH_Y), ("b", NOTCH_Y, hy)):
            _solid(A, PC + f"/Side{k}{n}", (x0, y0, -hz), (x1, y1, hz), look, pm, .0001, .0003)
    lx, ly = c["label"]["local_xy"]; w, d = LABEL
    A.make_collider(A.box(PC + "/Label", (lx, ly, hz + 0.0001), (w, d, 0.0002), A.mat("LabelPaper", (.93, .92, .86), .9), .00005), A.pmat("paper", .5, .45), .0002)
    ink = A.mat("LabelInk", (.1, .1, .12), .8)
    for i in range(4):
        A.box(PC + f"/Ink{i}", (lx - 0.004, ly + 0.0075 - 0.005 * i, hz + 0.00022), (w * (0.6 if i else 0.75), 0.0016, 0.00002), ink, .00001)


def _joint(stage, path, body, pos, rot, locked=(), limits=None, enabled=True, collide=True, pos1=(0.0, 0.0, 0.0)):
    """A D6 joint world -> body at the world pose (pos, rot): locked axes, limited axes {axis: (low, high)}."""
    j = UsdPhysics.Joint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)]); p = j.GetPrim()
    for ax in locked:
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    for ax, (lo, hi) in (limits or {}).items():
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(float(lo)); la.CreateHighAttr(float(hi))
    PhysxSchema.PhysxJointAPI.Apply(p)
    j.CreateLocalPos0Attr(Gf.Vec3f(*[float(v) for v in pos])); j.CreateLocalRot0Attr(rot)
    j.CreateLocalPos1Attr(Gf.Vec3f(*pos1)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateCollisionEnabledAttr(collide); j.CreateJointEnabledAttr(enabled)
    return j


def _fixed(stage, path, body, pos, quat):
    j = UsdPhysics.FixedJoint.Define(stage, path); j.CreateBody1Rel().SetTargets([Sdf.Path(body)])
    q = quat if isinstance(quat, Gf.Quatf) else Gf.Quatf(*[float(v) for v in quat])
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos])); j.CreateLocalRot0Attr().Set(q)
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return j


def _spring(j, k, d, target):
    dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "transZ"); dr.CreateTypeAttr("force")
    dr.CreateStiffnessAttr(float(k)); dr.CreateDampingAttr(float(d)); dr.CreateTargetPositionAttr(float(target))


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


def cover_geom(spec, st):
    """The cover from its seat: mm sideways and up, tilt and yaw (deg, either way round)."""
    p = np.asarray(st["pos"], float); s = spec["cover"]["seat_xyz"]; dy = (_yaw(st["quat_wxyz"]) + 90.0) % 180.0 - 90.0
    return {"xy_mm": 1000 * math.hypot(p[0] - s[0], p[1] - s[1]), "z_mm": 1000 * float(p[2] - s[2]), "tilt_deg": _tilt(_R(st["quat_wxyz"])), "yaw_deg": abs(dy)}


def cover_seated(g):
    return all(abs(g[k]) <= SEAT_TOL[k] for k in SEAT_TOL)


def hand_sign(spec, k):
    """+1: right-hand screw (loosens counter-clockwise from above), -1: left-hand."""
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _change(env, st, path, what):
    st["changes"].append({"joint": path, "change": what, "t": round(float(env.world.current_time), 4)})


def _enable(env, st, path, on, why):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on)); _change(env, st, path, f"jointEnabled -> {bool(on)} ({why})")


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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]

def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    def xy(x,y,delta=.012):
        return np.round(np.array([x,y])+rng.uniform(-delta,delta,2),5).tolist()
    nx,ny = xy(.46,0)
    rim, board = BT+NODE[2], BT+BOARD_TOP
    seat = [nx,ny,board+.005]
    stand = xy(.28,-.30)
    tray = xy(.47,-.31)
    return {"seed":int(seed),"task":TASK_ID,"worktop_z":BT,"robot_base":[0,0,BT+.008],"clear_top_z":rim+.005,
            "node":{"center_xy":[nx,ny],"outer":list(NODE),"rim_z":rim,"board_top_z":board},
            "cover":{"seat_xyz":[nx,ny,rim-RECESS+COVER[2]/2],"rest_xy":list(REST_AREA),
                     "label":{"local_xy":xy(0,0,.023),"size":list(LABEL)}},
            "screws":{"xy":[[nx+s*SCREW_X,ny] for s in (-1,1)],"head_top_z":rim+HEAD_TOP,
                      "slot_yaw_deg":rng.uniform(-65,65,2).tolist(),"friction_torque_Nm":float(rng.uniform(.35,.50)),
                      "thread_hand":rng.choice(["right","left"],2).tolist()},
            "slot":{"seat_xyz":seat,"yaw_deg":90,"mouth_z":seat[2]+.008},
            "latch_xyz":[nx+.023,ny+.061,seat[2]+.040],
            "stand_xyz":[*stand,BT+.005],"ssd_tray_xyz":[*tray,BT+.009],
            "ssd_socket_xyz":[nx+.006,ny-.049,board+.0045],
            "bin":{"center_xy":xy(.17,.30),"inner":list(BIN_IN),"floor_z":BT+BIN_FLOOR,"rim_z":BT+BIN_H},
            "station":{"center_xy":[-.02,-.60],"top_z":BT+.32,"opening":[.25,.15],"depth":.27},
            "forces":{"latch":float(rng.uniform(4,8)),"unplug":float(rng.uniform(15,30)),
                      "insert":float(rng.uniform(12,23)),"clip":float(rng.uniform(3,6))},
            "hidden":["forces","screws.thread_hand","screws.friction_torque_Nm","cover.label.local_xy"]}


def block(A,path,center,size,look,pm,offset=.0003):
    p,sz=np.array(center),np.array(size)
    _solid(A,path,p-sz/2,p+sz/2,look,pm,min(.0005,min(size)/5),offset)


def add_slot(A,sp):
    x,y,z=sp["slot"]["seat_xyz"]
    pm=A.pmat("slot_polymer",.28,.22)
    black=A.mat("SlotBlack",(.034,.036,.041),.55)
    blue=A.mat("CarrierBlue",(.09,.22,.40),.55)
    metal=A.mat("SinkAlloy",(.47,.52,.55),.32,.8)
    gold=A.mat("GoldContacts",(.82,.60,.19),.30,.80)
    pcb=A.mat("GraphitePCB",(.05,.13,.12),.53)
    for group,(cx,cy,cz),look in (("Slot",(x,y,z),black),("Stand",sp["stand_xyz"],blue)):
        path=ROOT+"/"+group
        # A chamfered connector guides the 1.6 mm tongue over its last 8 mm.
        A.xform(path,(cx+TONGUE_X,cy,cz))
        block(A,path+"/Floor",(0,0,-.0025),(.017,.127,.005),look,pm)   # 0.5 mm beside the seated SSD, which lies lower
        for side in (-1,1):
            lo,hi=sorted((side*.0018,side*.006))
            A.make_collider(A.chamfered_bar(path+f"/Rail{side+1}",(lo,-.063,0),(hi,.063,.008),0,-side,.0015,True,look),pm,.0003)
        if group=="Stand":
            for side in (-1,1):
                block(A,path+f"/Foot{side+1}",(-TONGUE_X,side*.067,.00695),(.045,.009,.0139),look,pm)
    for i,(part,pose) in enumerate((("old_card",(x,y,z)),("new_card",sp["stand_xyz"]))):
        G=PARTS[part]
        S.rigid(A,G,pose,0,.32)
        pg=A.pmat("card_shroud",.88,.80)
        mark=A.mat("ServiceMark"+str(i),(.8,.075,.045) if i==0 else (.12,.75,.20),.45)
        block(A,G+"/Contacts",(TONGUE_X,0,.007),(.0016,.117,.014),gold,pg)
        block(A,G+"/Body",(0,0,.057),(CARD_W,CARD_L,.086),A.mat("Shroud",(.083,.091,.104),.42,.35),pg)
        A.box(G+"/Stripe",(0,0,.10005),(.012,.124,.0001),mark,.00004)
        for j,dy in enumerate((-.038,.038)):
            A.prism(G+f"/Fan{j}",(.0171,dy,.058),.033,.0002,black,40,axis="X")
            A.prism(G+f"/Hub{j}",(.0173,dy,.058),.010,.0002,metal,24,axis="X")
    # The bracket feet support the shroud opposite its offset tongue after unlatching.
    # Both are outside the SSD pocket and leave the extraction axis free.
    for side in (-1,1):
        block(A,ROOT+f"/Slot/ShroudRest{side+1}",(.022,side*.067,.00685),(.009,.010,.0137),black,pm)
    # The guards stand above the GPU with just 7 mm of space for each gripping blade.
    for side in (-1,1):
        for j,(lo,hi,gap) in enumerate(((-.078,.041,.007),(.041,.078,.012 if side==1 else .007))):
            face=x+side*(CARD_W/2+gap); cx=face+side*.011
            height=.101
            P=ROOT+f"/Coolers/S{side+1}B{j}"
            block(A,P,(cx,y+(lo+hi)/2,z+.051),(.022,hi-lo,height),metal,pm)
            for n in range(6):
                A.box(P+f"Fin{n}",(cx,y+lo+(hi-lo)*(n+.5)/6,z+.1016),(.021,.0015,.00025),black,.00005)
    lx,ly,lz=sp["latch_xyz"]
    lp=S.rigid(A,PARTS["latch"],(lx,ly,lz),0,.018)
    # The collider is .2 mm smaller all round, with a rest offset of .2 mm: it is felt where it is drawn. A narrow flat pin never
    # enters the box then; when it did, by some hundredths of a millimetre, the solver threw it sideways with up to 60 N.
    A.box(PARTS["latch"]+"/Button",(0,0,-.002),(.009,.013,.004),A.mat("LatchIvory",(.87,.84,.68),.55),.0005)
    face=A.collider_box(PARTS["latch"]+"/ButtonCol",(0,0,-.002),(.0086,.0126,.0036),pm,.001)
    PhysxSchema.PhysxCollisionAPI(face).GetRestOffsetAttr().Set(.0002)
    # The insulating guide has a small inspection opening above the recessed button.
    block(A,ROOT+"/Coolers/LatchGuide",(lx+.006,ly,lz+.025),(.005,.017,.003),black,pm)
    # Visible board furniture and stamped ventilation slots in the case wall.
    for j in range(5):
        for sign in (-1,1):
            block(A,ROOT+f"/Modules/RAM{j}S{sign+1}",(x+sign*(.061+.006*j),y-.024,BT+.026),(.0028,.110,.028),pcb,pm)
    for j in range(9):
        A.box(ROOT+f"/Node/Vent{j}",(.1301,-.062+.014*j,.072),(.0003,.005,.044),black,.0001)
    A.box(ROOT+"/Node/IOPlate",(.13015,-.118,.070),(.0004,.048,.075),metal,.0001)
    for j in range(3):
        A.box(ROOT+f"/Node/Port{j}",(.13045,-.118,.050+.016*j),(.0003,.021,.008),black,.0001)
    # Coordinates are local to the red tray. Narrow feet support the shroud on either side of the tongue.
    for side in (-1,1):
        block(A,ROOT+f"/RedBin/Rest{side+1}",(0,side*.067,.012),(.048,.009,.016),blue,pm)
        for edge in (-1,1):
            block(A,ROOT+f"/RedBin/Cheek{side+1}_{edge+1}",(edge*.022,side*.067,.024),(.005,.009,.025),blue,pm)


def add_ssd(A,sp):
    pm=A.pmat("ssd_substrate",.65,.57)
    tray=A.mat("SSDTray",(.12,.27,.38),.65)
    black=A.mat("SSDPackage",(.058,.065,.073),.45)
    gold=A.mat("SSDPads",(.88,.68,.26),.32,.75)
    x,y,z=sp["ssd_tray_xyz"]
    G=PARTS["ssd"]
    prim=S.rigid(A,G,(x,y,z),0,.017)
    # Local +y runs from the connector nose to the notched tail.
    UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(SSD_ANGLE,0,0))
    block(A,G+"/PCB",(0,SSD_L/2,0),(SSD_W,SSD_L,SSD_T),A.mat("SSDGreen",(.035,.25,.12),.52),pm)
    for j in range(3):
        A.box(G+f"/Flash{j}",(0,.024+.018*j,.0018),(.014,.012,.00015),black,.00006)
    for j in range(10):
        A.box(G+f"/Pad{j}",(-.009+.002*j,.002,.0018),(.0012,.0038,.0001),gold,.00003)
    P=ROOT+"/SSDTray"
    angle=math.radians(SSD_ANGLE)
    # The tray supports the two ends. The middle is open below both board edges.
    for j,(a,b) in enumerate(((0,.014),(.063,.081))):
        pts=[[x+dx,y+t*math.cos(angle)+.00175*math.sin(angle),h] for dx in (-.007,.007) for t in (a,b)
             for h in (BT,z+t*math.sin(angle)-.00175*math.cos(angle)-.00015)]
        _hull(A,P+f"/Saddle{j}",pts,tray,pm)
    block(A,P+"/Toe",(x,y-.0025,z-.001),(.032,.004,.009),tray,pm)
    sx,sy,sz=sp["ssd_socket_xyz"]
    P=ROOT+"/M2"
    block(A,P+"/SocketBack",(sx,sy-.0044,sz),(.029,.006,.008),black,pm)
    for side in (-1,1):
        block(A,P+f"/Guide{side+1}",(sx+side*.0128,sy+.002,sz),(.002,.008,.007),black,pm)
    # The connector's lower lip carries the gold edge at seat height, so that a board lowered to a stop is level with the
    # contacts and slides in without a step up to the black block. 0.1 mm of air under the flat board.
    sec=((-.0015,-.0045),(-.0015,-.00185),(.0062,-.00185),(.0088,-.0045))
    _hull(A,P+"/Lip",[[sx+dx,sy+u,sz+v] for u,v in sec for dx in (-.0117,.0117)],black,A.pmat("socket_lip",.15,.12,combine="min"))
    block(A,P+"/Standoff",(sx,sy+.075,sz-.0033),(.013,.011,.003),gold,pm)
    A.box(P+"/ClipLip",(sx,sy+.0807,sz+.00265),(.008,.006,.0016),tray,.0002)
    block(A,P+"/ClipFoot",(sx,sy+.084,sz-.001),(.008,.004,.006),tray,pm)


def post_build(H,sp):
    stage=H["stage"]; seat=sp["slot"]["seat_xyz"]
    _fixed(stage,CLAMP_J,PARTS["cover"],sp["cover"]["seat_xyz"],_qz(0))
    _fixed(stage,MECH+"/OldLatch",PARTS["old_card"],seat,_qz(0))
    # Drive friction only in the extraction direction. The close-fitting connector binds if rolled.
    slide=_joint(stage,MECH+"/SlotFriction",PARTS["old_card"],seat,_qz(0),enabled=False)
    dr=UsdPhysics.DriveAPI.Apply(slide.GetPrim(),"transZ")
    dr.CreateStiffnessAttr(0.); dr.CreateDampingAttr(1e4); dr.CreateMaxForceAttr(sp["forces"]["unplug"])
    btn=_joint(stage,MECH+"/LatchSlide",PARTS["latch"],sp["latch_xyz"],_qz(0),
               locked=("rotX","rotY","rotZ","transX","transY"),limits={"transZ":(-.0035,0.)})
    _spring(btn,sp["forces"]["latch"]/.002,4.,0.)
    spring=_joint(stage,MECH+"/NewContacts",PARTS["new_card"],seat,_qz(0),enabled=False)
    _spring(spring,sp["forces"]["insert"]/.0045,18.,.0045)
    hinge=UsdPhysics.RevoluteJoint.Define(stage,MECH+"/M2Socket")
    hinge.CreateBody1Rel().SetTargets([PARTS["ssd"]]); hinge.CreateAxisAttr("X")
    hinge.CreateLocalPos0Attr(Gf.Vec3f(*sp["ssd_socket_xyz"])); hinge.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    hinge.CreateLowerLimitAttr(-1.); hinge.CreateUpperLimitAttr(26.); hinge.CreateJointEnabledAttr(False)
    drive=UsdPhysics.DriveAPI.Apply(hinge.GetPrim(),"angular")
    drive.CreateStiffnessAttr(sp["forces"]["clip"]*.075/SSD_ANGLE); drive.CreateDampingAttr(.0007)
    drive.CreateTargetPositionAttr(SSD_ANGLE)
    return {"mechanisms":MECH}


def name_of(p):
    # No name contains a part's name: the guarded move looks for the held part's name inside the contact names.
    if "/Mech/Screw" in p: return "screw"+p.split("/Mech/Screw")[1][0]
    for key,name in (("Node","case"),("Coolers","cooler"),("M2","m2 socket"),("Slot","slot"),("Bench","bench"),
                     ("RedBin","red tray"),("Stand","card stand"),("SSDTray","m2 tray")):
        if "/"+key+"/" in p: return name
    return None


def _st(env):
    if not hasattr(env,"_desktop"):
        from isaacsim.core.prims import SingleRigidPrim
        heads=[]
        for k in range(2):
            h=SingleRigidPrim(prim_path=MECH+f"/Screw{k}/Head",name=f"fastener{k}"); h.initialize(); heads.append(h)
        env._desktop={"heads":heads,"prev":[_yaw(h.get_world_pose()[1]) for h in heads],"acc":[0.,0.],
                      "clamp":CLAMP_J,"clamped":True,"opened":False,"n_clamp":0,
                      "released":False,"button_caught":False,"old_out":False,"insert":False,"home":False,"socket":False,"edge":None,"clip":False,"changes":[]}
    return env._desktop


def update_cover(env,st,sp):
    for k,h in enumerate(st["heads"]):
        y=_yaw(h.get_world_pose()[1])
        st["acc"][k]+=(y-st["prev"][k]+180.)%360.-180.; st["prev"][k]=y
    a=[hand_sign(sp,k)*st["acc"][k] for k in range(2)]
    c=env.part_state("cover"); g=cover_geom(sp,c)
    if st["clamped"] and min(a)>=LOOSE_DEG:
        _enable(env,st,st["clamp"],False,"quarter turns open")
        st["clamped"]=False; st["opened"]=True
        env.event("cover_released",label="Both cam fasteners are open")
    elif not st["clamped"] and max(a)<=TIGHT_DEG and cover_seated(g):
        st["n_clamp"]+=1; st["clamp"]=CLAMP_J+str(st["n_clamp"])
        _fixed(env.stage,st["clamp"],PARTS["cover"],c["pos"],c["quat_wxyz"])
        _change(env,st,st["clamp"],"seated, both cams closed"); st["clamped"]=True
        env.event("cover_held",label="Panel secured")
    return a,g


def update_cards(env,st,sp):
    p=env.part_state("old_card"); n=env.part_state("new_card"); seat=np.array(sp["slot"]["seat_xyz"])
    old=np.array(p["pos"])-seat; new=np.array(n["pos"])-seat
    button=env.part_state("latch")
    depth=sp["latch_xyz"][2]-button["pos"][2]
    dr=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"/LatchSlide"),"transZ")
    if not st["released"] and depth>=.002:
        _enable(env,st,MECH+"/OldLatch",False,"button over centre")
        _enable(env,st,MECH+"/SlotFriction",True,"connector grip")
        dr.GetTargetPositionAttr().Set(-.0035); st["released"]=True
        env.event("latch_down",label="The retention latch clicks down")
    if st["released"] and not st["old_out"]:
        tilt=_tilt(_R(p["quat_wxyz"]))
        grip=sp["forces"]["unplug"] if tilt<8 else 200.
        slide=UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH+"/SlotFriction"),"transZ")
        slide.GetMaxForceAttr().Set(grip)
        if old[2]>.011:
            _enable(env,st,MECH+"/SlotFriction",False,"gold fingers clear")
            st["old_out"]=True; env.event("card_out",label="Old card clear of the slot")
    tilt=_tilt(_R(n["quat_wxyz"])); yaw=abs(_yaw(n["quat_wxyz"]))
    if st["old_out"] and not st["home"]:
        near=max(abs(new[:2]))<.002 and tilt<4 and yaw<3
        want=bool(near and new[2]<.00465); was=st["insert"]
        if want!=st["insert"]:
            _enable(env,st,MECH+"/NewContacts",want,"card on connector contacts" if want else "contacts clear")
            st["insert"]=want
        # Pressed home against the contacts: a card that only fell between two samples has not met them yet.
        if was and near and abs(new[2])<.0005 and tilt<2 and yaw<1.8:
            _enable(env,st,MECH+"/NewContacts",False,"replacement seated")
            _fixed(env.stage,MECH+"/NewLatch",PARTS["new_card"],n["pos"],n["quat_wxyz"])
            _change(env,st,MECH+"/NewLatch","latched"); st["home"]=True
            dr.GetTargetPositionAttr().Set(0.)
            env.event("card_home",label="Replacement card latched")
    if st["home"] and not st["button_caught"] and abs(depth)<.00010:
        # The returning button enters its upper detent only after the card catches.
        _enable(env,st,MECH+"/LatchSlide",False,"button reached the upper detent")
        _fixed(env.stage,MECH+"/ButtonDetent",PARTS["latch"],button["pos"],button["quat_wxyz"])
        _change(env,st,MECH+"/ButtonDetent","retention button caught at its upper stop")
        st["button_caught"]=True
    return depth,new,tilt


def update_ssd(env,st,sp):
    s=env.part_state("ssd"); R=_R(s["quat_wxyz"]); d=np.array(s["pos"])-sp["ssd_socket_xyz"]
    angle=math.degrees(math.atan2(R[2,1],R[1,1]))
    off=float(np.linalg.norm(d)); yaw=_yaw(s["quat_wxyz"]); was=st["edge"]; st["edge"]=d
    slow=was is not None and np.linalg.norm(d-was)<.0002                          # by its path: a squeezed board reports a false velocity
    # A moving edge slides on towards the seat; one that stops anywhere within reach of it engages there.
    if not st["socket"] and off<=(SEAT_REACH if slow else SEAT_DEEP) and 20<=angle<=25 and abs(yaw)<SEAT_SQUARE and abs(R[2,0])<math.sin(math.radians(SEAT_SQUARE)):
        # The hinge sits where the edge is, drawn in to the contacts' play, clear of the slot beside it, and high enough for
        # the flat board to clear the lip.
        at=d*min(1.,SEAT_PLAY/max(off,1e-9)); at[0]=max(at[0],-.0003); at[2]=max(at[2],-.00005)
        hinge=UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(MECH+"/M2Socket"))
        hinge.GetLocalPos0Attr().Set(Gf.Vec3f(*map(float,at+sp["ssd_socket_xyz"])))
        _enable(env,st,MECH+"/M2Socket",True,"angled board nose in socket")
        env.event("ssd_entered",angle_deg=round(angle,2),label="SSD edge engaged"); st["socket"]=True
    if st["socket"] and not st["clip"] and angle<.55:                             # also a tail that passed level between two samples
        _enable(env,st,MECH+"/M2Socket",False,"tail clipped")
        _fixed(env.stage,MECH+"/SSDClip",PARTS["ssd"],s["pos"],s["quat_wxyz"])
        _change(env,st,MECH+"/SSDClip","spring clip holds tail")
        env.event("ssd_clipped",label="SSD tail caught under the clip"); st["clip"]=True
    return angle,d


FRICTION_ANCHORS = True
LOAD_PARTS = ("ssd","new_card","latch","case","m2 socket","slot","cooler")


def on_contact_wants(n0,n1):
    return (n0 in LOAD_PARTS or n1 in LOAD_PARTS) and any(n.startswith(("tool:","robot:")) for n in (n0,n1))


def on_contact(env,n0,n1,pts,friction=()):
    # Accumulate vertical impulses across all colliders, independent of collider order.
    # Horizontal grip forces do not load the board in its insertion direction.
    part=n0 if n0 in LOAD_PARTS else n1
    loads=getattr(env,"_pc_impulses",None)
    if loads is None:
        loads=env._pc_impulses={}
    loads[part]=loads.get(part,0.)+abs(sum(float(i[2]) for _,i in pts))+abs(sum(float(i[2]) for _,i in (friction or ())))


def extra_state(env):
    sp=env.spec; st=_st(env)
    a,g=update_cover(env,st,sp); depth,new,tilt=update_cards(env,st,sp); angle,d=update_ssd(env,st,sp)
    loads={k:round(30*v,3) for k,v in getattr(env,"_pc_impulses",{}).items()}
    env._pc_impulses={}
    return {"vertical_load_N":loads,"wrist_N":round(float(np.linalg.norm(env.wrist_wrench()[0])),3),"screw_deg":np.round(a,2).tolist(),"cover_held":st["clamped"],"cover_opened":st["opened"],
            **{"cover_"+k:round(v,3) for k,v in g.items()},"latch_down":st["released"] and not st["home"],
            "latch_depth_mm":round(depth*1000,2),"old_out":st["old_out"],"new_latched":st["home"],
            "new_error_mm":np.round(new*1000,2).tolist(),"new_tilt_deg":round(tilt,2),
            "ssd_inserted":st["socket"],"ssd_clipped":st["clip"],"ssd_angle_deg":round(angle,2),
            "ssd_error_mm":np.round(d*1000,2).tolist()}


def audit_extra(env):
    return {"declared_joint_changes":_st(env)["changes"]}


def privileged_observation(env):
    sp=env.spec; st=_st(env)
    def pose(k):
        state=env.part_state(k)
        return {f:np.round(state[f],6).tolist() for f in ("pos","quat_wxyz")}
    objs={k:pose(k) for k in PARTS}
    for k in ("old_card","new_card"):
        objs[k].update(size_m=[CARD_W,CARD_L,CARD_H],tongue_x=TONGUE_X)
    objs["cover"]["size_m"]=list(COVER); objs["ssd"]["size_m"]=[SSD_W,SSD_L,SSD_T]
    screws=[]
    for k,h in enumerate(st["heads"]):
        p,q=h.get_world_pose(); a=math.radians(_yaw(q))
        # slot_yaw_deg is the head's yaw; the slot runs across it, along the head's y axis.
        screws.append({"head_top_center_xyz":np.round(p,5).tolist(),"slot_yaw_deg":round(_yaw(q),3),
                       "slot_direction_xy":[round(-math.sin(a),4),round(math.cos(a),4)],
                       "turned_deg":round(st["acc"][k],2),"head_diameter_m":HEAD_R*2,"slot_width_m":SLOT_W,"slot_depth_m":SLOT_D})
    # The card slot's yaw_deg is that of its line, not of the seated card (whose yaw is 0).
    b=math.radians(sp["slot"]["yaw_deg"]); slot={**sp["slot"],"slot_direction_xy":[round(math.cos(b),4),round(math.sin(b),4)]}
    return {"objects":objs,"fixtures":{"screws":screws,"node":{**sp["node"],"cover_seat_xyz":sp["cover"]["seat_xyz"]},
             "cover_rest_area_xy":sp["cover"]["rest_xy"],"slot":slot,"red_bin":sp["bin"],"worktop_z":BT,
             "latch_xyz":sp["latch_xyz"],"ssd_socket_xyz":sp["ssd_socket_xyz"],"ssd_entry_deg":[20,25],
             "state":{"cover_held":st["clamped"],"old_released":st["released"],"old_out":st["old_out"],"new_latched":st["home"],
                      "ssd_inserted":st["socket"],"ssd_clipped":st["clip"]}}}


def CAMERAS(spec):
    return {"overview":MAIN_CAM,"case_top":((.46,-.003,1.48),(.46,0,.82),28.),
            "connector":((.48,-.28,1.21),(.46,.004,.82),38.),
            "parts":((.68,-.58,1.12),(.38,-.30,.81),27.),
            "panel_mat":((.71,.78,1.28),(.36,.33,.80),25.)}
