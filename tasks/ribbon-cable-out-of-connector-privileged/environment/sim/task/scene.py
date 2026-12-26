"""Scene module of the RoboDIY Exam task ribbon-cable-out-of-connector.

Open the connector's latch and pull the ribbon cable out of the connector.

An electronics service cell in a warehouse bay (the ESD bench of the memory-module task). On the bench a circuit board
stands on four 8 mm standoffs; on it a flat-cable (FPC) connector: an ivory housing 6 mm deep, 30 mm wide and 3 mm tall
with a dark flip latch on top, a plate 11 mm deep and 0.8 mm thick that overhangs the housing by 2.5 mm at its front (+x,
the cable side) and at its back. The latch pivots on one of its two long edges and opens by turning up about it; which
edge is hidden (its pivot pins sit inside the housing's side posts, the same on both sides), and so is how stiff it is.
Both long top edges of the plate are chamfered, and the posts at its ends stand above it. A flat ribbon cable (24 mm
wide, 0.5 mm thick) comes out of the housing's front along +x and lies on the board; near its end it has a stiff pull
tab standing 7 mm up. Two guard bars, 6 mm tall, stand on the board parallel to the latch's long edges, 13 mm outside
them (the cable passes under the front one): no room there for a stock finger, 14.4 mm thick. While the latch is closed
the connector's contacts clamp the cable: pulled hard then, it tears. Opened, it lets the cable slide out with a light
pull. The stock fingertips (15 mm thick) do not get under the latch's 2.5 mm overhang, 3 mm above the board, nor down
beside its edges.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
the cable can touch is a real PhysX collider (the worktop, the board, the housing, the latch's plate, the cable and its
tab); the bay around is visual only. The board is static.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the connector is a fixed-base articulation
(/World/Cell/Mech/Conn: the housing its root link, fixed to the world by /Mech/Conn/Anchor). The latch turns on a revolute
joint along y at its pivot edge (/Mech/Conn/LatchHinge, 0 to 100 deg open, the closed side a hard stop) with a friction
drive (a saturated velocity-0 drive: the hidden stiffness, 0.08-0.12 N m). The cable slides on a prismatic joint along x
(/Mech/Conn/CableSlide, 0 to 30 mm out) with a friction drive: 40 N while the latch is less than 70 deg open (the
contacts clamp it), lowered to 0.4 N by the runtime hook once it has opened 70 deg. Moved more than 1 mm while clamped,
the cable is torn (latched in the record).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "ribbon-cable-out-of-connector"
TITLE = "Ribbon cable out of the connector"
GOAL = "Open the connector's latch and pull the ribbon cable out of the connector."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 52000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · latch and cable = declared joints of the connector (latch side and stiffness hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which edge the latch pivots on, and how stiff it is."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.05, -0.62, 1.18), (0.47, 0.02, 0.80), 30.0)
PIP_OFF = (0.07, -0.09, 0.06)
PIP_FOCAL = 50.0
ART = ROOT + "/Mech/Conn"
HOUSING = ART + "/Housing"
PARTS = {"latch": ART + "/Latch", "cable": ART + "/Cable"}
SEALABLE = {"latch": False, "cable": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
ANCHOR_J, HINGE_J, SLIDE_J = ART + "/Anchor", ART + "/LatchHinge", ART + "/CableSlide"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.120, 0.090, 0.0016)                # the circuit board
STANDOFF = 0.008
CONN_DX = -0.030                              # the housing's front face, from the board's centre along x
HOUS = (0.006, 0.030, 0.0030)                 # the housing: depth (x, behind its front face), width (y), height
LATCH_OVER, LATCH_T, LATCH_W = 0.0025, 0.0008, 0.031   # the latch's plate: overhang front and back, thickness, width
LATCH_D = HOUS[0] + 2 * LATCH_OVER            # its depth (x): 11 mm
LATCH_CHAMFER, LATCH_MU = 0.0005, 0.10       # its long top edges chamfered; smooth (the lower friction wins)
LATCH_MASS, CABLE_MASS, HOUS_MASS = 0.010, 0.020, 0.050
CABLE = (0.050, 0.024, 0.0005)                # the cable: length (x, from its inner end), width, thickness
CABLE_IN, CABLE_LIFT = 0.004, 0.0001          # how far it goes into the housing; its underside above the board
TAB = (0.003, 0.002, 0.014, 0.007)            # the pull tab: from 3 to 2 mm before the cable's end, 14 mm wide, 7 mm tall
GUARD = (0.013, 0.0015, 0.038, 0.006)         # the guard bars: from the latch's long edges, thickness (x), length (y), height
GUARD_ARCH = (0.0012, 0.026)                  # the opening for the cable under the front one: height, width
OPEN_DEG, MAX_DEG = 70.0, 100.0               # the latch frees the cable from 70 deg open; its stop
HOLD_N, SLIDE_N = 40.0, 0.4                   # the cable's friction: clamped, freed
TORN_MM, SLIDE_MAX = 1.0, 0.030
CLAMP_DAMP = 1.0e7                            # N s/m: below the friction the cable creeps at force / this (1e5 tore it at 10 N in 10 s)
LATCH_NM = (0.08, 0.12)                       # the latch's stiffness (hidden)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.48 + j(0.015), 0.03 + j(0.020)
    side = "back" if float(rng.random()) < 0.5 else "front"      # hidden: the latch's pivot edge
    torque = float(rng.uniform(*LATCH_NM))                        # hidden (N m)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    btop = BT + STANDOFF + BOARD[2]
    fx = bx + CONN_DX
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": btop + 0.05,
        "board": {"center_xy": r5([bx, by]), "size": list(BOARD), "top_z": round(btop, 5)},
        "connector": {"front_xy": r5([fx, by]), "housing_m": list(HOUS), "top_z": round(btop + HOUS[2], 5),
                      "latch_over_m": LATCH_OVER, "latch_t_m": LATCH_T, "latch_w_m": LATCH_W},
        "latch": {"side": side, "torque_Nm": round(torque, 4), "open_deg": OPEN_DEG, "max_deg": MAX_DEG},
        "cable": {"inner_x": round(fx - CABLE_IN, 5), "size": list(CABLE), "tab": list(TAB), "hold_N": HOLD_N,
                  "slide_N": SLIDE_N},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["latch.side (which long edge the latch pivots on)", "latch.torque_Nm (how stiff it is)"],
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


# --------------------------------------------------------------------------------------------------- the task parts
def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _q_y(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, math.sin(a), 0.0)


def latch_axis_x(spec):
    """The x of the latch's pivot edge (world): the back edge of its plate, or the front edge."""
    fx = spec["connector"]["front_xy"][0]
    return fx - HOUS[0] - LATCH_OVER if spec["latch"]["side"] == "back" else fx + LATCH_OVER


def latch_plate_local(spec):
    """The latch's plate in its body frame (origin on the pivot edge, at the plate's underside): x from the pivot edge
    toward the free edge (+x for a back pivot, -x for a front pivot)."""
    w = LATCH_W / 2
    if spec["latch"]["side"] == "back":
        return [0.0, -w, 0.0], [LATCH_D, w, LATCH_T]
    return [-LATCH_D, -w, 0.0], [0.0, w, LATCH_T]


def plate_pts(spec):
    """The latch's plate (its body frame): a slab with both long top edges chamfered 0.5 x 0.5 mm."""
    lo, hi = latch_plate_local(spec); c = LATCH_CHAMFER
    pts = []
    for y in (lo[1], hi[1]):
        pts += [[lo[0], y, 0.0], [hi[0], y, 0.0], [lo[0], y, LATCH_T - c], [hi[0], y, LATCH_T - c],
                [lo[0] + c, y, LATCH_T], [hi[0] - c, y, LATCH_T]]
    return pts


def add_task(A, spec):
    bd = spec["board"]; bx, by = bd["center_xy"]; btop = bd["top_z"]; cn = spec["connector"]; fx, fy = cn["front_xy"]
    st = A.stage
    green = A.mat("PCBGreen", (.06, .30, .16), .5); gold = A.mat("PadGold", (.80, .62, .25), .3, .9)
    black = A.mat("ChipBlack", (.05, .05, .06), .55); ivory = A.mat("HousingIvory", (.86, .82, .70), .55)
    latch_look = A.mat("LatchBrown", (.16, .11, .08), .5); kapton = A.mat("Kapton", (.80, .48, .10), .35, .1)
    tab_look = A.mat("TabBlue", (.10, .28, .62), .45); trace = A.mat("CableTrace", (.62, .42, .14), .3, .7)
    pm_pcb = A.pmat("pcb", .4, .35); pm_lcp = A.pmat("lcp", .3, .3); pm_cable = A.pmat("polyimide", .3, .3)
    P = ROOT + "/Board"
    bz = BT + STANDOFF + BOARD[2] / 2
    A.box(P + "/PCB", (bx, by, bz), BOARD, green, .0005)
    A.collider_box(P + "/PCBCol", (bx, by, bz), BOARD, pm_pcb, .0003)
    for k, (dx, dy) in enumerate([(-0.055, -0.040), (0.055, -0.040), (-0.055, 0.040), (0.055, 0.040)]):
        A.prism(P + f"/Standoff{k}", (bx + dx, by + dy, BT + STANDOFF / 2), 0.0025, STANDOFF, A.mat("StandoffBrass", (.72, .58, .30), .35, .9), 6)
        A.collider_box(P + f"/StandoffCol{k}", (bx + dx, by + dy, BT + STANDOFF / 2), (0.005, 0.005, STANDOFF), pm_pcb, .0003)
    for k in range(4):                                                 # chips beside the cable (visual)
        A.box(P + f"/Chip{k}", (bx - 0.040 + 0.022 * k, by - 0.030, btop + 0.0006), (0.014, 0.010, 0.0012), black, .0003)
        A.box(P + f"/ChipB{k}", (bx - 0.040 + 0.022 * k, by + 0.032, btop + 0.0006), (0.012, 0.008, 0.0012), black, .0003)
    for k in range(10):                                                # the connector's solder pads (visual)
        A.box(P + f"/Pad{k}", (fx - HOUS[0] - 0.0012, fy - 0.0108 + 0.0024 * k, btop + 0.00004), (0.0016, 0.0012, 0.00005), gold, .00002)
    # the guard bars: without them the flat inner face of a stock finger, pushed against the latch's edge, turned it up
    gap, gt, gl, gh = GUARD; ah, aw = GUARD_ARCH; leg = (gl - aw) / 2
    xb, xf = fx - HOUS[0] - LATCH_OVER - gap - gt / 2, fx + LATCH_OVER + gap + gt / 2
    bars = [("GuardBack", (xb, fy, btop + gh / 2), (gt, gl, gh)), ("GuardFront", (xf, fy, btop + (ah + gh) / 2), (gt, gl, gh - ah))]
    bars += [(f"GuardLeg{k}", (xf, fy + sgn * (aw + leg) / 2, btop + ah / 2), (gt, leg, ah)) for k, sgn in enumerate((-1, 1))]
    for name, c, size in bars:
        A.box(P + "/" + name, c, size, ivory, .0002)
        A.collider_box(P + "/" + name + "Col", c, size, pm_lcp, .0003)
    # ---- the connector: a fixed-base articulation, the housing its root link
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    hz = btop + 0.00005
    hp = S._rigid(A, HOUSING, (float(fx), float(fy), float(hz)), 0.0, HOUS_MASS)
    UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 1e-5))
    d, w, h = HOUS
    _hull(A, HOUSING + "/Col", box_pts([-d, -w / 2, 0.0], [0.0, w / 2, h - 0.00005]), pm=pm_lcp)
    _hull(A, HOUSING + "/Body", box_pts([-d, -w / 2, 0.0], [0.0, w / 2, h - 0.00005]), ivory)
    for sgn in (-1, 1):                                                # the side posts (with the pivot pins inside)
        post = box_pts([-d - LATCH_OVER, sgn * (LATCH_W / 2 + 0.0002), 0.0], [LATCH_OVER, sgn * (LATCH_W / 2 + 0.0017), h + LATCH_T + 0.0004])
        _hull(A, HOUSING + f"/Post{'P' if sgn > 0 else 'M'}", post, ivory)
        _hull(A, HOUSING + f"/PostCol{'P' if sgn > 0 else 'M'}", post, pm=pm_lcp)
    A.box(HOUSING + "/Slot", (-0.00005, 0.0, CABLE_LIFT + CABLE[2] / 2), (0.0002, CABLE[1] + 0.001, CABLE[2] + 0.0004), black, .00002)
    jt = UsdPhysics.FixedJoint.Define(st, ANCHOR_J)
    jt.CreateBody1Rel().SetTargets([Sdf.Path(HOUSING)])
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(float(fx), float(fy), float(hz))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    # ---- the latch: a plate on its pivot edge
    lt = spec["latch"]; ax = latch_axis_x(spec); az = hz + h - 0.00005
    LP = PARTS["latch"]
    lp = S._rigid(A, LP, (float(ax), float(fy), float(az)), 0.0, LATCH_MASS)
    UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6, 5e-6, 5e-6))
    plate = plate_pts(spec)
    _hull(A, LP + "/Col", plate, pm=A.pmat("latch_lcp", LATCH_MU, LATCH_MU, "min"))
    _hull(A, LP + "/Plate", plate, latch_look)
    lo, hi = latch_plate_local(spec)
    for k in range(5):                                                 # ribs on its top (visual)
        y = -0.010 + 0.005 * k
        _hull(A, LP + f"/Rib{k}", box_pts([lo[0] + 0.001, y - 0.0003, LATCH_T], [hi[0] - 0.001, y + 0.0003, LATCH_T + 0.00012]), latch_look)
    hj = UsdPhysics.RevoluteJoint.Define(st, HINGE_J)
    hj.CreateBody0Rel().SetTargets([Sdf.Path(HOUSING)]); hj.CreateBody1Rel().SetTargets([Sdf.Path(LP)])
    hj.CreateAxisAttr("Y"); hj.CreateCollisionEnabledAttr(False)
    hj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(ax - fx), 0.0, float(h - 0.00005))); hj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    hj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); hj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    if lt["side"] == "back":                                           # opening lifts +x: a negative turn about y
        hj.CreateLowerLimitAttr(-MAX_DEG); hj.CreateUpperLimitAttr(0.0)
    else:                                                              # opening lifts -x: a positive turn
        hj.CreateLowerLimitAttr(0.0); hj.CreateUpperLimitAttr(MAX_DEG)
    dr = UsdPhysics.DriveAPI.Apply(hj.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(lt["torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(hj.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    # ---- the cable: on its slide out of the housing's front
    CP = PARTS["cable"]; cb = spec["cable"]
    cp = S._rigid(A, CP, (float(cb["inner_x"]), float(fy), float(btop + CABLE_LIFT)), 0.0, CABLE_MASS)
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-5, 2e-5, 2e-5))
    L, W, T = CABLE
    _hull(A, CP + "/Col", box_pts([0.0, -W / 2, 0.0], [L, W / 2, T]), pm=pm_cable)
    _hull(A, CP + "/Film", box_pts([0.0, -W / 2, 0.0], [L, W / 2, T]), kapton)
    for k in range(8):                                                 # its traces (visual)
        y = -0.0098 + 0.0028 * k
        _hull(A, CP + f"/Trace{k}", box_pts([0.0005, y - 0.0005, T], [L - 0.004, y + 0.0005, T + 0.00005]), trace)
    a0, a1, tw, th = TAB
    tab = box_pts([L - a0, -tw / 2, T], [L - a1, tw / 2, T + th])
    _hull(A, CP + "/TabCol", tab, pm=pm_cable)
    _hull(A, CP + "/Tab", tab, tab_look)
    _hull(A, CP + "/Stiffener", box_pts([L - 0.008, -W / 2, T], [L, W / 2, T + 0.0003]), tab_look)
    UsdPhysics.FilteredPairsAPI.Apply(cp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P + "/PCBCol")])
    UsdPhysics.FilteredPairsAPI.Apply(hp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P + "/PCBCol")])
    sj = UsdPhysics.PrismaticJoint.Define(st, SLIDE_J)
    sj.CreateBody0Rel().SetTargets([Sdf.Path(HOUSING)]); sj.CreateBody1Rel().SetTargets([Sdf.Path(CP)])
    sj.CreateAxisAttr("X"); sj.CreateCollisionEnabledAttr(False)
    sj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(-CABLE_IN), 0.0, float(btop + CABLE_LIFT - hz))); sj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    sj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); sj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    sj.CreateLowerLimitAttr(0.0); sj.CreateUpperLimitAttr(SLIDE_MAX)
    ds = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), "linear")
    ds.CreateTypeAttr("force"); ds.CreateStiffnessAttr(0.0); ds.CreateDampingAttr(CLAMP_DAMP); ds.CreateTargetVelocityAttr(0.0)
    ds.CreateMaxForceAttr(HOLD_N)
    return {"board": P, "connector": ART}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Conn/Housing" in p: return "housing"
    if "/Board" in p: return "board"
    if "/Bench/" in p: return "bench"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def latch_deg(spec, st):
    """How far the latch has opened (deg): 0 closed, 90 standing up, 100 at its stop."""
    R = _rotm(st["quat_wxyz"])
    s = 1.0 if spec["latch"]["side"] == "back" else -1.0
    return math.degrees(math.atan2(s * float(R[2, 0]), float(R[0, 0])))


def latch_center(spec, st):
    """The middle of the latch's plate (world): what a camera sees of it (its body frame sits on the hidden pivot)."""
    lo, hi = latch_plate_local(spec)
    c = np.array([(lo[0] + hi[0]) / 2, 0.0, LATCH_T / 2])
    return np.asarray(st["pos"], float) + _rotm(st["quat_wxyz"]) @ c


def cable_out_mm(spec, st):
    """How far the cable has come out of the housing (mm) from where it started: its slide's travel."""
    return 1000.0 * (float(st["pos"][0]) - float(spec["cable"]["inner_x"]))


def extra_state(env):
    """30 Hz: latch_deg (how far the latch has opened), latch_max_deg, unlocked (latched: it has opened 70 deg and the
    runtime hook lowered the cable's friction from 40 N to 0.4 N), cable_out_mm (how far the cable has come out),
    cable_max_mm, torn (latched: the cable moved more than 1 mm while the latch still clamped it); the events latch_open
    and cable_torn."""
    st = getattr(env, "_rc", None)
    if st is None:
        st = env._rc = {"unlocked": False, "torn": False, "max_deg": 0.0, "max_mm": 0.0, "changes": []}
    a = latch_deg(env.spec, env.part_state("latch")); m = cable_out_mm(env.spec, env.part_state("cable"))
    st["max_deg"] = max(st["max_deg"], a); st["max_mm"] = max(st["max_mm"], m)
    tnow = round(float(env.world.current_time), 4)
    if not st["unlocked"] and a >= OPEN_DEG:
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(SLIDE_J), "linear").GetMaxForceAttr().Set(SLIDE_N)
        st["unlocked"] = True
        st["changes"].append({"joint": SLIDE_J, "change": f"drive maxForce -> {SLIDE_N} N (the latch is open)", "t": tnow, "latch_deg": round(a, 2)})
        env.event("latch_open", latch_deg=round(a, 1), label="the latch is open: the cable is free")
    if not st["unlocked"] and not st["torn"] and m > TORN_MM:
        st["torn"] = True
        env.event("cable_torn", cable_out_mm=round(m, 2), label="pulled with the latch closed: the cable is torn")
    return {"latch_deg": round(a, 2), "latch_max_deg": round(st["max_deg"], 2), "unlocked": bool(st["unlocked"]),
            "cable_out_mm": round(m, 3), "cable_max_mm": round(st["max_mm"], 3), "torn": bool(st["torn"])}


def audit_extra(env):
    st = getattr(env, "_rc", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the connector is a fixed-base articulation (the housing its root link, anchored to the world); the "
                    "latch turns on a revolute joint with a friction drive (its hidden stiffness); the cable slides on a "
                    "prismatic joint with a friction drive, 40 N, lowered once to 0.4 N by the runtime hook when the latch "
                    "has opened 70 deg. No pose writes to parts."}


def hud(env):
    try:
        a = latch_deg(env.spec, env.part_state("latch")); m = cable_out_mm(env.spec, env.part_state("cable"))
        return f"Measured: latch open {a:.0f} deg · cable out {m:.1f} mm"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; cn = sp["connector"]
    ls = env.part_state("latch"); cs = env.part_state("cable")
    a = round(latch_deg(sp, ls), 2) + 0.0         # + 0.0: a "-0.0" at rest would tell the hidden pivot edge
    objs = {
        "latch": {"center": np.round(latch_center(sp, ls), 5).tolist(), "open_deg": a, "size_m": [LATCH_D, LATCH_W, LATCH_T],
                  "note": "a plate on the housing's top that overhangs it by 2.5 mm at the front (+x) and at the back; it "
                          "opens by turning up about one of its two long edges (which one is not reported); open_deg = how "
                          "far it has turned up (0 closed); center = the middle of the plate"},
        "cable": {"inner_end": np.round(cs["pos"], 5).tolist(), "out_mm": round(cable_out_mm(sp, cs), 3) + 0.0,
                  "size_m": list(CABLE), "tab": {"x_from_inner_end_m": [CABLE[0] - TAB[0], CABLE[0] - TAB[1]],
                                                 "width_m": TAB[2], "height_m": TAB[3]},
                  "note": "inner_end = the middle of the cable's inner end, on its underside (4 mm inside the housing at "
                          "the start); it slides along +x only; the tab stands up from its top near its outer end"},
    }
    fx = {"board": {"center_xy": sp["board"]["center_xy"], "size_m": list(BOARD), "top_z": sp["board"]["top_z"]},
          "connector": {"front_xy": cn["front_xy"], "housing_m": {"depth_x": HOUS[0], "width_y": HOUS[1], "height": HOUS[2]},
                        "top_z": cn["top_z"], "latch_overhang_m": LATCH_OVER,
                        "note": "the housing spans x from front_x - 6 mm to front_x; the cable comes out of its front face"},
          "guard_bars": {"from_latch_edges_m": GUARD[0], "size_m": [GUARD[1], GUARD[2], GUARD[3]],
                         "note": "two fixed bars on the board, parallel to the latch's long edges, one in front and one behind; "
                                 "the cable passes under the front one"},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    t = BT + STANDOFF + BOARD[2]
    return {
        "overview": MAIN_CAM,
        "connector_top": ((0.50, -0.06, t + 0.22), (0.46, 0.03, t), 30.0),     # from above, onto the connector
        "connector_side": ((0.45, -0.17, t + 0.04), (0.45, 0.03, t + 0.003), 34.0),   # low from the side
    }
