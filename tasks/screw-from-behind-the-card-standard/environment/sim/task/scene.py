"""Scene module of the RoboDIY Exam task screw-from-behind-the-card.

A screw fell into the gap between the graphics card and the drive cage. Get it out into the parts tray.

An electronics service cell in a warehouse bay (the ESD bench of the CPU task). On the bench lies an open PC (on its
side, its side panel off): the motherboard tray, a graphics card standing up from the board (its cooler 40 mm thick,
240 mm long, 110 mm tall) and, 18 mm in front of it, the drive cage, as tall. At the bottom of the 18 mm gap between
them, on the board, lies an M5 screw (12 mm long, its head 8.5 mm across, 3 g), loose, 108 mm below the gap's top. The
hand does not go into the gap, a fingertip pair does not fit round the screw in it, and the fingertips reach only 46 mm
below the hand. A small parts tray stands on the bench.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool or
the screw can touch is a real PhysX collider (the bench, the board, the card, the drive cage, the case's walls, the
parts tray: static; the screw: its head and shank, a rigid body); the bay and the rest of the PC are visual only. No
declared mechanism, no hidden property.
"""
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "screw-from-behind-the-card"
TITLE = "Screw from behind the card"
GOAL = "A screw fell into the gap between the graphics card and the drive cage. Get it out into the parts tray."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 112000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints)."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.80, 1.25), (0.50, 0.02, 0.86), 30.0)
PIP_OFF = (0.06, -0.10, 0.12)
PIP_FOCAL = 45.0
PARTS = {"screw": ROOT + "/Screw"}
SEALABLE = {"screw": False}
DECLARED_JOINTS = []                          # no declared mechanism: the screw lies loose
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

BOARD = (0.30, 0.42, 0.020)                   # the motherboard tray (with the board): x, y, its top above the bench
CARD = (0.040, 0.240, 0.110)                  # the card's cooler: thick (x), long (y), tall above the board
CAGE = (0.060, 0.200, 0.110)                  # the drive cage: thick (x), long (y), tall above the board
GAP = 0.018                                   # the gap between the cage (-x) and the card (+x)
HEAD_R, HEAD_H, SHANK_R, SHANK_L = 0.00425, 0.0035, 0.0025, 0.0120   # the screw: head radius and height, shank radius and length
SCREW_MASS, SCREW_MU = 0.003, 0.35
TRAY = (0.080, 0.060, 0.018, 0.002)           # the parts tray: x, y, tall, wall


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    gx, gy = 0.52 + j(0.012), 0.06 + j(0.015)                    # the gap's middle
    sx, sy, syaw = j(0.001), j(0.040), j(10.0)                   # the screw in the gap (its axis along y, turned a little)
    tx, ty = 0.44 + j(0.010), -0.22 + j(0.012)                   # the parts tray
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    zb = BT + BOARD[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": round(zb + CARD[2] + 0.08, 5),
        "pc": {"gap_center_xy": r5([gx, gy]), "gap_x": r5([gx - GAP / 2, gx + GAP / 2]), "board_z": round(zb, 5),
               "top_z": round(zb + CARD[2], 5), "gap_y": r5([gy - CAGE[1] / 2, gy + CAGE[1] / 2])},
        "screw": {"pos": r5([gx + sx, gy + sy, zb + HEAD_R]), "yaw_deg": round(90.0 + syaw, 3)},
        "tray": {"center_xy": r5([tx, ty]), "top_z": round(BT + 0.002, 5), "rim_z": round(BT + TRAY[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": [],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _vbox(A, path, lo, hi, look):
    A.box(path, tuple((a + b) / 2 for a, b in zip(lo, hi)), tuple(b - a for a, b in zip(lo, hi)), look, .0005)



def screw_pieces():
    """The screw's pieces in its own frame (origin on its axis at the head's underside, x along the shank to its tip):
    the head (a disc 8.5 mm across, 3.5 mm thick) and the shank (5 mm across, 12 mm long)."""
    head = [[x, HEAD_R * math.cos(a), HEAD_R * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 16, endpoint=False) for x in (-HEAD_H, 0.0)]
    shank = [[x, SHANK_R * math.cos(a), SHANK_R * math.sin(a)] for a in np.linspace(0, 2 * math.pi, 12, endpoint=False) for x in (-0.0002, SHANK_L)]
    return [("Head", head), ("Shank", shank)]


def add_task(A, spec):
    """The PC (static: the board, the card's cooler, the drive cage, the case's back and bottom walls), the parts tray
    (static), the screw (a rigid body)."""
    pc = spec["pc"]; gx, gy = pc["gap_center_xy"]; zb = pc["board_z"]; P = ROOT + "/PC"
    pm = A.pmat("pc_steel", .4, .35)
    steel = A.mat("CaseSteel", (.15, .16, .18), .45, .6); pcb = A.mat("BoardGreen", (.05, .22, .12), .5)
    shroud = A.mat("CardShroud", (.10, .10, .11), .4, .3); fin = A.mat("CardFins", (.62, .64, .66), .35, .85)
    cagec = A.mat("CageGrey", (.42, .44, .47), .45, .6)
    x0 = gx - GAP / 2 - CAGE[0] - 0.05; x1 = gx + GAP / 2 + CARD[0] + 0.08
    y0 = gy - BOARD[1] / 2; y1 = gy + BOARD[1] / 2
    _hull(A, P + "/TrayCol", _box((x0, y0, BT), (x1, y1, zb)), pm=pm)
    _vbox(A, P + "/Tray", (x0, y0, BT), (x1, y1, zb - 0.002), steel)
    _vbox(A, P + "/Board", (x0 + 0.01, y0 + 0.01, zb - 0.002), (x1 - 0.01, y1 - 0.01, zb), pcb)
    # the card's cooler (+x of the gap) and the drive cage (-x of the gap)
    clo, chi = (gx + GAP / 2, gy - CARD[1] / 2, zb), (gx + GAP / 2 + CARD[0], gy + CARD[1] / 2, zb + CARD[2])
    _hull(A, P + "/CardCol", _box(clo, chi), pm=pm); _vbox(A, P + "/Card", clo, chi, shroud)
    for k in range(10):
        _vbox(A, P + f"/Fin{k}", (clo[0] - 0.0003, clo[1] + 0.02 + 0.02 * k, zb + 0.015), (clo[0], clo[1] + 0.03 + 0.02 * k, zb + 0.095), fin)
    _vbox(A, P + "/CardLogo", (chi[0] - 0.0002, gy - 0.05, zb + 0.08), (chi[0] + 0.0002, gy + 0.05, zb + 0.095), A.mat("CardLogo", (.8, .1, .1), .4, 0, emissive=(2.0, 0.2, 0.2)))
    glo, ghi = (gx - GAP / 2 - CAGE[0], gy - CAGE[1] / 2, zb), (gx - GAP / 2, gy + CAGE[1] / 2, zb + CAGE[2])
    _hull(A, P + "/CageCol", _box(glo, ghi), pm=pm); _vbox(A, P + "/Cage", glo, ghi, cagec)
    for k in range(3):
        _vbox(A, P + f"/Drive{k}", (glo[0] - 0.0003, glo[1] + 0.01, zb + 0.01 + 0.033 * k), (glo[0] + 0.0005, ghi[1] - 0.01, zb + 0.035 + 0.033 * k), A.mat("DriveFace", (.2, .2, .22), .5))
    # the case's back wall (+y end) and bottom wall (-x side), low and long (colliders): the gap is closed at its ends
    for name, lo, hi in (("WallY1", (x0, gy + CAGE[1] / 2, zb), (x1, gy + CAGE[1] / 2 + 0.006, zb + CARD[2])),
                         ("WallY0", (x0, gy - CAGE[1] / 2 - 0.006, zb), (x1, gy - CAGE[1] / 2, zb + 0.030))):
        _hull(A, P + f"/{name}Col", _box(lo, hi), pm=pm); _vbox(A, P + f"/{name}", lo, hi, steel)
    # the parts tray (static)
    t = spec["tray"]; tx, ty = t["center_xy"]; T = ROOT + "/PartsTray"
    X, Y, H, W = TRAY; blue = A.mat("TrayBlue", (.10, .30, .62), .45)
    for name, lo, hi in (("Floor", (tx - X / 2, ty - Y / 2, BT), (tx + X / 2, ty + Y / 2, BT + 0.002)),
                         ("WallXN", (tx - X / 2, ty - Y / 2, BT), (tx - X / 2 + W, ty + Y / 2, BT + H)),
                         ("WallXP", (tx + X / 2 - W, ty - Y / 2, BT), (tx + X / 2, ty + Y / 2, BT + H)),
                         ("WallYN", (tx - X / 2, ty - Y / 2, BT), (tx + X / 2, ty - Y / 2 + W, BT + H)),
                         ("WallYP", (tx - X / 2, ty + Y / 2 - W, BT), (tx + X / 2, ty + Y / 2, BT + H))):
        _hull(A, T + f"/{name}Col", _box(lo, hi), pm=A.pmat("tray", .5, .45)); _vbox(A, T + f"/{name}", lo, hi, blue)
    # the screw: a rigid body, its frame on its axis at the head's underside, its shank along its x
    s = spec["screw"]; PS = PARTS["screw"]
    sp = S._rigid(A, PS, tuple(float(v) for v in s["pos"]), float(s["yaw_deg"]), SCREW_MASS)
    UsdPhysics.MassAPI(sp).CreateCenterOfMassAttr(Gf.Vec3f(0.003, 0.0, 0.0))
    UsdPhysics.MassAPI(sp).CreateDiagonalInertiaAttr(Gf.Vec3f(2.0e-8, 6.0e-8, 6.0e-8))
    zinc = A.mat("ScrewZinc", (.80, .80, .82), .25, .95); pm_s = A.pmat("screw_steel", SCREW_MU, SCREW_MU - 0.05)
    for name, pts in screw_pieces():
        _hull(A, PS + "/Col" + name, pts, pm=pm_s, offset=0.0002)
        _hull(A, PS + "/" + name, pts, zinc)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PS)).CreateAngularDampingAttr(1.0)
    return {"pc": P, "tray": T, "screw": PS}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.40, -0.05, 1.40), (0.30, 0.20), 320., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/PC/" in p: return "pc"
    if "/PartsTray/" in p: return "parts tray"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def screw_geom(spec, st):
    """The screw: its middle (world), its lowest point, whether it is in the gap (its middle between the card and the
    cage, under their tops), whether it lies in the parts tray."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    mid = c + R @ np.array([0.004, 0.0, 0.0])
    pts = [c + R @ np.array(p) for _, ps in screw_pieces() for p in ps]
    low = float(min(p[2] for p in pts)); top = float(max(p[2] for p in pts))
    pc = spec["pc"]; t = spec["tray"]; X, Y, H, W = TRAY
    in_gap = bool(pc["gap_x"][0] - 0.002 < mid[0] < pc["gap_x"][1] + 0.002 and pc["gap_y"][0] < mid[1] < pc["gap_y"][1] and mid[2] < pc["top_z"])
    in_tray = bool(abs(mid[0] - t["center_xy"][0]) < X / 2 - W and abs(mid[1] - t["center_xy"][1]) < Y / 2 - W and low >= t["top_z"] - 0.001
                   and mid[2] < t["rim_z"])
    return {"mid": mid, "low": low, "top": top, "in_gap": in_gap, "in_tray": in_tray, "up": float(c[2] - spec["screw"]["pos"][2])}


def extra_state(env):
    """30 Hz: screw_free (latched: it rose 3 mm), screw_out (latched: its lowest point rose above the gap's top),
    screw_in_gap, screw_in_tray, screw_low_z. Events: screw_free, screw_out, screw_in_tray."""
    st = getattr(env, "_sw", None)
    if st is None:
        st = env._sw = {"free": False, "out": False, "tray": False}
    g = screw_geom(env.spec, env.part_state("screw"))
    if not st["free"] and g["up"] > 0.003:
        st["free"] = True
        env.event("screw_free", label="the screw comes up off the board")
    if not st["out"] and g["low"] > env.spec["pc"]["top_z"]:
        st["out"] = True
        env.event("screw_out", label="the screw is out of the gap")
    if not st["tray"] and g["in_tray"]:
        st["tray"] = True
        env.event("screw_in_tray", label="the screw is in the parts tray")
    return {"screw_free": bool(st["free"]), "screw_out": bool(st["out"]), "screw_in_gap": g["in_gap"], "screw_in_tray": g["in_tray"],
            "screw_low_z": round(g["low"], 5)}


def audit_extra(env):
    return {"declared_joint_changes": [],
            "note": "no declared mechanism: the screw lies loose. The PC and the tray are static. No pose writes to parts."}


def hud(env):
    try:
        g = screw_geom(env.spec, env.part_state("screw"))
        where = "in the gap" if g["in_gap"] else ("in the tray" if g["in_tray"] else "out")
        return f"Measured: screw {where} · {1000 * (g['low'] - env.spec['pc']['board_z']):.0f} mm above the board"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("screw"); g = screw_geom(sp, st); R = _R(st["quat_wxyz"])
    objs = {"screw": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                      "middle_xyz": np.round(g["mid"], 5).tolist(), "axis_xyz": np.round(R[:, 0], 4).tolist(),
                      "shank_r_m": SHANK_R, "shank_l_m": SHANK_L, "head_r_m": HEAD_R, "head_h_m": HEAD_H, "mass_kg": SCREW_MASS,
                      "in_gap": g["in_gap"], "in_tray": g["in_tray"], "lowest_z": round(g["low"], 5),
                      "note": "pos = on its axis at the head's underside; axis_xyz runs along the shank to its tip; middle_xyz "
                              "= on its axis 4 mm along the shank"}}
    pc = sp["pc"]; t = sp["tray"]
    fx = {"pc": {"gap_center_xy": pc["gap_center_xy"], "gap_x": pc["gap_x"], "gap_y": pc["gap_y"], "board_z": pc["board_z"],
                 "top_z": pc["top_z"], "gap_m": GAP, "card": "+x of the gap, 40 mm thick", "drive_cage": "-x of the gap, 60 mm thick"},
          "parts_tray": {"center_xy": t["center_xy"], "size_m": list(TRAY[:3]), "floor_z": t["top_z"], "rim_z": t["rim_z"]},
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
    """The cell's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "gap_top": ((0.52, 0.04, BT + 0.45), (0.52, 0.06, BT + 0.02), 22.0),        # straight down into the gap
        "tray": ((0.55, -0.45, BT + 0.25), (0.44, -0.22, BT + 0.01), 30.0),
    }
