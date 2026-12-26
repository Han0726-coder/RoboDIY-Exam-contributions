"""Scene module of the RoboDIY Exam task orange-egg-into-the-tray.

Open the egg box, move the orange egg into the left cup of the egg tray without cracking it, and close the box.

A kitchen counter by the window. On it stands a closed egg box (118 x 170 mm, 35 mm tall below its lid): six eggs in two
rows of three, 52 mm apart, each standing on a seat in its cup and reaching 47 mm above the box, with posts between
the cups almost as tall as the eggs; the lid (55 mm tall) is hinged along the back (+x) and has a tab 36 mm long
and 40 mm wide at the front of its top. One egg is orange. The eggs are wet (friction 0.15, combined as the lower of the
two) and only 8 mm apart at their widest: the fingertips (15 mm thick) go down neither between them nor, past the posts,
diagonally, and pinched higher up, where there is room, a wet egg slides out of the fingers. A thin printed pair of
tongs reaches its middle. Squeezed too hard, the shell cracks (hidden: 12-20 N in all). Beside the box stands an egg
tray with two cups (a seat in a socket that fits an egg's lower part).

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the
orange egg can touch is a real PhysX collider (the counter; the box's top plate round the cups, the cups' seats; the
posts and the five other eggs: static; the tray's cups: static; the lid and the orange egg: rigid bodies); the kitchen
around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the lid's hinge, a revolute joint world -> lid about the y axis
at the box's back top edge (0 to 120 deg; opening lifts the front). Past about 58 deg the lid's weight takes it onto
its stop; short of that it falls shut. The lid's collisions with the box are filtered (the hinge guides it).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "orange-egg-into-the-tray"
TITLE = "Orange egg into the tray"
GOAL = "Open the egg box, move the orange egg into the left cup of the egg tray without cracking it, and close the box."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 69000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the shell's strength is hidden (judged from the contact log)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the orange egg can be squeezed before it cracks."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.95, -0.85, 1.40), (0.46, -0.04, 0.95), 28.0)
PIP_OFF = (0.12, -0.14, 0.06)
PIP_FOCAL = 40.0
PARTS = {"egg": ROOT + "/Egg", "lid": ROOT + "/Lid"}
SEALABLE = {"egg": False, "lid": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HINGE_J = ROOT + "/Mech/LidHinge"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
PITCH, ROWS, COLS = 0.052, 2, 3               # the box's cups: rows along x, columns along y
BOX = (2 * 0.052 + 0.014, 3 * 0.052 + 0.014, 0.035)
HOLE = 0.036                                  # the square openings round the eggs in the box's top plate
SEAT_R, SEAT_Z = 0.009, 0.025                 # each egg's seat: radius, top above the counter
EGG_A, EGG_C = 0.022, 0.0285                  # an egg: half its width across flats at its middle, half its height
EGG_MASS, EGG_MU = 0.050, 0.15
EGG_COM_Z = 0.025                             # its centre of mass above its underside
POST_H, POST_R, EDGE_R = 0.040, (0.012, 0.008), 0.006   # the posts between the cups: height above the box; radius (inner
                                              # posts: at the box, at the top; posts along the walls)
LID_H, LID_T, LID_MASS = 0.055, 0.002, 0.06
TAB = (0.036, 0.040, 0.002)                   # the lid's tab (at its top front edge): length beyond the front, width, thickness
OPEN_MAX = 120.0
CRACK = (12.0, 20.0)                          # the shell cracks above this (N, all robot/tool contacts on it; hidden)
SLOT_DY, TRAY_RO = 0.030, 0.026              # the tray's cups: 60 mm apart; outer radius
SOCKET = ((0.0075, 0.0), (0.0171, 0.00835), (0.0194, 0.014))   # a tray cup's socket: (inner radius, height above the
                                              # seat), 1 mm outside an egg's lower part all round


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.47 + j(0.015), 0.06 + j(0.020)
    k = int(rng.integers(0, ROWS * COLS))     # which egg is orange
    tx, ty = 0.38 + j(0.010), -0.22 + j(0.010)
    crack = float(rng.uniform(*CRACK))        # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    cups = [[bx + (r - (ROWS - 1) / 2) * PITCH, by + (c - (COLS - 1) / 2) * PITCH] for r in range(ROWS) for c in range(COLS)]
    posts = [[bx, by + (c - 1) * PITCH, POST_R[0]] for c in (0.5, 1.5)]                       # between four cups
    posts += [[bx, by + s_ * (1.5 * PITCH), EDGE_R] for s_ in (-1, 1)]                       # along the side walls
    posts += [[bx + s_ * PITCH, by + (c - 1) * PITCH, EDGE_R] for s_ in (-1, 1) for c in (0.5, 1.5)]   # front, back
    top = BT + BOX[2]
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + LID_H + 0.10,
        "box": {"center_xy": r5([bx, by]), "size": list(BOX), "top_z": round(top, 5), "cups_xy": [r5(c_) for c_ in cups],
                "seat_z": round(BT + SEAT_Z, 5), "pitch": PITCH, "posts_xyr": [r5(p_) for p_ in posts], "post_top_z": round(top + POST_H, 5),
                "hinge_xyz": r5([bx + BOX[0] / 2, by, top])},
        "lid": {"size": [BOX[0], BOX[1], LID_H], "tab": list(TAB), "mass": LID_MASS, "open_max_deg": OPEN_MAX},
        "egg": {"index": k, "xy": r5(cups[k]), "a": EGG_A, "c": EGG_C, "mass": EGG_MASS, "mu": EGG_MU, "bottom_z": round(BT + SEAT_Z, 5),
                "crack_N": round(crack, 3)},
        "tray": {"center_xy": r5([tx, ty]), "left_xy": r5([tx, ty + SLOT_DY]), "right_xy": r5([tx, ty - SLOT_DY]),
                 "seat_z": round(BT + SEAT_Z, 5), "socket_r_h": [list(p_) for p_ in SOCKET], "cup_r": TRAY_RO,
                 "cup_top_z": round(BT + SEAT_Z + SOCKET[-1][1], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["egg.crack_N (how hard the orange egg can be squeezed before its shell cracks)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------- the kitchen
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle and a fruit bowl. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.15, BT + 0.30), (0.01, 1.4, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.30, 0.25, 0.80)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.80, 1.25, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.62, 0.58, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.20, 0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.20 + dx, 0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top (collider) on sage cabinets, the robot's riser plate."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .6, .55))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"counter_top_z": BT}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["counter"] = add_counter(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def egg_points():
    """An egg's hull points (origin = the middle of its underside): a dodecagon in plan with flats facing +-x and +-y
    (43.6 mm across flats at its middle, where it is widest), a band 8 mm tall at its middle, a flat bottom (a hexagon 13 mm
    across) to stand on and a point on top: 55 points, under PhysX's 64-vertex hull limit, so the hull is exact."""
    av = EGG_A / math.cos(math.pi / 12)                               # radius at the corners
    pts = [[0.0065 * math.cos(math.pi * k / 3), 0.0065 * math.sin(math.pi * k / 3), 0.0] for k in range(6)]
    for t in (-45.0, -8.0, 8.0, 45.0):
        r = av * math.cos(math.radians(t)); z = EGG_C * (1 + math.sin(math.radians(t)))
        pts += [[r * math.cos(math.pi / 12 + math.pi * k / 6), r * math.sin(math.pi / 12 + math.pi * k / 6), z] for k in range(12)]
    return pts + [[0.0, 0.0, 2 * EGG_C]]


def _egg_collider(A, h, pm):
    A.make_collider(h, pm, .0003)


def _seat(A, P, x, y, pm, mat=None):
    pts = [[x + SEAT_R * math.cos(2 * math.pi * k / 16), y + SEAT_R * math.sin(2 * math.pi * k / 16), z] for k in range(16) for z in (BT, BT + SEAT_Z)]
    h = A.hull(P, pts, mat); A.make_collider(h, pm, .0003)


def _socket(A, P, x, y, pm, mat, n=16):
    """A tray cup's socket: n segments of two convex hulls each, its inside 1 mm outside an egg's lower part (SOCKET),
    from the counter up; outer radius TRAY_RO."""
    half = math.pi / n; zs = BT + SEAT_Z
    (r0, _), (r1, h1), (r2, h2) = SOCKET
    profs = [[(r0, BT), (r0, zs), (r1, zs + h1), (TRAY_RO, BT), (TRAY_RO, zs + h1)],
             [(r1, zs + h1), (r2, zs + h2), (TRAY_RO, zs + h1), (TRAY_RO, zs + h2)]]
    for k in range(n):
        a = 2 * math.pi * k / n
        for m, prof in enumerate(profs):
            pts = []
            for da in (-half, half):
                c_, s_ = math.cos(a + da), math.sin(a + da)
                for rr, z in prof:
                    pts.append([x + rr / math.cos(half) * c_, y + rr / math.cos(half) * s_, z])
            h = A.hull(f"{P}/Seg{k:02d}_{m}", pts, mat); A.make_collider(h, pm, .0003)       # seen as it is: an open cup


def add_task(A, spec):
    """The egg box (static: its body, its top plate round the cups, the seats, the posts), five static eggs, the orange
    egg (a free rigid body), the lid (a rigid body on the declared hinge, post_build), the egg tray (static seats and
    rims)."""
    b = spec["box"]; bx, by = b["center_xy"]; X, Y, H = BOX; top = b["top_z"]
    card = A.mat("EggBoxCard", (.78, .72, .60), .85); dark = A.mat("CupShadow", (.40, .36, .30), .9)
    white = A.mat("EggWhite", (.95, .93, .88), .35); orange = A.mat("EggOrange", (.92, .50, .12), .35)
    pm = A.pmat("egg_box", .6, .55); pm_egg = A.pmat("egg_shell_wet", EGG_MU, EGG_MU, combine="min")
    P = ROOT + "/Box"
    x0, y0 = bx - X / 2, by - Y / 2
    # the body one sees: a floor and four walls, open inside, so that a cup without its egg shows its seat
    A.box(P + "/Body", (bx, by, BT + 0.004), (X, Y, 0.008), card, .003)
    for n_, c, sz in (("F", (x0 + 0.001, by), (0.002, Y)), ("B", (x0 + X - 0.001, by), (0.002, Y)),
                      ("N", (bx, y0 + 0.001), (X, 0.002)), ("P", (bx, y0 + Y - 0.001), (X, 0.002))):
        A.box(P + f"/Wall{n_}Vis", (*c, BT + (H - 0.002) / 2), (*sz, H - 0.002), card, .0005)
    # the top plate round the cups: strips between the square openings
    xs = [x0] + sum([[c[0] - HOLE / 2, c[0] + HOLE / 2] for c in b["cups_xy"][::COLS]], []) + [x0 + X]
    ys = [y0] + sum([[c[1] - HOLE / 2, c[1] + HOLE / 2] for c in b["cups_xy"][:COLS]], []) + [y0 + Y]
    k = 0
    for i in range(len(xs) - 1):
        for j_ in range(len(ys) - 1):
            if i % 2 == 1 and j_ % 2 == 1:
                continue                                              # an opening
            lo, hi = (xs[i], ys[j_]), (xs[i + 1], ys[j_ + 1])
            if hi[0] - lo[0] < 1e-6 or hi[1] - lo[1] < 1e-6:
                continue
            c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, top - 0.001); sz = (hi[0] - lo[0], hi[1] - lo[1], 0.002)
            A.collider_box(P + f"/Top{k:02d}", c, sz, pm, .0003); A.box(P + f"/Top{k:02d}Vis", c, sz, card, .0003); k += 1
    for n_, (x, y) in enumerate(b["cups_xy"]):
        _seat(A, P + f"/Seat{n_}", x, y, pm, card)
        A.prism(P + f"/Cup{n_}", (x, y, BT + 0.0085), HOLE / 2 - 0.001, 0.001, dark, 24)
        if n_ == spec["egg"]["index"]:
            continue
        Q = ROOT + f"/Eggs/E{n_}"
        h = A.hull(Q, [[x + p[0], y + p[1], BT + SEAT_Z + p[2]] for p in egg_points()], white)
        _egg_collider(A, h, pm_egg)
    for n_, (x, y, r) in enumerate(b["posts_xyr"]):                  # the posts between the cups
        r_top = POST_R[1] if r > EDGE_R else EDGE_R
        pts = [[x + rr * math.cos(2 * math.pi * k / 16), y + rr * math.sin(2 * math.pi * k / 16), z]
               for k in range(16) for rr, z in ((r, top - 0.002), (r_top, top + POST_H))]
        h = A.hull(P + f"/Post{n_}", pts, card); A.make_collider(h, pm, .0003)
    # ---- the orange egg: a free rigid body (origin = the middle of its underside) on its seat
    E = PARTS["egg"]; ex, ey = spec["egg"]["xy"]
    ep = S._rigid(A, E, (ex, ey, BT + SEAT_Z), 0.0, EGG_MASS)
    m_ = UsdPhysics.MassAPI(ep)                         # the yolk end low (centre of mass 25 mm up, 3.5 mm below its middle),
    m_.CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, EGG_COM_Z))   # inertia x3 and some angular damping: solver stability
    m_.CreateDiagonalInertiaAttr(Gf.Vec3f(3.9e-5, 3.9e-5, 2.9e-5))        # for a 50 g part squeezed between two stiff jaws
    PhysxSchema.PhysxRigidBodyAPI(ep).CreateAngularDampingAttr(2.0)
    he = A.hull(E + "/Shell", egg_points(), orange); _egg_collider(A, he, pm_egg)
    A.collider_box(E + "/Foot", (0.0, 0.0, 0.0005), (0.009, 0.009, 0.001), pm_egg, .0003)   # a box foot under its flat:
                                                                                         # it stands (a hull flat alone tipped)
    # ---- the lid: a rigid body (origin = the middle of the box's top), on the declared hinge
    L = PARTS["lid"]
    lp = S._rigid(A, L, (bx, by, top), 0.0, LID_MASS)
    pl = A.pmat("egg_lid", .6, .55)
    for n_, c, sz in (("Top", (0.0, 0.0, LID_H - LID_T / 2), (X, Y, LID_T)),
                      ("Front", (-X / 2 + LID_T / 2, 0.0, LID_H / 2), (LID_T, Y, LID_H)), ("Back", (X / 2 - LID_T / 2, 0.0, LID_H / 2), (LID_T, Y, LID_H)),
                      ("SideN", (0.0, -Y / 2 + LID_T / 2, LID_H / 2), (X - 2 * LID_T, LID_T, LID_H)), ("SideP", (0.0, Y / 2 - LID_T / 2, LID_H / 2), (X - 2 * LID_T, LID_T, LID_H)),
                      ("Tab", (-X / 2 - TAB[0] / 2, 0.0, LID_H - TAB[2] / 2), TAB)):
        A.collider_box(L + f"/{n_}Col", c, sz, pl, .0003)
        A.box(L + f"/{n_}Vis", c, sz, card, .0005)
    A.box(L + "/Label", (0.0, 0.0, LID_H + 0.0001), (0.060, 0.090, 0.0002), A.mat("EggLabel", (.20, .45, .25), .6), .0001)
    UsdPhysics.FilteredPairsAPI.Apply(lp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])        # the hinge guides it
    # ---- the egg tray: two cups (a seat and a rim each) on a base
    t = spec["tray"]; T = ROOT + "/Tray"; tx, ty = t["center_xy"]
    tm = A.mat("EggTrayWhite", (.88, .88, .86), .5)
    A.box(T + "/Base", (tx, ty, BT + 0.004), (0.064, 0.124, 0.008), tm, .003)
    A.collider_box(T + "/BaseCol", (tx, ty, BT + 0.004), (0.064, 0.124, 0.008), pm, .0003)
    for s_, key in (("L", "left_xy"), ("R", "right_xy")):
        x, y = t[key]
        _seat(A, T + f"/Seat{s_}", x, y, pm, A.mat("TrayInner", (.55, .55, .53), .6))
        _socket(A, T + f"/Socket{s_}", x, y, pm, tm)
    A.box(T + "/LeftMark", (tx + 0.029, t["left_xy"][1], BT + 0.0081), (0.004, 0.010, 0.0002), A.mat("MarkBlue", (.15, .30, .75), .5), .0001)   # on the side the cameras see
    return {"box": P, "egg": E, "lid": L, "tray": T}


def post_build(H, spec):
    """Declared mechanism: the lid's hinge = a revolute joint world -> lid about y at the box's back top edge (0 to 120 deg)."""
    stage = H["stage"]; hx, hy, hz = spec["box"]["hinge_xyz"]; bx, by = spec["box"]["center_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    h = UsdPhysics.RevoluteJoint.Define(stage, HINGE_J)
    h.GetBody1Rel().SetTargets([Sdf.Path(PARTS["lid"])])
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(OPEN_MAX)
    h.CreateLocalPos0Attr(Gf.Vec3f(float(hx), float(hy), float(hz))); h.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    h.CreateLocalPos1Attr(Gf.Vec3f(float(hx - bx), float(hy - by), 0.0)); h.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(h.GetPrim())
    h.CreateCollisionEnabledAttr(False); h.CreateJointEnabledAttr(True)
    return {"lid_hinge": HINGE_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Eggs/" in p: return "other egg"
    if "/Tray" in p: return "tray"
    if "/Box" in p: return "box"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def lid_angle(st):
    d = _R(st["quat_wxyz"]) @ np.array([-1.0, 0.0, 0.0])
    return math.degrees(math.atan2(float(d[2]), float(-d[0])))


def egg_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    c = p + R @ np.array([0.0, 0.0, EGG_C])
    t = spec["tray"]
    return {"p": p, "c": c, "tilt": tilt, "lift": float(p[2] - spec["egg"]["bottom_z"]),
            "slot_r": float(np.hypot(c[0] - t["left_xy"][0], c[1] - t["left_xy"][1])), "slot_up": float(p[2] - t["seat_z"])}


def extra_state(env):
    """30 Hz: lid_deg (how far the box's lid is open), egg_lift_mm (the orange egg's bottom above its seat in the box),
    slot_r_mm (its middle from the left slot's axis), slot_up_mm (its bottom above the slot's seat), egg_tilt_deg; the
    events box_opened (90 deg), egg_lifted (20 mm)."""
    st = getattr(env, "_eg", None)
    if st is None:
        st = env._eg = {"opened": False, "lifted": False}
    a = lid_angle(env.part_state("lid")); g = egg_geom(env.spec, env.part_state("egg"))
    if not st["opened"] and a > 90.0:
        st["opened"] = True
        env.event("box_opened", deg=round(a, 1), label="the egg box is open")
    if not st["lifted"] and g["lift"] > 0.020:
        st["lifted"] = True
        env.event("egg_lifted", label="the orange egg is lifted")
    return {"lid_deg": round(a, 2), "egg_lift_mm": round(1000 * g["lift"], 2), "slot_r_mm": round(1000 * g["slot_r"], 2),
            "slot_up_mm": round(1000 * g["slot_up"], 2), "egg_tilt_deg": round(g["tilt"], 2)}


def hud(env):
    try:
        a = lid_angle(env.part_state("lid")); g = egg_geom(env.spec, env.part_state("egg"))
        return f"Measured: lid {a:.0f} deg open · orange egg {1000 * g['lift']:.0f} mm up, {1000 * g['slot_r']:.0f} mm from the left slot"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("egg")["pos"], float) + np.array([0.0, 0.0, EGG_C])


def privileged_observation(env):
    sp = env.spec; b = sp["box"]; eg = sp["egg"]; t = sp["tray"]
    es = env.part_state("egg"); ls = env.part_state("lid"); a = lid_angle(ls)
    R = _R(ls["quat_wxyz"]); lp = np.asarray(ls["pos"], float)
    tab = lp + R @ np.array([-BOX[0] / 2 - TAB[0] / 2, 0.0, LID_H - TAB[2] / 2])
    objs = {"egg": {"pos": np.round(es["pos"], 5).tolist(), "quat_wxyz": np.round(es["quat_wxyz"], 5).tolist(),
                    "widest_d_m": round(2 * EGG_A * math.cos(math.radians(8.0)), 5), "height_m": 2 * EGG_C, "mass_kg": EGG_MASS, "friction": EGG_MU, "index": eg["index"],
                    "note": "pos = the middle of the orange egg's underside; widest at half its height; wet (friction 0.15); how "
                            "hard it can be squeezed before it cracks is not reported"},
            "lid": {"pos": np.round(lp, 5).tolist(), "quat_wxyz": np.round(ls["quat_wxyz"], 5).tolist(), "open_deg": round(a, 2),
                    "tab_mid_xyz": np.round(tab, 5).tolist(), "size_m": [BOX[0], BOX[1], LID_H], "tab_m": list(TAB), "mass_kg": LID_MASS,
                    "note": "pos = the middle of the box's top (the lid's bottom edge plane, closed); it turns about hinge_xyz (axis y; "
                            "opening lifts the front and its tab, which sticks out at the top of the front); past about 58 deg it "
                            "falls onto its stop at 120, short of that it falls shut"}}
    fx = {"box": {"center_xy": b["center_xy"], "size_m": list(BOX), "top_z": b["top_z"], "cups_xy": b["cups_xy"], "seat_z": b["seat_z"],
                  "hinge_xyz": b["hinge_xyz"], "open_max_deg": OPEN_MAX, "posts_xyr": b["posts_xyr"], "post_top_z": b["post_top_z"],
                  "note": "rows along x, columns along y; every egg stands on a seat in its cup (its underside at seat_z); posts (x, "
                          "y, radius at the box) stand between the cups; the five white eggs and the box do not move"},
          "tray": {"center_xy": t["center_xy"], "left_slot_xy": t["left_xy"], "right_slot_xy": t["right_xy"], "seat_z": t["seat_z"],
                   "socket_r_h_m": t["socket_r_h"], "cup_r_m": t["cup_r"], "cup_top_z": t["cup_top_z"],
                   "note": "left = +y; a cup is a seat (its top at seat_z) in a socket whose inside (radius, height above the seat) "
                           "stays 1 mm outside an egg's lower part"},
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


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand
    is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "box_top": ((0.36, -0.02, BT + 0.50), (0.47, 0.06, BT + 0.05), 30.0),
        "box_side": ((0.47, -0.35, BT + 0.15), (0.47, 0.06, BT + 0.05), 30.0),
        "tray": ((0.55, -0.45, BT + 0.35), (0.38, -0.22, BT + 0.03), 26.0),
    }
