"""Scene module of the RoboDIY Exam task muffin-tray-from-the-oven.

Pull the hot muffin tray out of the toaster oven onto its open door, touching it only with a tool and without bending it.

A kitchen counter by the window. On it stands a toaster oven (340 x 460 x 250 mm) with its door open: the door lies
2 mm below the oven's rack and reaches 250 mm out in front. On the rack, 30-60 mm inside the opening, sits a muffin tray
(200 x 280 mm, 1.4 kg with six muffins in two rows of three), just out of the oven at 180 C: the robot's own fingers and
arm must not touch it. Its front margin has a handle slot (18 x 30 mm). The oven's cavity is 180 mm tall: the hand does
not fit in. Baked-on grease holds the tray on the rack: it slides only when pulled hard enough (hidden: 6-14 N on top of
its friction), and pulled with more than 25 N its thin rim bends.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or the tray
can touch is a real PhysX collider (the counter; the oven's walls, rack and door: static; the tray: a rigid body: its
sheet, skirts, cups and muffins); the kitchen around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the baked-on grease, a D6 joint world -> tray that keeps it
square on the rack (transY and the three rotations locked; transZ free) with a capped linear drive along x (velocity
target 0, damping 1e4, force cap = the hidden stick): the tray slides only while pulled with more than the cap. Once
the tray is entirely out of the oven the runtime hook lowers the joint's break force and torque: it lets go.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "muffin-tray-from-the-oven"
TITLE = "Muffin tray from the oven"
GOAL = "Pull the hot muffin tray out of the toaster oven onto its open door, touching it only with a tool and without bending it."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 70000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the grease's hold is hidden (a capped slide drive)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the baked-on tray holds on the rack."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.20, -1.05, 1.30), (0.62, 0.0, 0.92), 30.0)
PIP_OFF = (-0.14, -0.16, 0.08)
PIP_FOCAL = 34.0
PARTS = {"tray": ROOT + "/Tray"}
SEALABLE = {"tray": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
STICK_J = ROOT + "/Mech/Grease"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
OVEN = (0.34, 0.46, 0.25)                     # the oven's outside: depth (x), width (y), height (z, above its feet)
FEET, WALL = 0.015, 0.010
CAV_Y, CAV_Z0, CAV_Z1 = 0.19, 0.035, 0.215    # the cavity: half width; floor and ceiling above the counter
RACK_Z = 0.085                                # the rack's top above the counter
DOOR_DROP = 0.002                             # the open door's top this far below the rack's (no seam to snag on)
DOOR_L = 0.25                                 # the open door reaches this far out in front of the oven
TRAY = (0.200, 0.280, 0.032)                  # the tray: depth (x), width (y), height to its sheet's top
SHEET_T, SKIRT = 0.002, 0.025                 # the sheet's thickness; the skirts hang this far below it
CUP_R, CUP_RB = 0.033, 0.025                  # a cup: radius at the sheet, at its bottom
CUPS_X, CUPS_Y = (-0.020, 0.056), (-0.078, 0.0, 0.078)
MUFFIN_H = 0.026
SLOT = (-0.080, 0.018, 0.030)                 # the handle slot: centre x (tray frame), size along x, along y
TRAY_MASS, TRAY_MU = 1.4, 0.30
STICK = (6.0, 14.0)                           # the grease's hold, on top of the friction (N; hidden)
BEND_N = 25.0                                 # pulled harder than this, the rim bends


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    ox, oy = 0.70 + j(0.010), 0.02 + j(0.015)
    depth = float(rng.uniform(0.030, 0.060))  # the tray's front edge inside the opening
    stick = float(rng.uniform(*STICK))        # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    tx = ox + depth + TRAY[0] / 2
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + FEET + OVEN[2] + 0.06,
        "oven": {"front_x": round(ox, 5), "center_y": round(oy, 5), "size": list(OVEN), "top_z": round(BT + FEET + OVEN[2], 5),
                 "cavity": {"x": r5([ox, ox + OVEN[0] - WALL]), "y": r5([oy - CAV_Y, oy + CAV_Y]), "z": r5([BT + CAV_Z0, BT + CAV_Z1])},
                 "rack_top_z": round(BT + RACK_Z, 5), "door": {"x": r5([ox - DOOR_L, ox]), "y": r5([oy - 0.21, oy + 0.21]), "top_z": round(BT + RACK_Z - DOOR_DROP, 5)}},
        "tray": {"start_xy": r5([tx, oy]), "size": list(TRAY), "mass": TRAY_MASS, "mu": TRAY_MU, "depth_inside_m": round(depth, 5),
                 "slot": {"center_x_local": SLOT[0], "size": [SLOT[1], SLOT[2]]}, "stick_N": round(stick, 3), "bend_N": BEND_N},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["tray.stick_N (how hard the baked-on grease holds the tray on the rack while it slides)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 1.00], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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
def _frustum(n, r0, z0, r1, z1, x=0.0, y=0.0):
    return [[x + r * math.cos(2 * math.pi * k / n), y + r * math.sin(2 * math.pi * k / n), z] for k in range(n) for r, z in ((r0, z0), (r1, z1))]


def add_oven(A, spec):
    """The toaster oven (static): walls, floor and ceiling round the cavity (colliders), the rack (a plate collider under
    visual wires), the open door 2 mm below the rack (a collider), the control panel and elements (visual)."""
    o = spec["oven"]; ox, oy = o["front_x"], o["center_y"]; D, W, H = OVEN
    steel = A.mat("OvenSteel", (.70, .71, .72), .3, .85); black = A.mat("OvenBlack", (.06, .06, .07), .5)
    inner = A.mat("OvenInner", (.30, .29, .28), .6, .3); glass = A.mat("OvenGlass", (.10, .12, .13), .05)   # opaque: a see-through one is drawn over the tray on it
    pm = A.pmat("oven_steel", .5, .45)
    P = ROOT + "/Oven"; z0 = BT + FEET; z1 = z0 + H; cx = ox + D / 2
    parts = [("Floor", (cx, oy, (z0 + BT + CAV_Z0) / 2), (D, W, BT + CAV_Z0 - z0), steel),
             ("Ceiling", (cx, oy, (BT + CAV_Z1 + z1) / 2), (D, W, z1 - BT - CAV_Z1), steel),
             ("Back", (ox + D - WALL / 2, oy, (z0 + z1) / 2), (WALL, W, H), steel),
             ("SideL", (cx, oy + (CAV_Y + W / 2) / 2, (z0 + z1) / 2), (D, W / 2 - CAV_Y, H), steel),
             ("SideR", (cx, oy - (CAV_Y + W / 2) / 2, (z0 + z1) / 2), (D, W / 2 - CAV_Y, H), steel)]
    for n_, c, sz, m in parts:
        A.box(P + f"/{n_}", c, sz, m, .002); A.collider_box(P + f"/{n_}Col", c, sz, pm, .0005)
    lx, lz, lt = cx, BT + (CAV_Z0 + CAV_Z1) / 2, 0.001   # the lining: 1 mm sheets on the cavity's walls (visual; the cavity is open)
    for n_, c, sz in (("Back", (ox + D - WALL - lt / 2, oy, lz), (lt, 2 * CAV_Y, CAV_Z1 - CAV_Z0)),
                      ("Floor", (lx, oy, BT + CAV_Z0 + lt / 2), (D - WALL - 0.010, 2 * CAV_Y, lt)), ("Ceiling", (lx, oy, BT + CAV_Z1 - lt / 2), (D - WALL - 0.010, 2 * CAV_Y, lt)),
                      ("L", (lx, oy + CAV_Y - lt / 2, lz), (D - WALL - 0.010, lt, CAV_Z1 - CAV_Z0)), ("R", (lx, oy - CAV_Y + lt / 2, lz), (D - WALL - 0.010, lt, CAV_Z1 - CAV_Z0))):
        A.box(P + f"/Lining{n_}", c, sz, inner, .0002)
    A.box(P + "/Panel", (ox - 0.001, oy - (CAV_Y + W / 2) / 2, (z0 + z1) / 2), (0.002, W / 2 - CAV_Y - 0.004, H - 0.02), black, .001)
    for k, zz in enumerate((z1 - 0.06, z1 - 0.13)):
        A.box(P + f"/Knob{k}", (ox - 0.010, oy - (CAV_Y + W / 2) / 2, zz), (0.018, 0.022, 0.022), black, .008)
    glow = A.mat("OvenElement", (.6, .2, .05), .5, 0, emissive=(3.0, 0.8, 0.15))
    for k in range(3):
        A.box(P + f"/Element{k}", (ox + 0.05 + 0.11 * k, oy, BT + CAV_Z1 - 0.008), (0.006, 2 * CAV_Y - 0.03, 0.006), glow, .002)
    for f_ in ((ox + 0.02, oy - W / 2 + 0.03), (ox + 0.02, oy + W / 2 - 0.03), (ox + D - 0.02, oy - W / 2 + 0.03), (ox + D - 0.02, oy + W / 2 - 0.03)):
        A.box(P + "/Foot_%d_%d" % (int(1000 * f_[0]), int(1000 * f_[1] + 1000)), (f_[0], f_[1], BT + FEET / 2), (0.03, 0.03, FEET), black, .003)
    # the rack: a plate collider under its wires
    rz = BT + RACK_Z; rx0, rx1 = ox, ox + D - WALL - 0.005
    A.collider_box(P + "/RackCol", ((rx0 + rx1) / 2, oy, rz - 0.002), (rx1 - rx0, 2 * CAV_Y - 0.01, 0.004), A.pmat("oven_rack", TRAY_MU, TRAY_MU), .0005)
    wire = A.mat("RackWire", (.80, .80, .78), .3, .9)
    for k in range(11):
        A.box(P + f"/RackW{k}", ((rx0 + rx1) / 2, oy - 0.15 + 0.03 * k, rz - 0.0015), (rx1 - rx0, 0.003, 0.003), wire, .001)
    for k in range(3):
        A.box(P + f"/RackX{k}", (rx0 + 0.02 + 0.13 * k, oy, rz - 0.0045), (0.004, 2 * CAV_Y - 0.01, 0.004), wire, .001)
    for s_ in (-1, 1):
        A.box(P + f"/RackRail{'LR'[s_ > 0]}", ((rx0 + rx1) / 2, oy + s_ * (CAV_Y - 0.006), rz - 0.004), (rx1 - rx0, 0.012, 0.008), wire, .001)
    # the open door, level with the rack
    d = o["door"]; dz = d["top_z"]
    A.box(P + "/Door", ((d["x"][0] + d["x"][1]) / 2, oy, dz - 0.006), (DOOR_L, 0.42, 0.012), steel, .003)
    A.box(P + "/DoorGlass", ((d["x"][0] + d["x"][1]) / 2 + 0.01, oy, dz + 0.0002), (DOOR_L - 0.07, 0.34, 0.0004), glass, .0002)
    A.collider_box(P + "/DoorCol", ((d["x"][0] + d["x"][1]) / 2, oy, dz - 0.006), (DOOR_L, 0.42, 0.012), A.pmat("oven_door", TRAY_MU, TRAY_MU), .0005)
    A.box(P + "/DoorHandle", (d["x"][0] + 0.015, oy, dz - 0.030), (0.016, 0.30, 0.016), black, .004)
    for s_ in (-1, 1):
        A.box(P + f"/DoorArm{'LR'[s_ > 0]}", (ox - 0.04, oy + s_ * 0.20, (BT + FEET + dz) / 2), (0.08, 0.008, dz - BT - FEET), steel, .002)
    return {"oven": P}


def add_task(A, spec):
    """The oven (static) and the tray: a rigid body (origin = the middle of its underside, the cups' bottoms) with its
    sheet (the front margin round the handle slot, the rest), skirts, six cups and six muffins as colliders."""
    info = {"oven": add_oven(A, spec)}
    t = spec["tray"]; tx, ty = t["start_xy"]; X, Y, Hh = TRAY
    tin = A.mat("TrayTin", (.46, .45, .44), .35, .8); dark = A.mat("TrayCupDark", (.22, .21, .20), .5, .6)
    muf = A.mat("MuffinTop", (.62, .38, .16), .8); pm = A.pmat("tray_tin", TRAY_MU, TRAY_MU)
    T = PARTS["tray"]
    S._rigid(A, T, (tx, ty, BT + RACK_Z), 0.0, TRAY_MASS)
    zt = Hh - SHEET_T / 2; sx0, sx1 = SLOT[0] - SLOT[1] / 2, SLOT[0] + SLOT[1] / 2; fm = CUPS_X[0] - CUP_R - 0.003
    sheet = [("SheetFront", ((-X / 2 + sx0) / 2, 0.0), (sx0 + X / 2, Y)), ("SheetMid", ((sx1 + fm) / 2, 0.0), (fm - sx1, Y)),
             ("SheetL", (SLOT[0], (SLOT[2] / 2 + Y / 2) / 2), (SLOT[1], Y / 2 - SLOT[2] / 2)),
             ("SheetR", (SLOT[0], -(SLOT[2] / 2 + Y / 2) / 2), (SLOT[1], Y / 2 - SLOT[2] / 2)),
             ("SheetBack", ((fm + X / 2) / 2, 0.0), (X / 2 - fm, Y))]
    for n_, (cx, cy), (sx, sy) in sheet:
        A.box(T + f"/{n_}", (cx, cy, zt), (sx, sy, SHEET_T), tin, .0005); A.collider_box(T + f"/{n_}Col", (cx, cy, zt), (sx, sy, SHEET_T), pm, .0004)
    for n_, c, sz in (("SkirtF", (-X / 2 + 0.0005, 0.0, Hh - SKIRT / 2), (0.001, Y, SKIRT)), ("SkirtB", (X / 2 - 0.0005, 0.0, Hh - SKIRT / 2), (0.001, Y, SKIRT)),
                      ("SkirtL", (0.0, Y / 2 - 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT)), ("SkirtR", (0.0, -Y / 2 + 0.0005, Hh - SKIRT / 2), (X, 0.001, SKIRT))):
        A.box(T + f"/{n_}", c, sz, tin, .0003); A.collider_box(T + f"/{n_}Col", c, sz, pm, .0004)
    k = 0
    for cx in CUPS_X:
        for cy in CUPS_Y:
            h = A.hull(T + f"/Cup{k}", _frustum(24, CUP_RB, 0.0, CUP_R, Hh - SHEET_T, cx, cy), dark); A.make_collider(h, pm, .0004)
            pts = [[cx + r * math.cos(2 * math.pi * a / 20), cy + r * math.sin(2 * math.pi * a / 20), Hh + zz]
                   for a in range(20) for r, zz in ((CUP_R + 0.002, 0.0), (CUP_R + 0.004, 0.008), (0.028, 0.018), (0.014, MUFFIN_H))]
            h = A.hull(T + f"/Muffin{k}", pts, muf); A.make_collider(h, pm, .0004)
            k += 1
    A.box(T + "/SlotEdge", (sx0 - 0.0015, 0.0, Hh + 0.0002), (0.003, SLOT[2] + 0.006, 0.0004), dark, .0001)
    return info


def post_build(H, spec):
    """Declared mechanism: the baked-on grease = a D6 joint world -> tray: transY and the rotations locked, transZ free, a
    capped linear drive along x (velocity target 0, damping 1e4, force cap = the hidden stick), breakable at 1e4 N until
    the runtime hook lowers it."""
    stage = H["stage"]; t = spec["tray"]; x, y = t["start_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    f = UsdPhysics.Joint.Define(stage, STICK_J)
    f.GetBody1Rel().SetTargets([Sdf.Path(PARTS["tray"])])
    fp = f.GetPrim()
    for ax in ("transY", "rotX", "rotY", "rotZ"):
        la = UsdPhysics.LimitAPI.Apply(fp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    d = UsdPhysics.DriveAPI.Apply(fp, "transX")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(1.0e4); d.CreateTargetVelocityAttr(0.0)
    d.CreateMaxForceAttr(float(t["stick_N"]))
    PhysxSchema.PhysxJointAPI.Apply(fp)
    f.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(BT + RACK_Z))); f.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    f.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); f.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    f.CreateBreakForceAttr(1.0e4); f.CreateBreakTorqueAttr(1.0e4)
    f.CreateCollisionEnabledAttr(False); f.CreateJointEnabledAttr(True)
    return {"grease": STICK_J}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))




# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Oven/Door" in p: return "oven door"
    if "/Oven/Rack" in p: return "oven rack"
    if "/Oven" in p: return "oven"
    if "/Bench/" in p: return "counter"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def tray_geom(spec, st):
    p = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    o = spec["oven"]; X = TRAY[0]
    return {"p": p, "tilt": tilt, "moved": float(spec["tray"]["start_xy"][0] - p[0]),
            "back_out": float(o["front_x"] - (p[0] + X / 2)), "front_on": float((p[0] - X / 2) - o["door"]["x"][0]),
            "up": float(p[2] - o["door"]["top_z"]),
            "slot": (p + R @ np.array([SLOT[0], 0.0, TRAY[2]])).tolist()}


def extra_state(env):
    """30 Hz: tray_moved_mm (how far the tray has come out), back_out_mm (its back edge in front of the oven's front:
    > 0 = entirely out), front_on_mm (its front edge inside the door's end: >= 0 = on the door), tray_up_mm (its underside
    above the door/rack top), tray_tilt_deg; the events tray_moving (5 mm), tray_out (entirely out: the runtime hook then
    lowers the grease joint's break force and torque)."""
    st = getattr(env, "_mt", None)
    if st is None:
        st = env._mt = {"moving": False, "out": False, "changes": []}
    g = tray_geom(env.spec, env.part_state("tray")); tnow = round(float(env.world.current_time), 4)
    if not st["moving"] and g["moved"] > 0.005:
        st["moving"] = True
        env.event("tray_moving", label="the tray slides")
    if not st["out"] and g["back_out"] > 0.0:
        st["out"] = True
        jt = UsdPhysics.Joint(env.stage.GetPrimAtPath(STICK_J))
        jt.GetBreakForceAttr().Set(0.01); jt.GetBreakTorqueAttr().Set(0.0001)
        st["changes"].append({"joint": STICK_J, "change": "breakForce -> 0.01 N, breakTorque -> 1e-4 N m (the tray is out of the oven)", "t": tnow})
        env.event("tray_out", label="the tray is out of the oven")
    return {"tray_moved_mm": round(1000 * g["moved"], 2), "back_out_mm": round(1000 * g["back_out"], 2), "front_on_mm": round(1000 * g["front_on"], 2),
            "tray_up_mm": round(1000 * g["up"], 2), "tray_tilt_deg": round(g["tilt"], 2)}


def audit_extra(env):
    st = getattr(env, "_mt", None) or {}
    return {"declared_joint_changes": st.get("changes", []),
            "note": "the grease is a D6 joint world -> tray (square on the rack) with a capped linear drive along x (the hidden "
                    "stick); the runtime hook lowers its break force and torque once the tray is out of the oven. No pose writes "
                    "to parts."}


def hud(env):
    try:
        g = tray_geom(env.spec, env.part_state("tray"))
        return f"Measured: tray {1000 * g['moved']:.0f} mm out · its back edge {1000 * g['back_out']:+.0f} mm from the oven's front"
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(tray_geom(env.spec, env.part_state("tray"))["slot"], float)


def privileged_observation(env):
    sp = env.spec; o = sp["oven"]
    ts = env.part_state("tray"); g = tray_geom(sp, ts)
    objs = {"tray": {"pos": np.round(ts["pos"], 5).tolist(), "quat_wxyz": np.round(ts["quat_wxyz"], 5).tolist(), "size_m": list(TRAY),
                     "mass_kg": TRAY_MASS, "friction": TRAY_MU, "slot_top_xyz": np.round(g["slot"], 5).tolist(), "slot_size_m": [SLOT[1], SLOT[2]],
                     "sheet_top_z": round(float(ts["pos"][2]) + TRAY[2], 5), "back_edge_out_m": round(g["back_out"], 5),
                     "note": "pos = the middle of its underside (the cups' bottoms); hot: the robot's own fingers and arm must not "
                             "touch it; slot_top_xyz = the middle of the handle slot at the sheet's top; how hard it is stuck is "
                             "not reported"}}
    fx = {"oven": {"front_x": o["front_x"], "center_y": o["center_y"], "size_m": list(OVEN), "top_z": o["top_z"], "cavity": o["cavity"],
                   "rack_top_z": o["rack_top_z"], "door": o["door"],
                   "note": "the cavity opens toward -x over its whole width and height; the open door's top is 2 mm below the rack's"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21, "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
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
        "oven_front": ((0.30, -0.02, BT + 0.20), (0.76, 0.02, BT + 0.10), 26.0),
        "oven_side": ((0.65, -0.55, BT + 0.25), (0.72, 0.02, BT + 0.10), 28.0),
        "door_top": ((0.52, 0.02, BT + 0.70), (0.58, 0.02, BT + 0.09), 26.0),
    }
