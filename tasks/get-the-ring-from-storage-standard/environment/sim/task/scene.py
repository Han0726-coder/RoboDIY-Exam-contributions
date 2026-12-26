"""Scene module of the RoboDIY Exam task get-the-ring-from-storage.

Fetch the ring out of the locked cash box: find the key under a herb pot, unlock the box, open its lid, take the inner
tray out, put the ring into the jewellery dish, and leave the herb pots as they were.

A room at home. On an oak dresser in front of the robot stands a cash box, screwed down to the dresser top. To its left
stand three terracotta herb pots in a row, 190 mm apart, each on its own thick saucer with a drain hole in its middle
(rims 132 mm across, wider than the stock fingers open). In the drain hole of one of them (hidden: which) stands the
key, its flat bow up in the hollow under the pot. In the solid front of the box an escutcheon goes 30 mm down, 24 mm
across (the closed stock fingers are 18 x 30 mm), to the lock's keyhole; which way the key turns, and how hard, are hidden. The
lid is lacquered, flush with the box's front and has no handle, only a notch in front of its edge; a magnetic catch
(hidden force) holds it even when the lock is open. Under the lid lies a flat tray, flush with the walls round it, a paper
label on it; under the tray, in a block of velvet, a slot 24 x 40 mm and 75 mm deep with the ring at its bottom, held by
the pile (hidden force). To the right of the box: a felt mat for the tray and a jewellery dish for the ring.

Coordinates: metres, Z up; dresser top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part or a tool can
touch is a real PhysX collider; the room is visual only. The saucers, the box's body, the mat and the dish are static.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * Turn: the lock cylinder's revolute joint (world -> cylinder) with a Coulomb friction torque (saturated velocity-0
    drive, hidden 0.08-0.16 N.m) and limits that let it turn only the unlocking way (hidden), 92 deg.
  * Hinge: a revolute joint world -> lid at the box's back top edge, 0 .. 110 deg, lightly damped.
  * Bolt: a fixed joint world -> lid; switched off once the cylinder has turned 85 deg (one declared state change).
  * Catch: the magnet, a D6 joint world -> lid at the lid's front edge that only keeps it from rising; PhysX breaks it
    when the pull exceeds the hidden force (8-14 N).
  * Velvet: a fixed joint world -> ring, breakForce = the hidden hold (0.5-1.5 N); no torque limit in effect.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "get-the-ring-from-storage"
TITLE = "The ring in the cash box: pot, key, lock and lid"
GOAL = ("Fetch the ring out of the locked cash box and put it into the jewellery dish: the key is under one of the herb "
        "pots; lay the box's inner tray on the felt mat, and leave the herb pots standing on their saucers.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
MECH = ROOT + "/Mech"
SEED_BASE = 212000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · lock, hinge, bolt, magnet and velvet hold = declared joints"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: which pot, which way the key turns, how hard lock, catch and velvet hold."
BT = 0.80                                     # dresser top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.78, -1.05, 1.80), (0.36, 0.07, 0.86), 25.0)
PIP_OFF = (-0.14, -0.20, 0.17)
PIP_FOCAL = 38.0
POTS = ("pot0", "pot1", "pot2")
PARTS = {**{k: f"{ROOT}/Pot{i}" for i, k in enumerate(POTS)}, "key": ROOT + "/Key", "lock": ROOT + "/LockCylinder",
         "lid": ROOT + "/Lid", "tray": ROOT + "/InnerTray", "ring": ROOT + "/Ring"}
SEALABLE = {**{k: False for k in PARTS}, "tray": True}          # the lid's hammered lacquer does not seal
DECLARED_JOINTS = [MECH + "/"]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

TOP_X0, TOP_X1, TOP_Y0, TOP_Y1 = -0.34, 0.90, -0.45, 0.72       # dresser top
# herb pots (key-under-the-herb-pot) on thick saucers
SPACING = 0.190
SAUCER = (0.060, 0.068, 0.030, 0.012)         # inner, outer radius, its floor above the dresser, its rim above its floor
HOLE_R = 0.006
FOOT = (0.044, 0.050, 0.018)                  # a pot's foot ring: inner, outer radius, height
BODY = (0.050, 0.060, 0.093)
RIM = (0.066, 0.020)
POT_MASS, POT_MU = (1.2, 1.6), 0.6
REVEAL_UP, REVEAL_MOVE = 0.030, 0.070
# the key: frame origin in its shoulder (the bow's underside), z up to the bow, x across its thickness
BOW = (0.003, 0.020, 0.012)
BLADE = (0.003, 0.008, 0.022)
KEY_MASS = 0.030
# the cash box; its frame: the middle of its underside, x along its depth away from the robot
L, W, H = 0.195, 0.210, 0.108                 # depth, width, height without the lid
X0 = -L / 2
FRONT, LIP, WALL = 0.040, 0.010, 0.008        # the solid front block, the wall behind it, the other walls
LID_T, LID_GAP, LID_MASS = 0.010, 0.0015, 1.0
LOCK_XY = (X0 + 0.020, 0.060)
RECESS_R, RECESS_D = 0.012, 0.030
CYL_D = 0.026                                 # the lock cylinder's length below the recess floor
KEYHOLE = (0.0092, 0.0040)
NOTCH_Y, NOTCH_HW, NOTCH_D, NOTCH_DEEP = -0.035, 0.017, 0.016, 0.019   # before the lid's edge: middle, half width, depth in x, down (9 mm under the lid)
UNLOCK_DEG, KEY_LIMIT_DEG, HINGE_MAX_DEG = 85.0, 92.0, 110.0
INNER_X = ((X0 + FRONT + LIP + L / 2 - WALL) / 2, L - FRONT - LIP - WALL)   # the inside: middle, size in x
INNER_W = W - 2 * WALL
VELVET_Z = 0.085                              # the velvet block's top
SLOT = (0.024, 0.040, 0.075)
TRAY = (INNER_X[1] - 0.005, INNER_W - 0.006, 0.010)
TRAY_MASS = 0.35
LABEL = (0.090, 0.056)
LABEL_SPOTS = {"middle": 0.0, "left": 0.048, "right": -0.048}
LID_D = L - FRONT - LID_GAP
MAT = (0.170, 0.220, 0.002)
RING_RO, RING_RI, RING_H, RING_MASS = 0.0105, 0.0085, 0.004, 0.008
DISH_R, DISH_RIM, DISH_T = 0.045, 0.015, 0.004


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    bx, by, yaw = 0.425 + j(0.010), -0.010 + j(0.010), j(5.0)
    px, py = 0.360 + j(0.008), 0.450 + j(0.008)
    pots = [{"xy": r5([px + (k - 1) * SPACING + j(0.003), py + j(0.003)]), "mass": round(float(rng.uniform(*POT_MASS)), 4)} for k in range(3)]
    under = int(rng.integers(3)); kyaw = j(180.0); kx, ky = j(0.001), j(0.001)
    cyl0 = 40.0 + j(12.0)                     # the keyhole at rest, from the box's depth direction
    sign = 1 if rng.random() < 0.5 else -1
    torque, catch, hold = float(rng.uniform(0.08, 0.16)), float(rng.uniform(8.0, 14.0)), float(rng.uniform(0.5, 1.5))
    label = str(rng.choice(sorted(LABEL_SPOTS)))
    sx, sy = INNER_X[0] + j(0.012), j(0.030)
    rx, ry, ryaw = j(0.001), j(0.003), float(rng.uniform(0.0, 360.0))
    mx, my = 0.420 + j(0.010), -0.275 + j(0.008)
    dx, dy = 0.245 + j(0.008), -0.275 + j(0.010)
    at = lambda x, y: [bx + _rot(yaw, x, y)[0], by + _rot(yaw, x, y)[1]]   # noqa: E731
    sf = BT + SAUCER[2]
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": BT + 0.29,             # the open lid's edge
        "saucers": {"floor_z": round(sf, 5), "rim_z": round(sf + SAUCER[3], 5)},
        "pots": pots, "pot_rim_z": [round(sf + FOOT[2] + BODY[2], 5), round(sf + FOOT[2] + BODY[2] + RIM[1], 5)],
        "key": {"under": under, "xy": r5([pots[under]["xy"][0] + kx, pots[under]["xy"][1] + ky]), "yaw_deg": round(kyaw, 2)},
        "box": {"center_xy": r5([bx, by]), "yaw_deg": round(yaw, 3), "top_z": round(BT + H + LID_T, 5)},
        "lock": {"center_xy": r5(at(*LOCK_XY)), "rim_z": round(BT + H + LID_T, 5), "seat_z": round(BT + H + LID_T - RECESS_D, 5),
                 "rest_deg": round(cyl0, 3), "unlock_sign": sign, "friction_torque_Nm": round(torque, 4)},
        "lid": {"hinge_xy": r5(at(L / 2, 0.0)), "hinge_z": round(BT + H, 5), "catch_N": round(catch, 3)},
        "tray": {"pos": r5(at(INNER_X[0], 0.0) + [BT + VELVET_Z]), "label": label},
        "slot": {"center_xy": r5(at(sx, sy)), "local_xy": r5([sx, sy]), "top_z": round(BT + VELVET_Z, 5), "floor_z": round(BT + VELVET_Z - SLOT[2], 5)},
        "ring": {"pos": r5(at(sx + rx, sy + ry) + [BT + VELVET_Z - SLOT[2]]), "yaw_deg": round(ryaw, 3), "hold_N": round(hold, 3)},
        "mat": {"center_xy": r5([mx, my]), "top_z": round(BT + MAT[2], 5)},
        "dish": {"center_xy": r5([dx, dy]), "r": DISH_R, "top_z": round(BT + DISH_T, 5), "rim_z": round(BT + DISH_RIM, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["key.under (which pot the key is under)", "lock.unlock_sign (which way the key turns)", "lock.friction_torque_Nm",
                   "lid.catch_N (how hard the magnet holds the lid)", "ring.hold_N (how hard the velvet holds the ring)", "pots[*].mass"],
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only room: oak floor, walls, a window, a bookcase, a rug, a picture and a lamp. No task collision."""
    P = "/World/Room"
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):
        A.box(P + f"/Seam{k:02d}", (0.2, -3.2 + 0.58 * k, 0.0002), (7.0, 0.004, 0.0004), A.mat("FloorSeam", (.36, .25, .16), .6), .0001)
    wall = A.mat("RoomWallPaint", (.80, .83, .80), .85)
    A.box(P + "/WallBehind", (TOP_X1 + 0.12, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/SideWallL", (0.2, 1.8, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/BackWall", (-2.2, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/Window", (0.10, 1.735, 1.65), (1.10, 0.01, 0.90), A.mat("WindowDay", (.75, .85, .95), .2, 0, emissive=(1.7, 1.9, 2.2)), .002)
    A.box(P + "/WindowFrame", (0.10, 1.74, 1.65), (1.18, 0.012, 0.98), A.mat("WindowFrame", (.95, .95, .93), .5), .002)
    A.box(P + "/Picture", (TOP_X1 + 0.05, 0.10, 1.55), (0.02, 0.50, 0.36), A.mat("PictureFrame", (.30, .20, .12), .5), .004)
    A.box(P + "/PictureInside", (TOP_X1 + 0.039, 0.10, 1.55), (0.002, 0.44, 0.30), A.mat("PictureSea", (.30, .48, .58), .6), .001)
    shelf = A.mat("BookcaseWhite", (.90, .89, .86), .6)
    A.box(P + "/Bookcase", (-1.40, 1.55, 0.95), (0.80, 0.34, 1.90), shelf, .004)
    cols = [(.55, .12, .10), (.12, .28, .50), (.20, .45, .25), (.80, .62, .20), (.30, .30, .32), (.60, .40, .55)]
    for r in range(4):
        for k in range(9):
            h = 0.20 + 0.03 * ((k * 7 + r * 3) % 4)
            A.box(P + f"/Book{r}_{k}", (-1.72 + 0.075 * k, 1.36, 0.30 + 0.45 * r + h / 2), (0.05, 0.10, h), A.mat(f"Book{(r + k) % 6}", cols[(r + k) % 6], .6), .002)
    A.box(P + "/Rug", (-0.30, 0.10, 0.003), (1.80, 1.30, 0.006), A.mat("RugGrey", (.42, .44, .46), .95), .001)
    A.prism(P + "/LampFoot", (0.76, 0.60, BT + 0.012), 0.06, 0.024, A.mat("LampBrass", (.70, .55, .28), .35, .8), 24)
    A.prism(P + "/LampPost", (0.76, 0.60, BT + 0.16), 0.008, 0.28, A.mat("LampBrass", (.70, .55, .28), .35, .8), 12)
    A.prism(P + "/LampShade", (0.76, 0.60, BT + 0.36), 0.10, 0.14, A.mat("LampShade", (.93, .88, .76), .9), 32, r_top=0.07)
    return {"props": []}


def add_dresser(A, spec):
    """The dresser: a 40 mm oak top (collider) on a drawer front, the robot's riser plate."""
    oak = A.mat("DresserOak", (.62, .45, .28), .45); front = A.mat("DresserFront", (.54, .38, .23), .5)
    cx, cy, lx, ly = (TOP_X0 + TOP_X1) / 2, (TOP_Y0 + TOP_Y1) / 2, TOP_X1 - TOP_X0, TOP_Y1 - TOP_Y0
    A.box(ROOT + "/Dresser/Top", (cx, cy, BT - 0.02), (lx, ly, 0.04), oak, .003, .6)
    A.collider_box(ROOT + "/Dresser/TopCol", (cx, cy, BT - 0.02), (lx, ly, 0.04), A.pmat("dresser", .5, .45))
    A.box(ROOT + "/Dresser/Body", (cx, cy, (BT - 0.04) / 2 + 0.04), (lx - 0.04, ly - 0.04, BT - 0.12), front, .006)
    for k in range(3):
        A.box(ROOT + f"/Dresser/Knob{k}", (cx - 0.35 + 0.35 * k, TOP_Y0 + 0.01, 0.55), (0.03, 0.03, 0.03), A.mat("LampBrass", (.70, .55, .28), .35, .8), .008)
    A.box(ROOT + "/Dresser/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"top_z": BT}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("OakFloor", (.55, .40, .26), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["dresser"] = add_dresser(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    add_pots(A, spec); add_key(A, spec); add_box(A, spec); add_lid_tray_ring(A, spec); add_mat_dish(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1):
    return [[x, y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003):
    """A ring of sectors of a shell of revolution: prof = [(r_in, r_out, z), ...] from bottom to top; one convex piece per
    sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = [[r * math.cos(a), r * math.sin(a), z] for (ri, ro, z) in (prof[m], prof[m + 1]) for a in (a0, a1)
                   for r in ((ri * c if pm is not None else ri), ro)]
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _block(A, path, lo, hi, look, pm, offset=0.0004, bevel=.0004):
    """A box from corner lo to corner hi: visual and collider."""
    c = [(a + b) / 2 for a, b in zip(lo, hi)]; s = [b - a for a, b in zip(lo, hi)]
    A.box(path, c, s, look, bevel); A.collider_box(path + "Col", c, s, pm, offset)


def add_pots(A, spec):
    """Three saucers (static, a drain hole through each) and three herb pots (rigid bodies, origin = the middle of the foot
    ring's underside: 16 foot sectors, the body and the rim convex; soil and herbs visual)."""
    glaze = A.mat("SaucerGlaze", (.38, .50, .47), .4); dark = A.mat("HoleDark", (.04, .04, .04), .8); ps = A.pmat("saucer", .6, .55)
    terra = A.mat("Terracotta", (.72, .38, .22), .8); soil = A.mat("PotSoil", (.20, .14, .09), .95)
    leaf = A.mat("BasilLeaf", (.20, .48, .16), .6); stem = A.mat("HerbStem", (.30, .45, .18), .6); pp = A.pmat("terracotta", POT_MU, POT_MU - 0.05)
    ri, ro, sf, sr = SAUCER; z1 = FOOT[2]; z2 = z1 + BODY[2]; z3 = z2 + RIM[1]
    for k, pt in enumerate(spec["pots"]):
        x, y = pt["xy"]; P = f"{ROOT}/Saucer{k}"
        A.xform(P, (x, y, BT), 0.0)
        for look, pm, n, nm in ((glaze, None, 48, "V"), (None, ps, 24, "C")):
            _shell(A, P + "/Floor" + nm, [(HOLE_R, ro, 0.0), (HOLE_R, ro, sf)], n, pm=pm, look=look)
            _shell(A, P + "/Rim" + nm, [(ri, ro, sf), (ri, ro, sf + sr)], n, pm=pm, look=look)
        A.prism(P + "/Hole", (0, 0, 0.0005), HOLE_R, 0.001, dark, 24)
        Q = PARTS[POTS[k]]
        S._rigid(A, Q, (x, y, BT + sf), 0.0, float(pt["mass"]))
        half = math.pi / 16
        for s in range(16):
            a = 2 * math.pi * s / 16
            pts = [[rr / math.cos(half) * math.cos(a + da), rr / math.cos(half) * math.sin(a + da), z] for da in (-half, half) for rr in FOOT[:2] for z in (0.0, z1)]
            A.make_collider(A.hull(f"{Q}/Foot{s:02d}", pts, terra), pp, .0003)
        A.make_collider(A.hull(Q + "/Body", _prism(_poly(BODY[0], 32), z1, z1 + 1e-4) + _prism(_poly(BODY[1], 32), z2 - 1e-4, z2), terra), pp, .0004)
        A.make_collider(A.hull(Q + "/Rim", _prism(_poly(RIM[0], 40), z2, z3), terra), pp, .0004)
        A.prism(Q + "/Soil", (0.0, 0.0, z3 + 0.0005), RIM[0] - 0.006, 0.001, soil, 32)
        for m in range(7):                                             # herbs (visual)
            a = 2 * math.pi * m / 7 + 0.3 * k
            A.prism(Q + f"/Stem{m}", (0.012 * math.cos(a), 0.012 * math.sin(a), z3 + 0.030), 0.002, 0.060, stem, 6)
            A.box(Q + f"/Leaf{m}", (0.030 * math.cos(a), 0.030 * math.sin(a), z3 + 0.040 + 0.008 * (m % 3)), (0.036, 0.022, 0.002), leaf, .001)


def add_key(A, spec):
    """The key: a rigid body, its flat bow a box, its blade a box tapered at its tip."""
    k = spec["key"]; K = PARTS["key"]; brass = A.mat("KeyBrass", (.78, .62, .25), .3, .9); pm = A.pmat("key_brass", .35, .30)
    S._rigid(A, K, (k["xy"][0], k["xy"][1], BT + SAUCER[2]), float(k["yaw_deg"]), KEY_MASS)
    bow = [[x, y, z] for x in (-BOW[0] / 2, BOW[0] / 2) for y in (-BOW[1] / 2, BOW[1] / 2) for z in (0.0, BOW[2])]
    tx, ty, tl = BLADE
    blade = [[sx * tx / 2, sy * ty / 2, z] for sx in (-1, 1) for sy in (-1, 1) for z in (0.0, -tl + 0.003)]
    blade += [[sx * (tx / 2 - 0.0008), sy * (ty / 2 - 0.0015), -tl] for sx in (-1, 1) for sy in (-1, 1)]
    for n, p in (("Bow", bow), ("Blade", blade)):
        _hull(A, f"{K}/{n}Col", p, pm=pm, offset=.0002); _hull(A, f"{K}/{n}", p, brass)
    A.box(K + "/Mark", (0, 0, BOW[2] + 0.0001), (0.001, 0.012, 0.0002), A.mat("KeyInk", (.25, .15, .08), .6), .0001)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(K)).CreateAngularDampingAttr(0.5)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(K)).CreateEnableSpeculativeCCDAttr(True)      # dropped in, it must not sink into the lock


def add_box(A, spec):
    """The cash box's body (static): a solid front block with the escutcheon and the notch before the lid's edge, four walls
    and the velvet block with the ring's slot; and the lock cylinder (a rigid body on the Turn joint)."""
    b = spec["box"]; P = ROOT + "/CashBox"
    A.xform(P, (*b["center_xy"], BT), b["yaw_deg"])
    steel = A.mat("CashBoxGrey", (.20, .22, .24), .35, .7); chrome = A.mat("Chrome", (.78, .79, .80), .2, 1.); dark = A.mat("HoleDark", (.04, .04, .04), .8)
    velvet = A.mat("VelvetRed", (.42, .04, .08), .95); pm = A.pmat("cashbox_steel", .3, .25); pv = A.pmat("velvet", .5, .45)
    T = H + LID_T; xl, yl = LOCK_XY; q = RECESS_R + 0.0005; xf = X0 + FRONT; xn = xf - NOTCH_D; zn = T - NOTCH_DEEP; hw = W / 2
    n0, n1 = NOTCH_Y - NOTCH_HW, NOTCH_Y + NOTCH_HW; xi = xf + LIP; xb = L / 2 - WALL; seat = T - RECESS_D; cb = seat - CYL_D - 0.002
    for n, lo, hi in (("FrontA", (X0, -hw, 0), (xf, n0, T)), ("FrontB", (X0, n0, 0), (xn, n1, T)), ("NotchFloor", (xn, n0, 0), (xi, n1, zn)),
                      ("FrontC", (X0, n1, 0), (xf, yl - q, T)), ("FrontD", (X0, yl - q, 0), (xl - q, yl + q, T)),
                      ("FrontE", (xl + q, yl - q, 0), (xf, yl + q, T)), ("LockFloor", (xl - q, yl - q, 0), (xl + q, yl + q, cb)),
                      ("FrontF", (X0, yl + q, 0), (xf, hw, T)), ("LipA", (xf, -hw, 0), (xi, n0, H)), ("LipB", (xf, n1, 0), (xi, hw, H)),
                      ("SideR", (xi, -hw, 0), (L / 2, -hw + WALL, H)), ("SideL", (xi, hw - WALL, 0), (L / 2, hw, H)),
                      ("Back", (xb, -hw + WALL, 0), (L / 2, hw - WALL, H))):
        _block(A, f"{P}/{n}", lo, hi, steel, pm)
    A.box(P + "/NotchShade", ((xn + xf) / 2, NOTCH_Y, zn + 0.0002), (NOTCH_D - 0.001, 2 * NOTCH_HW - 0.001, 0.0004), dark, .0001)
    A.xform(P + "/Escutcheon", (xl, yl, 0), 0.0)
    _shell(A, P + "/Escutcheon/Col", [(RECESS_R, q * 1.42, cb), (RECESS_R, q * 1.42, T)], 20, pm=pm)
    _shell(A, P + "/Escutcheon/Wall", [(RECESS_R, q * 1.42, cb), (RECESS_R, q * 1.42, T - 0.0002)], 40, look=steel)
    _shell(A, P + "/Escutcheon/Rosette", [(RECESS_R, RECESS_R + 0.004, T - 0.0002), (RECESS_R, RECESS_R + 0.004, T + 0.0005)], 40, look=chrome)
    sx, sy = spec["slot"]["local_xy"]; a, c = SLOT[0] / 2, SLOT[1] / 2; iw = INNER_W / 2; zf = VELVET_Z - SLOT[2]
    for n, lo, hi in (("VelvetA", (xi, -iw, 0), (sx - a, iw, VELVET_Z)), ("VelvetB", (sx + a, -iw, 0), (xb, iw, VELVET_Z)),
                      ("VelvetC", (sx - a, -iw, 0), (sx + a, sy - c, VELVET_Z)), ("VelvetD", (sx - a, sy + c, 0), (sx + a, iw, VELVET_Z)),
                      ("VelvetFloor", (sx - a, sy - c, 0), (sx + a, sy + c, zf))):
        _block(A, f"{P}/{n}", lo, hi, velvet, pv)
    # the lock cylinder: four blocks round a keyhole that is chamfered at its top, its long side along the cylinder's x
    lk = spec["lock"]; C = PARTS["lock"]
    p = S._rigid(A, C, (*lk["center_xy"], lk["seat_z"]), b["yaw_deg"] + lk["rest_deg"], 0.05)
    UsdPhysics.MassAPI(p).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-5, 2e-5, 2e-5)); UsdPhysics.MassAPI(p).CreateCenterOfMassAttr(Gf.Vec3f(0, 0, -CYL_D / 2))
    pc = A.pmat("lock_brass", .25, .2); brass = A.mat("LockBrass", (.70, .58, .32), .3, .9); u, v = KEYHOLE[0] / 2, KEYHOLE[1] / 2; ch = 0.0012
    side = lambda s: [[x, s * y, z] for x in (-0.0085, 0.0085) for y, z in ((v, -CYL_D), (v, -ch), (v + ch, 0.0), (0.0078, 0.0), (0.0078, -CYL_D))]   # noqa: E731
    end = lambda s: [[s * x, y, z] for y in (-v, v) for x, z in ((u, -CYL_D), (u, -ch), (u + ch, 0.0), (0.0108, 0.0), (0.0108, -CYL_D))]   # noqa: E731
    for n, pts in (("SideP", side(1)), ("SideM", side(-1)), ("EndP", end(1)), ("EndM", end(-1))):
        _hull(A, f"{C}/{n}Col", pts, pm=pc, offset=.0002); _hull(A, f"{C}/{n}", pts, brass)
    A.box(C + "/KeyholeShade", (0, 0, -CYL_D + 0.0005), (2 * u, 2 * v, 0.001), dark, .0001)
    UsdPhysics.FilteredPairsAPI.Apply(p).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])


def add_lid_tray_ring(A, spec):
    """The lid (origin = the middle of its underside), the inner tray (the middle of its underside) with its paper label (a
    collider named Label: the platform's seal check refuses a cup on it), the ring (its band's bottom middle)."""
    st = A.stage; b = spec["box"]; yaw = b["yaw_deg"]; bx, by = b["center_xy"]
    ox, oy = _rot(yaw, L / 2 - LID_D / 2, 0.0); PL = PARTS["lid"]
    p = S._rigid(A, PL, (bx + ox, by + oy, BT + H), yaw, LID_MASS)
    A.box(PL + "/Plate", (0, 0, LID_T / 2), (LID_D, W, LID_T), A.mat("LidLacquer", (.05, .22, .17), .12, .3), .0008)
    A.collider_box(PL + "/PlateCol", (0, 0, LID_T / 2 + 0.00025), (LID_D, W, LID_T - 0.0005), A.pmat("lid_lacquer", .12, .10, combine="min"), .0004)
    A.box(PL + "/Crest", (0, 0, LID_T + 0.0002), (0.05, 0.05, 0.0004), A.mat("LidGold", (.80, .65, .30), .3, .9), .0001)
    PhysxSchema.PhysxRigidBodyAPI(p).CreateAngularDampingAttr(0.2)
    UsdPhysics.FilteredPairsAPI.Apply(p).CreateFilteredPairsRel().SetTargets([Sdf.Path(ROOT + "/CashBox")])   # the hinge guides it
    t = spec["tray"]; PT = PARTS["tray"]
    S._rigid(A, PT, t["pos"], yaw, TRAY_MASS)
    A.box(PT + "/Plate", (0, 0, TRAY[2] / 2), TRAY, A.mat("TrayGrey", (.55, .57, .60), .4, .3), .0008)
    A.collider_box(PT + "/PlateCol", (0, 0, TRAY[2] / 2), TRAY, A.pmat("tray", .35, .3), .0003)
    ly = LABEL_SPOTS[t["label"]]
    lb = A.box(PT + "/Label", (0, ly, TRAY[2] + 0.0001), (*LABEL, 0.0002), A.mat("LabelPaper", (.93, .92, .86), .9), .00005)
    A.make_collider(st.GetPrimAtPath(PT + "/Label"), A.pmat("paper", .5, .45), .0002)
    for i in range(3):
        A.box(PT + f"/LabelText{i}", (0.02 - 0.02 * i, ly, TRAY[2] + 0.00022), (0.003, LABEL[1] * 0.7, 0.00002), A.mat("KeyInk", (.25, .15, .08), .6), .00001)
    r = spec["ring"]; PR = PARTS["ring"]
    rp = S._rigid(A, PR, r["pos"], float(r["yaw_deg"]), RING_MASS)
    ii = RING_MASS * (RING_RO ** 2 + RING_RI ** 2)                    # raised 2x for solver stability
    UsdPhysics.MassAPI(rp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, RING_H / 2)); UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(ii, ii, 2 * ii))
    _shell(A, PR + "/Col", [(RING_RI, RING_RO, 0.0), (RING_RI, RING_RO, RING_H)], 12, pm=A.pmat("ring_gold", .40, .35))
    _shell(A, PR + "/Band", [(RING_RI, RING_RO, 0.0), (RING_RI, RING_RO, RING_H)], 48, look=A.mat("RingGold", (.95, .72, .30), .18, 1.0))
    PhysxSchema.PhysxRigidBodyAPI(rp).CreateAngularDampingAttr(0.8)
    PhysxSchema.PhysxRigidBodyAPI(rp).CreateEnableSpeculativeCCDAttr(True)                            # nor the ring into the dish


def add_mat_dish(A, spec):
    mx, my = spec["mat"]["center_xy"]; dx, dy = spec["dish"]["center_xy"]
    _block(A, ROOT + "/FeltMat", (mx - MAT[0] / 2, my - MAT[1] / 2, BT), (mx + MAT[0] / 2, my + MAT[1] / 2, BT + MAT[2]), A.mat("FeltBlue", (.18, .27, .45), .95), A.pmat("felt", .7, .65))
    P = ROOT + "/Dish"; pm = A.pmat("dish_china", .45, .4); china = A.mat("DishPink", (.92, .80, .80), .25)
    A.xform(P, (dx, dy, BT), 0.0)
    rim = [(DISH_R - 0.003, DISH_R, DISH_T), (DISH_R + 0.004, DISH_R + 0.007, DISH_RIM)]
    _hull(A, P + "/FloorCol", _prism(_poly(DISH_R, 32), 0.0, DISH_T), pm=pm); _hull(A, P + "/Floor", _prism(_poly(DISH_R, 48), 0.0, DISH_T), china)
    _shell(A, P + "/RimCol", rim, 32, pm=pm); _shell(A, P + "/Rim", rim, 48, look=china)


def _qz(deg):
    a = math.radians(deg) / 2
    return Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a))


def _joint(cls, stage, name, part, world_xyz, world_yaw, local=(0, 0, 0)):
    """A declared joint world -> part."""
    jt = cls.Define(stage, f"{MECH}/{name}"); v = lambda p: Gf.Vec3f(*[float(x) for x in p])   # noqa: E731
    jt.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    jt.CreateLocalPos0Attr(v(world_xyz)); jt.CreateLocalRot0Attr(_qz(world_yaw))
    jt.CreateLocalPos1Attr(v(local)); jt.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    jt.CreateCollisionEnabledAttr(False); jt.CreateJointEnabledAttr(True)
    return jt


def _damper(jt, damping, max_force=None):
    d = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(damping); d.CreateTargetVelocityAttr(0.0)
    if max_force is not None:
        d.CreateMaxForceAttr(float(max_force))


def post_build(H_, spec):
    """The declared mechanisms (see the module's docstring)."""
    stage = H_["stage"]; UsdGeom.Scope.Define(stage, MECH)
    yaw = spec["box"]["yaw_deg"]; lk = spec["lock"]; ld = spec["lid"]; r = spec["ring"]
    t = _joint(UsdPhysics.RevoluteJoint, stage, "Turn", "lock", (*lk["center_xy"], lk["seat_z"]), yaw + lk["rest_deg"])
    t.CreateAxisAttr("Z"); lim = (-0.5, KEY_LIMIT_DEG) if lk["unlock_sign"] > 0 else (-KEY_LIMIT_DEG, 0.5)
    t.CreateLowerLimitAttr(lim[0]); t.CreateUpperLimitAttr(lim[1]); _damper(t, 20.0, lk["friction_torque_Nm"])
    hinge = (*ld["hinge_xy"], ld["hinge_z"])
    h = _joint(UsdPhysics.RevoluteJoint, stage, "Hinge", "lid", hinge, yaw, (LID_D / 2, 0, 0))
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(HINGE_MAX_DEG); _damper(h, 0.005)
    _joint(UsdPhysics.FixedJoint, stage, "Bolt", "lid", hinge, yaw, (LID_D / 2, 0, 0))
    ex, ey = _rot(yaw, -LID_D, 0.0)
    c = _joint(UsdPhysics.Joint, stage, "Catch", "lid", (hinge[0] + ex, hinge[1] + ey, hinge[2]), yaw, (-LID_D / 2, 0, 0))
    la = UsdPhysics.LimitAPI.Apply(c.GetPrim(), "transZ"); la.CreateLowAttr(-0.001); la.CreateHighAttr(0.0)
    c.CreateBreakForceAttr(ld["catch_N"]); c.CreateBreakTorqueAttr(1.0e4)
    v = _joint(UsdPhysics.FixedJoint, stage, "Velvet", "ring", r["pos"], r["yaw_deg"])
    v.CreateBreakForceAttr(r["hold_N"]); v.CreateBreakTorqueAttr(1.0e6)     # the force alone decides: PhysX takes the torque about the world's origin
    return {"mechanisms": MECH}


def add_lights(A, spec):
    rects = [("Ceiling", (0.0, 0.0, 2.6), (1.2, 1.2), 2200., 4600.), ("WindowFill", (0.1, 1.6, 1.7), (1.0, 0.8), 500., 6200.),
             ("KeyFront", (0.9, -1.4, 2.0), (1.0, 0.8), 1000., 5200.), ("Overhead", (0.38, 0.0, 1.95), (0.3, 0.3), 450., 5000.)]
    return S.add_rect_lights(A, rects, (0.40, 0.05, 0.85), dome=(HDRI, 480., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    for key, nm in (("/Saucer", "saucer"), ("/CashBox/", "cash box"), ("/FeltMat", "mat"), ("/Dish/", "dish"), ("/Dresser/", "dresser")):
        if key in p: return nm
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def measure(env):
    """Every number the verifier uses, from the parts' poses."""
    sp = env.spec; out = {}; sf = sp["saucers"]["floor_z"]; g = lambda k: env.part_state(k)   # noqa: E731
    for i, k in enumerate(POTS):
        s = g(k); p = s["pos"]; x0, y0 = sp["pots"][i]["xy"]
        out.update({f"{k}_off_mm": 1000 * math.hypot(p[0] - x0, p[1] - y0), f"{k}_up_mm": 1000 * (p[2] - sf), f"{k}_tilt_deg": _tilt(_R(s["quat_wxyz"]))})
    lk = sp["lock"]; ks = g("key"); kp = ks["pos"]; yaw = sp["box"]["yaw_deg"]; c = sp["box"]["center_xy"]
    out.update({"key_lock_off_mm": 1000 * math.hypot(kp[0] - lk["center_xy"][0], kp[1] - lk["center_xy"][1]), "key_seat_mm": 1000 * (kp[2] - lk["seat_z"]),
                "key_tilt_deg": _tilt(_R(ks["quat_wxyz"])), "key_moved_mm": 1000 * math.hypot(kp[0] - sp["key"]["xy"][0], kp[1] - sp["key"]["xy"][1])})
    R = _R(g("lock")["quat_wxyz"]); out["key_deg"] = _wrap(math.degrees(math.atan2(R[1, 0], R[0, 0])) - yaw - lk["rest_deg"])
    a = math.radians(yaw); Rb = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1.0]])
    R = Rb.T @ _R(g("lid")["quat_wxyz"]); out["lid_deg"] = math.degrees(math.atan2(R[0, 2], R[0, 0]))
    s = g("tray"); p = s["pos"]; m = sp["mat"]
    out.update({"tray_mat_off_mm": 1000 * math.hypot(p[0] - m["center_xy"][0], p[1] - m["center_xy"][1]), "tray_mat_up_mm": 1000 * (p[2] - m["top_z"]),
                "tray_tilt_deg": _tilt(_R(s["quat_wxyz"])), "tray_out_mm": 1000 * float(np.linalg.norm(np.array(p) - sp["tray"]["pos"]))})
    s = g("ring"); R = _R(s["quat_wxyz"]); p = np.array(s["pos"]); mid = p + R @ [0, 0, RING_H / 2]; d = sp["dish"]
    low = min(float((p + R @ [RING_RO * math.cos(t), RING_RO * math.sin(t), z])[2]) for t in np.linspace(0, 2 * math.pi, 12, endpoint=False) for z in (0.0, RING_H))
    out.update({"ring_dish_r_mm": 1000 * math.hypot(mid[0] - d["center_xy"][0], mid[1] - d["center_xy"][1]), "ring_dish_up_mm": 1000 * (low - d["top_z"]),
                "ring_slot_up_mm": 1000 * (low - sp["slot"]["floor_z"])})
    return {k: round(float(v), 2) for k, v in out.items()}


def _state(env):
    st = getattr(env, "_rs", None)
    if st is None:
        st = env._rs = {"key_revealed": False, "unlocked": False, "lid_opened": False, "tray_out": False, "ring_out": False, "changes": []}
    return st


def extra_state(env):
    """30 Hz: measure() and the latched key_revealed (the pot over it lifted 30 mm or moved 70 mm), unlocked, lid_opened (95
    deg), tray_out, ring_out. The lock's bolt is switched off here once the cylinder has turned 85 deg."""
    st = _state(env); m = measure(env); u = env.spec["key"]["under"]
    if not st["unlocked"] and abs(m["key_deg"]) >= UNLOCK_DEG:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH + "/Bolt")).GetJointEnabledAttr().Set(False)
        st["changes"].append({"joint": MECH + "/Bolt", "change": "jointEnabled -> False (the lock opened)", "t": round(float(env.world.current_time), 4), "key_deg": m["key_deg"]})
    for k, ok, label in (("key_revealed", m[f"pot{u}_up_mm"] > 1000 * REVEAL_UP or m[f"pot{u}_off_mm"] > 1000 * REVEAL_MOVE or m["key_moved_mm"] > 20.0, "the key is in sight"),
                         ("unlocked", abs(m["key_deg"]) >= UNLOCK_DEG, "declared: the key has turned 85 deg the unlocking way: the bolt lets go of the lid"),
                         ("lid_opened", m["lid_deg"] >= 95.0, "the lid is open"), ("tray_out", m["tray_out_mm"] > 60.0, "the tray is out of the box"),
                         ("ring_out", m["ring_slot_up_mm"] > 1000 * SLOT[2], "the ring is out of its slot")):
        if ok and not st[k]:
            st[k] = True; env.event(k, label=label)
    return {**m, **{k: st[k] for k in ("key_revealed", "unlocked", "lid_opened", "tray_out", "ring_out")}}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"],
            "note": "world -> part joints under /World/Cell/Mech/: Turn, Hinge, Bolt (switched off when the key has turned 85 deg), Catch and Velvet (breakable). No pose writes to parts."}


def hud(env):
    try:
        m = measure(env)
        return f"Measured: key {m['key_deg']:+.0f} deg · lid {m['lid_deg']:.0f} deg · ring {m['ring_dish_r_mm']:.0f} mm from the dish's middle"
    except Exception:
        return ""


def privileged_observation(env):
    """Exact poses and sizes of what is in sight; what is hidden (the key, the tray, the slot and the ring until uncovered; the
    turning direction and every force) is named as such."""
    sp = env.spec; st = _state(env); m = measure(env); b = sp["box"]; lk = sp["lock"]; yaw = b["yaw_deg"]
    pose = lambda k: {"pos": np.round(env.part_state(k)["pos"], 5).tolist(), "quat_wxyz": np.round(env.part_state(k)["quat_wxyz"], 5).tolist()}   # noqa: E731
    objs = {k: {**pose(k), "home_xy": sp["pots"][i]["xy"], "foot_r_m": list(FOOT[:2]), "foot_h_m": FOOT[2], "body_h_m": BODY[2], "rim_r_m": RIM[0], "rim_h_m": RIM[1],
                "note": "pos = the middle of the foot ring's underside; home_xy = the middle of its saucer"} for i, k in enumerate(POTS)}
    objs["key"] = {**pose("key"), "bow_m": list(BOW), "blade_m": list(BLADE), "mass_kg": KEY_MASS,
                   "note": "pos = the middle of the bow's underside; the bow (thickness along x, width along y) goes up from it, the blade down"} \
        if st["key_revealed"] else {"note": "not in sight: it is under one of the pots"}
    objs["lid"] = {**pose("lid"), "size_m": [LID_D, W, LID_T], "lid_deg": m["lid_deg"], "note": "pos = the middle of its underside; hinged at its +x edge; lacquered, a cup does not seal on it"}
    nx, ny = _rot(yaw, X0 + FRONT, NOTCH_Y); c = b["center_xy"]
    fx = {"saucers": sp["saucers"], "cash_box": {"center_xy": c, "yaw_deg": yaw, "size_m": [L, W, H + LID_T], "top_z": b["top_z"]},
          "lock": {"center_xy": lk["center_xy"], "rim_z": lk["rim_z"], "recess_r_m": RECESS_R, "seat_z": lk["seat_z"], "keyhole_m": list(KEYHOLE),
                   "keyhole_yaw_deg": round(_wrap(yaw + lk["rest_deg"] + m["key_deg"]), 2), "turned_deg": m["key_deg"], "unlocked": st["unlocked"],
                   "note": "keyhole_yaw_deg = its long side; it opens after 85 deg one way (not reported which) and stops at 92"},
          "lid_notch": {"lid_edge_xy": [round(c[0] + nx, 5), round(c[1] + ny, 5)], "size_m": [NOTCH_D, 2 * NOTCH_HW, NOTCH_DEEP], "under_lid_m": LIP, "yaw_deg": yaw,
                        "note": "a notch in the box's front before the middle of the lid's edge; it goes on under the edge, 9 mm high"},
          "hinge": {"xyz": [*sp["lid"]["hinge_xy"], sp["lid"]["hinge_z"]], "max_deg": HINGE_MAX_DEG, "lid_depth_m": LID_D},
          "mat": {"center_xy": sp["mat"]["center_xy"], "top_z": sp["mat"]["top_z"], "size_m": list(MAT)}, "dish": sp["dish"],
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    if m["lid_deg"] > 30.0 or st["tray_out"]:
        objs["tray"] = {**pose("tray"), "size_m": list(TRAY), "label_y_m": LABEL_SPOTS[sp["tray"]["label"]], "label_m": list(LABEL), "mass_kg": TRAY_MASS,
                        "note": "pos = the middle of its underside; a paper label on its top, its middle at local y = label_y_m"}
    if st["tray_out"]:
        fx["slot"] = {**{k: sp["slot"][k] for k in ("center_xy", "top_z", "floor_z")}, "size_m": list(SLOT), "yaw_deg": yaw}
        s = env.part_state("ring"); mid = np.array(s["pos"]) + _R(s["quat_wxyz"]) @ [0, 0, RING_H / 2]
        objs["ring"] = {**pose("ring"), "middle_xyz": np.round(mid, 5).tolist(), "outer_r_m": RING_RO, "band_m": RING_H, "lowest_above_slot_floor_m": round(m["ring_slot_up_mm"] / 1000, 5),
                        "lowest_above_dish_m": round(m["ring_dish_up_mm"] / 1000, 5), "note": "pos = its band's bottom middle; the velvet holds it (how hard is not reported)"}
    return {"objects": objs, "fixtures": fx}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def CAMERAS(spec):
    """The room's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added
    by the platform."""
    return {
        "overview": MAIN_CAM,
        "box_top": ((0.42, -0.01, BT + 0.75), (0.421, -0.01, BT + 0.08), 40.0),          # straight down into the cash box
        "box_front": ((0.02, -0.20, BT + 0.48), (0.36, 0.00, BT + 0.10), 32.0),          # the lock and the notch before the lid
        "pots_low": ((0.36, 0.12, BT + 0.16), (0.36, 0.45, BT + 0.05), 20.0),             # under a lifted pot
        "mat_dish": ((0.34, -0.62, BT + 0.50), (0.34, -0.27, BT + 0.01), 30.0),
    }
