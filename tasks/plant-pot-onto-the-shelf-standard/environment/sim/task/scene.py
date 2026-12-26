"""Scene module of the RoboDIY Exam task plant-pot-onto-the-shelf.

Put the potted cactus from the desk up onto the wall shelf, keeping it upright.

A home office (the office of the glass task). On the desk, to the robot's right, stands a terracotta plant pot with a
small cactus in it: a tapered pot 110 mm across at its foot and 150 mm at its top (its rolled rim 160 mm), 140 mm tall,
full of wet soil (1.3-1.9 kg: how heavy is hidden). On the wall behind the desk hangs a wooden shelf, 180 mm above the
desk. The pot is far wider than the stock fingers open (80 mm), round, tapered and smooth; tipped more than 15 deg its
soil spills.

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788. Everything the pot and the
tools can touch is a real PhysX collider (the desk top; the wall; the shelf, static; the pot: a rigid body of two convex
pieces, its wall and its rim, solid up to its top as the soil fills it); the room around, the shelf's brackets and books
and the cactus are visual only.
No declared mechanism.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "plant-pot-onto-the-shelf"
TITLE = "Plant pot onto the shelf"
GOAL = "Put the potted cactus from the desk up onto the wall shelf, keeping it upright."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 116000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the soil is visual; tipped over 15° the pot counts as spilled"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how heavy the pot of wet soil is."
BT = 0.78                                     # desk top
BENCH_Z = BT
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.10, -1.05, 1.45), (0.48, 0.02, 0.92), 26.0)
PIP_OFF = (-0.10, -0.18, 0.12)
PIP_FOCAL = 35.0
PARTS = {"pot": ROOT + "/Pot"}
SEALABLE = {"pot": False}
DECLARED_JOINTS = []                          # no declared mechanism
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 0.66               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
WALL_X = 0.68                                 # the wall's face
POT_R0, POT_R1, POT_H = 0.055, 0.075, 0.140  # the pot: its foot's and its top's outer radius, its height
RIM_R, RIM_H = 0.080, 0.020                   # its rolled rim: outer radius, its band's height (at the top)
MASS = (1.3, 1.9)                             # hidden: with the wet soil
POT_MU = 0.55
SHELF_X0, SHELF_Y = 0.47, (-0.02, 0.36)       # the shelf: its front edge's x (it runs to the wall), its ends' y
SHELF_Z, SHELF_T = 0.180, 0.025               # its top above the desk, its board's thickness
SPILL = 15.0
ON_TOL = {"edge_mm": 55.0, "z_mm": 2.0, "tilt_deg": 3.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py = 0.42 + j(0.015), -0.22 + j(0.015)                 # the pot
    sy = j(0.015)                                               # the shelf along the wall
    mass = float(rng.uniform(*MASS))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    y0, y1 = SHELF_Y[0] + sy, SHELF_Y[1] + sy
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": round(BT + SHELF_Z + POT_H + 0.08, 5),
        "pot": {"pos": r5([px, py, BT]), "mass_kg": round(mass, 4)},
        "shelf": {"x": r5([SHELF_X0, WALL_X]), "y": r5([y0, y1]), "top_z": round(BT + SHELF_Z, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pot.mass_kg (how heavy the pot of wet soil is)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.70], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only home office around the desk: a wooden floor, the room's other walls, a window, a bookcase, an office
    chair and a ceiling light. No task collision (the wall behind the desk is the task's own, in add_desk)."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):
        A.box(P + f"/Seam{k:02d}", (0.2, -3.2 + 0.58 * k, 0.0002), (7.0, 0.004, 0.0004), A.mat("FloorSeam", (.36, .25, .16), .6), .0001)
    wall = A.mat("RoomWallPaint", (.86, .85, .80), .85)
    A.box(P + "/SideWallL", (0.2, 2.2, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.2, -2.6, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    A.box(P + "/BackWall", (-2.2, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/Ceiling", (0.2, 0.0, 2.82), (7.0, 7.0, 0.04), A.mat("Ceiling", (.94, .94, .92), .9), .002)
    A.box(P + "/Window", (0.20, 2.135, 1.55), (1.10, 0.01, 0.90), A.mat("WindowDay", (.75, .85, .95), .2, 0, emissive=(1.7, 1.9, 2.2)), .002)
    A.box(P + "/WindowFrame", (0.20, 2.13, 1.55), (1.18, 0.012, 0.98), A.mat("WindowFrame", (.95, .95, .93), .5), .002)
    shelf = A.mat("BookcaseWhite", (.90, .89, .86), .6)
    A.box(P + "/Bookcase", (-1.40, 1.90, 0.95), (0.80, 0.34, 1.90), shelf, .004)
    cols = [(.55, .12, .10), (.12, .28, .50), (.20, .45, .25), (.80, .62, .20), (.30, .30, .32), (.60, .40, .55)]
    for r in range(4):
        for k in range(9):
            h = 0.20 + 0.03 * ((k * 7 + r * 3) % 4)
            A.box(P + f"/Book{r}_{k}", (-1.72 + 0.075 * k, 1.78, 0.30 + 0.45 * r + h / 2), (0.05, 0.20, h), A.mat(f"Book{(r + k) % 6}", cols[(r + k) % 6], .6), .002)
    dark = A.mat("ChairFabric", (.12, .13, .15), .8); metal = A.mat("ChairMetal", (.55, .57, .60), .3, .9)
    A.box(P + "/ChairSeat", (-0.62, 0.42, 0.48), (0.48, 0.48, 0.07), dark, .02)
    A.box(P + "/ChairBack", (-0.86, 0.42, 0.82), (0.06, 0.46, 0.56), dark, .02)
    A.prism(P + "/ChairColumn", (-0.62, 0.42, 0.25), 0.025, 0.40, metal, 16)
    A.box(P + "/Rug", (-0.30, 0.10, 0.003), (1.80, 1.30, 0.006), A.mat("RugGrey", (.42, .44, .46), .95), .001)
    A.prism(P + "/CeilingLamp", (0.10, 0.0, 2.76), 0.22, 0.05, A.mat("CeilingLampGlow", (.95, .95, .95), .3, 0, emissive=(9.0, 8.8, 8.2)), 32)
    return info


def add_desk(A, spec):
    """A wooden desk (top 30 mm thick, four legs) against the wall, the robot's riser plate, the wall (a collider: the
    shelf hangs on it), and the desk's things: a keyboard, a mug (visual)."""
    P = ROOT + "/Desk"
    oak = A.mat("DeskOak", (.62, .45, .28), .45)
    leg = A.mat("DeskLeg", (.16, .16, .17), .4, .6)
    pm = A.pmat("desk_wood", .5, .45)
    x0, x1, y0, y1 = DESK_X0, DESK_X1, DESK_Y0, DESK_Y1
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    A.box(P + "/Top", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), oak, .002, .6)
    A.collider_box(P + "/TopCol", (cx, cy, BT - DESK_T / 2), (x1 - x0, y1 - y0, DESK_T), pm)
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            nm = f"/Leg{'B' if x > 0 else 'F'}{'L' if y > 0 else 'R'}"
            A.box(P + nm, (x, y, (BT - DESK_T) / 2), (0.05, 0.05, BT - DESK_T), leg, .004)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    wall = A.mat("WallPaint", (.88, .87, .82), .85)
    A.box(ROOT + "/Wall/Face", (WALL_X + 0.06, 0.0, 1.4), (0.12, 4.8, 2.8), wall, .002, 3.0)
    A.collider_box(ROOT + "/Wall/Col", (WALL_X + 0.06, 0.0, 1.4), (0.12, 4.8, 2.8), A.pmat("wall_plaster", .5, .45))
    M = ROOT + "/DeskThings"
    A.box(M + "/Keyboard", (0.10, 0.42, BT + 0.011), (0.14, 0.40, 0.022), A.mat("KeyboardGrey", (.20, .21, .23), .6), .004)
    A.prism(M + "/Mug", (0.22, 0.32, BT + 0.05), 0.04, 0.10, A.mat("MugTeal", (.10, .45, .50), .35), 24)
    return {"desk_top_z": BT, "desk_x": [x0, x1], "desk_y": [y0, y1], "wall_face_x": WALL_X}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("OakFloor", (.55, .40, .26), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["desk"] = add_desk(A, spec)
    info["station"] = S.add_station(A, spec)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = []
            for (ri, ro, z) in (prof[m], prof[m + 1]):
                for a in (a0, a1):
                    for r in ((ri * c if pm is not None else ri), ro):
                        pts.append([cx + r * math.cos(a), cy + r * math.sin(a), z])
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)

def _box(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _frustum(r0, r1, z0, z1, n=32):
    return [[x, y, z0] for x, y in _poly(r0, n)] + [[x, y, z1] for x, y in _poly(r1, n)]


def add_task(A, spec):
    """The shelf (static: its board; its brackets and books visual), the pot (a rigid body: two convex pieces, its wall
    and its rim; its look a terracotta shell with soil and a small cactus)."""
    sh = spec["shelf"]; (x0, x1), (y0, y1) = sh["x"], sh["y"]; tz = sh["top_z"]; PS = ROOT + "/Shelf"
    wood = A.mat("ShelfOak", (.58, .42, .26), .45); iron = A.mat("BracketIron", (.08, .08, .09), .4, .7)
    lo, hi = (x0, y0, tz - SHELF_T), (x1, y1, tz)
    _hull(A, PS + "/Col", _box(lo, hi), pm=A.pmat("shelf_oak", .5, .45)); _hull(A, PS + "/Board", _box(lo, hi), wood)
    for k, yy in enumerate((y0 + 0.04, y1 - 0.04)):
        A.box(PS + f"/Bracket{k}", (x1 - 0.004, yy, tz - SHELF_T - 0.07), (0.008, 0.02, 0.14), iron, .002)
        A.box(PS + f"/BracketArm{k}", ((x0 + x1) / 2 + 0.02, yy, tz - SHELF_T - 0.006), (x1 - x0 - 0.04, 0.02, 0.012), iron, .002)
    for k, (dy, col, h) in enumerate(((0.05, (.20, .40, .62), 0.20), (0.075, (.62, .20, .16), 0.17), (0.10, (.85, .80, .65), 0.19))):
        A.box(PS + f"/Book{k}", (x0 + 0.11, y1 - dy + 0.03, tz + h / 2), (0.15, 0.022, h), A.mat(f"ShelfBook{k}", col, .6), .002)
    # the pot: a rigid body, its frame at its foot's middle
    p = spec["pot"]; PP = PARTS["pot"]; m = float(p["mass_kg"])
    pp = S._rigid(A, PP, tuple(float(v) for v in p["pos"]), 0.0, m)
    UsdPhysics.MassAPI(pp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, 0.062))
    rr = 0.5 * (POT_R0 + POT_R1); Ixx = m * (3 * rr ** 2 + POT_H ** 2) / 12; Izz = m * rr ** 2 / 2
    UsdPhysics.MassAPI(pp).CreateDiagonalInertiaAttr(Gf.Vec3f(Ixx, Ixx, Izz))
    pm = A.pmat("terracotta", POT_MU, POT_MU - 0.05)
    _hull(A, PP + "/Col", _frustum(POT_R0, POT_R1, 0.0, POT_H), pm=pm, offset=0.0004)
    _hull(A, PP + "/RimCol", _frustum(RIM_R, RIM_R, POT_H - RIM_H, POT_H), pm=pm, offset=0.0004)
    terra = A.mat("Terracotta", (.70, .36, .22), .8); soil = A.mat("WetSoil", (.20, .14, .10), .95)
    cactus = A.mat("Cactus", (.24, .45, .25), .7); spine = A.mat("CactusSpine", (.92, .90, .80), .5)
    _shell(A, PP + "/Wall", [(POT_R0 - 0.007, POT_R0, 0.0), (POT_R1 - 0.007, POT_R1, POT_H - RIM_H)], 40, look=terra)
    _shell(A, PP + "/Rim", [(POT_R1 - 0.009, RIM_R, POT_H - RIM_H), (POT_R1 - 0.009, RIM_R, POT_H)], 40, look=terra)
    _hull(A, PP + "/Foot", _prism(_poly(POT_R0, 40), 0.0, 0.006), terra)
    A.prism(PP + "/Soil", (0.0, 0.0, POT_H - 0.004), POT_R1 - 0.010, 0.006, soil, 40)
    A.prism(PP + "/Cactus", (0.0, 0.0, POT_H - 0.015 + 0.022), 0.020, 0.044, cactus, 16, r_top=0.014)
    for k in range(8):
        a = 2 * math.pi * k / 8
        A.box(PP + f"/Spine{k}", (0.0185 * math.cos(a), 0.0185 * math.sin(a), POT_H + 0.012 + 0.006 * (k % 3)), (0.002, 0.002, 0.004), spine, .0005)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PP)).CreateAngularDampingAttr(1.0)
    return {"shelf": PS, "pot": PP}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (-0.6, -1.3, 1.9), (1.0, 0.8), 600., 5200.),
                                 ("WallWash", (0.30, 0.05, BT + 0.75), (0.40, 0.40), 260., 5000.)],
                             (0.4, 0.0, 0.9), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Shelf" in p: return "shelf"
    if "/Desk/" in p: return "desk"
    if "/Wall/" in p: return "wall"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def pot_geom(spec, st):
    """The pot: its foot's middle, its tilt (deg), its foot's middle's distance inside the shelf's nearest edge (m),
    its foot above the shelf's top (m), how far it rose off the desk (m)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    sh = spec["shelf"]; (x0, x1), (y0, y1) = sh["x"], sh["y"]
    inside = min(c[0] - x0, x1 - c[0], c[1] - y0, y1 - c[1])
    return {"c": c, "tilt": tilt, "inside": float(inside), "above_shelf": float(c[2] - sh["top_z"]), "lifted": float(c[2] - spec["pot"]["pos"][2])}


def extra_state(env):
    """30 Hz: pot_lifted (latched: it rose 10 mm), pot_tilt_deg, pot_tilt_max_deg, spilled (latched: tipped beyond 15
    deg), pot_inside_shelf_mm (its foot's middle inside the shelf's nearest edge), pot_above_shelf_mm. Events:
    pot_lifted, pot_spilled, pot_on_shelf."""
    st = getattr(env, "_pt", None)
    if st is None:
        st = env._pt = {"lifted": False, "tmax": 0.0, "spilled": False, "on": False}
    g = pot_geom(env.spec, env.part_state("pot"))
    st["tmax"] = max(st["tmax"], g["tilt"])
    if not st["lifted"] and g["lifted"] > 0.010:
        st["lifted"] = True
        env.event("pot_lifted", label="the pot is off the desk")
    if not st["spilled"] and g["tilt"] > SPILL:
        st["spilled"] = True
        env.event("pot_spilled", tilt_deg=round(g["tilt"], 1), label="the pot tipped: its soil spills")
    on = g["inside"] * 1000 >= ON_TOL["edge_mm"] and abs(g["above_shelf"]) * 1000 <= ON_TOL["z_mm"] and g["tilt"] <= ON_TOL["tilt_deg"]
    if not st["on"] and on:
        st["on"] = True
        env.event("pot_on_shelf", label="the pot stands on the shelf")
    return {"pot_lifted": bool(st["lifted"]), "pot_tilt_deg": round(g["tilt"], 2), "pot_tilt_max_deg": round(st["tmax"], 2),
            "spilled": bool(st["spilled"]), "pot_inside_shelf_mm": round(1000 * g["inside"], 2), "pot_above_shelf_mm": round(1000 * g["above_shelf"], 2)}


def audit_extra(env):
    st = getattr(env, "_pt", None) or {}
    return {"pot_tilt_max_deg": round(st.get("tmax", 0.0), 2),
            "note": "no declared mechanism: the pot (terracotta and wet soil, its mass hidden) is a free rigid body; the soil "
                    "and the cactus are visual, and a tilt over 15 deg counts as spilled. The shelf is static. No pose writes to parts."}


def hud(env):
    try:
        g = pot_geom(env.spec, env.part_state("pot"))
        return f"Measured: pot {1000 * g['inside']:.0f} mm inside the shelf's edges · {1000 * g['above_shelf']:+.0f} mm above it · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("pot"); g = pot_geom(sp, st)
    objs = {"pot": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                    "foot_radius_m": POT_R0, "top_radius_m": POT_R1, "rim_radius_m": RIM_R, "rim_band_m": RIM_H, "height_m": POT_H,
                    "friction": POT_MU, "tilt_deg": round(g["tilt"], 2), "foot_above_shelf_m": round(g["above_shelf"], 5),
                    "note": "pos = its foot's middle; a terracotta frustum 110 mm across at its foot and 150 mm at its top, 140 mm "
                            "tall, its rolled rim (the top 20 mm) 160 mm across; how heavy it is is not reported; tipped over 15 deg "
                            "its soil spills"}}
    sh = sp["shelf"]
    fx = {"shelf": {"x": sh["x"], "y": sh["y"], "top_z": sh["top_z"], "note": "a board from x[0] (its front edge) to the wall"},
          "wall_face_x": WALL_X, "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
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
    """The office's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "pot": ((0.60, -0.55, BT + 0.30), (0.42, -0.22, BT + 0.08), 30.0),
        "shelf": ((0.20, -0.10, BT + 0.55), (0.57, 0.17, BT + 0.20), 30.0),
    }
