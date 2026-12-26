"""Scene module of the RoboDIY Exam task beaker-onto-the-hot-plate.

Move the beaker of buffer solution from the bench onto the hot plate, keeping it upright.

A lab bench (the lab of the crucible task). On the bench, to the robot's right, stands a two-litre stainless-steel
beaker, part full of a buffer solution (132 mm across, 185 mm tall; with the solution 1.6-2.2 kg: how full, so how
heavy, is hidden). Beyond it, to the left, a stirring hot plate (its ceramic top 180 x 180 mm, 110 mm above the bench).
The beaker is far wider than the stock fingers open (80 mm), smooth and without a handle; tipped more than 10 deg it
spills.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything the beaker and the
tools can touch is a real PhysX collider (the bench top; the hot plate's body and top, static; the beaker: one convex
piece, solid up to its rim, a rigid body); the lab around and the solution are visual only.
No declared mechanism.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "beaker-onto-the-hot-plate"
TITLE = "Beaker onto the hot plate"
GOAL = "Move the beaker of buffer solution from the bench onto the hot plate, keeping it upright."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 115000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · the solution is visual; tipped over 10° the beaker counts as spilled"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how full (how heavy) the beaker is."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.10, -0.95, 1.45), (0.46, -0.02, 0.95), 28.0)
PIP_OFF = (0.12, -0.16, 0.12)
PIP_FOCAL = 35.0
PARTS = {"beaker": ROOT + "/Beaker"}
SEALABLE = {"beaker": False}
DECLARED_JOINTS = []                          # no declared mechanism
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

BK_R, BK_H, BK_LIP = 0.066, 0.185, 0.0025     # the beaker: outer radius, tall, its rim's lip (outward)
BK_STEEL = 0.45                               # the empty beaker (kg); the solution fills it 12.7 kg per metre (visual)
MASS = (1.6, 2.2)                             # hidden: with the solution
BK_MU = 0.45
HP = (0.180, 0.180, 0.110)                    # the hot plate: its top's x, y, its top above the bench
SPILL = 10.0
ON_TOL = {"r_mm": 30.0, "z_mm": 2.0, "tilt_deg": 3.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.44 + j(0.015), -0.20 + j(0.015)                 # the beaker
    hx, hy = 0.52 + j(0.012), 0.18 + j(0.012)                   # the hot plate
    mass = float(rng.uniform(*MASS))
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + HP[2] + BK_H + 0.06, 5),
        "beaker": {"pos": r5([bx, by, BT]), "mass_kg": round(mass, 4)},
        "hot_plate": {"center_xy": r5([hx, hy]), "top_z": round(BT + HP[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["beaker.mass_kg (how full, so how heavy, the beaker is)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles,
    a benchtop centrifuge and a pipette stand. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2, opacity=None), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # centrifuge (right corner of the bench) and pipette stand (left corner): visual only
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def add_bench(A, spec):
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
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


def add_task(A, spec):
    """The hot plate (static: its body and its ceramic top), the beaker (a rigid body: one convex piece, its look a
    steel shell with the solution in it, filled to match its hidden mass)."""
    h = spec["hot_plate"]; hx, hy = h["center_xy"]; PH = ROOT + "/HotPlate"
    body = A.mat("HotPlateBody", (.88, .89, .90), .4); ceramic = A.mat("CeramicTop", (.92, .92, .90), .2)
    knob = A.mat("KnobBlack", (.05, .05, .06), .5); led = A.mat("HotLed", (.8, .2, .1), .3, 0, emissive=(3.0, 0.5, 0.2))
    X, Y, Z = HP
    lo, hi = (hx - X / 2 - 0.045, hy - Y / 2 - 0.01, BT), (hx + X / 2 + 0.01, hy + Y / 2 + 0.01, BT + Z - 0.006)
    _hull(A, PH + "/BodyCol", _box(lo, hi), pm=A.pmat("hot_plate", .5, .45)); _hull(A, PH + "/Body", _box(lo, hi), body)
    tlo, thi = (hx - X / 2, hy - Y / 2, BT + Z - 0.006), (hx + X / 2, hy + Y / 2, BT + Z)
    _hull(A, PH + "/TopCol", _box(tlo, thi), pm=A.pmat("ceramic", .45, .4)); _hull(A, PH + "/Top", _box(tlo, thi), ceramic)
    for k, dy in enumerate((-0.05, 0.05)):
        A.box(PH + f"/Knob{k}", (hx - X / 2 - 0.051, hy + dy, BT + 0.045), (0.012, 0.026, 0.026), knob, .006)
    A.box(PH + "/Led", (hx - X / 2 - 0.0455, hy, BT + 0.08), (0.002, 0.008, 0.004), led, .0005)
    # the beaker: a rigid body, its frame at its bottom's middle
    b = spec["beaker"]; PB = PARTS["beaker"]; m = float(b["mass_kg"])
    fill = 0.006 + (m - BK_STEEL) / 12.67
    bp = S._rigid(A, PB, tuple(float(v) for v in b["pos"]), 0.0, m)
    UsdPhysics.MassAPI(bp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, fill * 0.5))
    Ixx = m * (3 * BK_R ** 2 + fill ** 2) / 12; Izz = m * BK_R ** 2 / 2
    UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(Ixx, Ixx, Izz))
    _hull(A, PB + "/Col", _prism(_poly(BK_R, 32), 0.0, BK_H), pm=A.pmat("beaker_steel", BK_MU, BK_MU - 0.05), offset=0.0004)
    steel = A.mat("BeakerSteel", (.76, .77, .79), .22, .9); sol = A.mat("BufferSolution", (.62, .80, .86), .05)
    mark = A.mat("Graduation", (.30, .31, .33), .5, .6)
    _shell(A, PB + "/Wall", [(BK_R - 0.0015, BK_R, 0.003), (BK_R - 0.0015, BK_R, BK_H)], 48, look=steel)
    _hull(A, PB + "/Bottom", _prism(_poly(BK_R, 48), 0.0, 0.003), steel)
    _shell(A, PB + "/Lip", [(BK_R - 0.0015, BK_R + BK_LIP, BK_H - 0.004), (BK_R - 0.0015, BK_R + BK_LIP, BK_H)], 48, look=steel)
    A.prism(PB + "/Solution", (0.0, 0.0, (fill + 0.003) / 2), BK_R - 0.002, fill - 0.003, sol, 48)
    for k in range(5):                                     # pressed graduation marks (visual)
        z = 0.04 + 0.03 * k
        A.box(PB + f"/Mark{k}", (0.0, -(BK_R + 0.0002), z), (0.018 if k % 2 else 0.010, 0.0005, 0.0012), mark, .0001)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PB)).CreateAngularDampingAttr(1.0)
    return {"hot_plate": PH, "beaker": PB}


def post_build(H, spec):
    return {}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/HotPlate" in p: return "hot plate"
    if "/Bench/" in p: return "bench"
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])




def bk_geom(spec, st):
    """The beaker: its bottom's middle, its tilt (deg), its bottom's distance from the hot plate's centre (m), its
    bottom above the hot plate's top (m), its lowest point (z)."""
    c = np.asarray(st["pos"], float); R = _R(st["quat_wxyz"])
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    h = spec["hot_plate"]
    rim = [c + R @ np.array([BK_R * math.cos(a), BK_R * math.sin(a), 0.0]) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]
    return {"c": c, "tilt": tilt, "plate_r": float(math.hypot(c[0] - h["center_xy"][0], c[1] - h["center_xy"][1])),
            "above_plate": float(c[2] - h["top_z"]), "low": float(min(p[2] for p in rim)), "lifted": float(c[2] - spec["beaker"]["pos"][2])}


def extra_state(env):
    """30 Hz: bk_lifted (latched: it rose 10 mm), bk_tilt_deg, bk_tilt_max_deg, spilled (latched: tipped beyond 10 deg),
    bk_plate_r_mm (its bottom's middle from the hot plate's centre), bk_above_plate_mm, bk_low_z. Events: beaker_lifted,
    beaker_spilled, beaker_on_plate."""
    st = getattr(env, "_bk", None)
    if st is None:
        st = env._bk = {"lifted": False, "tmax": 0.0, "spilled": False, "on": False}
    g = bk_geom(env.spec, env.part_state("beaker"))
    st["tmax"] = max(st["tmax"], g["tilt"])
    if not st["lifted"] and g["lifted"] > 0.010:
        st["lifted"] = True
        env.event("beaker_lifted", label="the beaker is off the bench")
    if not st["spilled"] and g["tilt"] > SPILL:
        st["spilled"] = True
        env.event("beaker_spilled", tilt_deg=round(g["tilt"], 1), label="the beaker tipped: the solution spills")
    on = g["plate_r"] * 1000 <= ON_TOL["r_mm"] and abs(g["above_plate"]) * 1000 <= ON_TOL["z_mm"] and g["tilt"] <= ON_TOL["tilt_deg"]
    if not st["on"] and on:
        st["on"] = True
        env.event("beaker_on_plate", label="the beaker stands on the hot plate")
    return {"bk_lifted": bool(st["lifted"]), "bk_tilt_deg": round(g["tilt"], 2), "bk_tilt_max_deg": round(st["tmax"], 2),
            "spilled": bool(st["spilled"]), "bk_plate_r_mm": round(1000 * g["plate_r"], 2), "bk_above_plate_mm": round(1000 * g["above_plate"], 2),
            "bk_low_z": round(g["low"], 5)}


def audit_extra(env):
    st = getattr(env, "_bk", None) or {}
    return {"beaker_tilt_max_deg": round(st.get("tmax", 0.0), 2),
            "note": "no declared mechanism: the beaker (steel and solution, its mass hidden) is a free rigid body; the solution "
                    "is visual, and a tilt over 10 deg counts as spilled. The hot plate is static. No pose writes to parts."}


def hud(env):
    try:
        g = bk_geom(env.spec, env.part_state("beaker"))
        return f"Measured: beaker {1000 * g['plate_r']:.0f} mm from the hot plate's centre · {1000 * g['above_plate']:+.0f} mm above it · tilt {g['tilt']:.1f}°"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = env.part_state("beaker"); g = bk_geom(sp, st)
    objs = {"beaker": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "radius_m": BK_R,
                       "height_m": BK_H, "rim_lip_m": BK_LIP, "friction": BK_MU, "tilt_deg": round(g["tilt"], 2),
                       "bottom_above_plate_m": round(g["above_plate"], 5), "off_plate_centre_m": round(g["plate_r"], 5),
                       "note": "pos = its bottom's middle; a stainless-steel cylinder 132 mm across and 185 mm tall, its rim "
                               "rolled 2.5 mm outward; how full (how heavy) it is is not reported; tipped over 10 deg it spills"}}
    h = sp["hot_plate"]
    fx = {"hot_plate": {"center_xy": h["center_xy"], "top_z": h["top_z"], "top_size_m": list(HP[:2])},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "beaker": ((0.72, -0.52, BT + 0.30), (0.44, -0.20, BT + 0.10), 30.0),
        "hot_plate": ((0.78, -0.08, BT + 0.45), (0.52, 0.18, BT + 0.15), 30.0),
    }
