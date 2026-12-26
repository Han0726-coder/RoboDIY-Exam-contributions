"""Scene module of the RoboDIY Exam task stockpot-into-the-sink (Isaac Sim 5.1, two arms).

Lower the full stockpot from the hob into the sink, touching it only by its handles and keeping it level.

A kitchen. Two Franka arms stand side by side on the counter (right arm /World/Franka at y = -0.32, left arm
/World/Franka2 at y = +0.32, both facing +x; robodiy_sim.bimanual), each with its own tool station. In front of them, on
a black glass hob (6 mm), a full stockpot of soup just off the boil: 240 mm across, 200 mm tall, 5.8-6.6 kg in all
(hidden). Its two loop handles stick out toward the arms (-y and +y). Beyond the hob (+x) a stainless sink is set into
the counter: its basin 280 mm along x and 360 mm across, 160 mm deep, with a drain in the middle of its floor. Each
handle is a steel loop 150 mm up the pot's wall: two posts and a bar 46 mm long, 6 mm thick and 10 mm tall whose inner
face is 8 mm off the wall, so the gap between the bar and the wall is narrower than a fingertip. Each handle is riveted
on: what its rivets hold is hidden (40-47 N), less than the whole pot weighs and more than half of it. The pot is hot:
only its handles may be touched, and it must never tilt more than 5 deg (the soup), nor touch the counter or the sink.

Coordinates: metres, Z up; counter top z = 0.80, the arms' bases on riser plates at z = 0.812. Everything the arms, the
tools and the pot can touch is a real PhysX collider (the counter top round the sink, the sink's basin, the hob; the
pot's body; each handle's bar and posts); the kitchen around is visual only.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the rivets, a fixed joint pot -> handle for each handle
(/World/Cell/Mech/RivetR, /World/Cell/Mech/RivetL). The runtime hook measures the load of the robot and its tools on
each handle, up or down (the vertical contact impulses, averaged over the last 0.5 s) and disables that handle's joint
once, if the load exceeds the rivets' hidden strength: the handle comes off and falls.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "stockpot-into-the-sink"
TITLE = "Stockpot into the sink"
GOAL = "Lower the full stockpot from the hob into the sink, touching it only by its handles and keeping it level."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 94000
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · handle rivets = declared breakable joints (strength hidden)"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: the pot's mass, the rivets' strength."
BENCH_Z = 0.80                                # counter top
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.05, -1.00, 1.50), (0.52, 0.0, 0.88), 28.0)
PIP_OFF = (0.10, -0.16, 0.06)
PIP_FOCAL = 40.0
PARTS = {"pot": ROOT + "/Pot", "handle_r": ROOT + "/HandleR", "handle_l": ROOT + "/HandleL"}
SEALABLE = {"pot": False, "handle_r": False, "handle_l": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
RIVET_J = {"r": ROOT + "/Mech/RivetR", "l": ROOT + "/Mech/RivetL"}
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y (the tool stations stand beyond its y ends)
COUNTER_Y0, COUNTER_Y1 = -0.80, 0.80
HOB = (0.39, 0.0, 0.24, 0.30, 0.006)          # the hob: centre x, y, size x, y, thickness
SINK = (0.660, 0.0, 0.280, 0.360, 0.160, 0.003)   # the sink's basin: centre x, y, inside x, y, deep (to its floor), its sheet
DRAIN = 0.022                                  # the drain's radius (a grid in the basin's floor, flush)
POT_R, POT_H = 0.120, 0.200                   # the pot: outer radius, height
POT_COM = 0.085                               # its centre of mass above its base (soup and all)
H_Z = 0.150                                   # a handle's bar: its underside this far above the pot's base
BAR_L, BAR_T, BAR_H = 0.046, 0.006, 0.010     # the bar: long (along the wall), thick (outward), tall
GAP = 0.008                                   # the bar's inner face off the wall (at the handle's middle)
POST_X, POST_W = 0.020, 0.006                 # the posts: their middles this far either side of the handle's middle; wide
HANDLE_MASS = 0.40
LOAD_ROWS = 15                                # a handle's load, averaged over this many 1/30 s rows (0.5 s)
POT_DAMP = (0.5, 4.0)                         # the pot's linear and angular damping (the soup's slosh damps its swing)
TILT_MAX = 5.0


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    px, py, pyaw = HOB[0] + j(0.010), HOB[1] + j(0.010), j(4.0)
    mass = float(rng.uniform(5.0, 5.8))       # hidden: the full pot without its two handles (kg)
    rivet = float(rng.uniform(40.0, 47.0))    # hidden: what one handle's rivets hold (N)
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    hob_top = BT + HOB[4]
    handles = {}
    for s_, side in ((-1, "r"), (1, "l")):
        hx, hy = _rot(pyaw, 0.0, s_ * POT_R)
        handles[side] = {"root_xyz": r5([px + hx, py + hy, hob_top + H_Z]), "yaw_deg": round(pyaw + (0.0 if s_ > 0 else 180.0), 3)}
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, -0.32, BT + 0.012],
        "clear_top_z": hob_top + POT_H + 0.08,
        "arms": {"right": {"base": [0.0, -0.32, BT + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BT + 0.012], "station_key": "station_left"}},
        "hob": {"center_xy": [HOB[0], HOB[1]], "size_xy": [HOB[2], HOB[3]], "top_z": round(hob_top, 5)},
        "sink": {"center_xy": [SINK[0], SINK[1]], "inside_xy": [SINK[2], SINK[3]], "floor_z": round(BT - SINK[4], 5), "rim_z": BT,
                 "drain_r": DRAIN},
        "pot": {"center_xy": r5([px, py]), "yaw_deg": round(pyaw, 3), "base_z": round(hob_top, 5), "r": POT_R, "h": POT_H,
                "mass_kg": round(mass, 4)},
        "handles": handles, "rivet_N": round(rivet, 3),
        "station": {"center_xy": [-0.05, -0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BT + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["pot.mass_kg (the full pot's mass, without its two handles)", "rivet_N (what one handle's rivets hold)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - SINK[4] - 0.010, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only kitchen: tiled floor, walls, a splashback behind the counter, wall cabinets, a window, a fridge, a
    kettle, a fruit bowl and a tumbler. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 3.0)
    XW = COUNTER_X1 + 0.06
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("KitchenWall", (.90, .87, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("KitchenWall2", (.86, .84, .78), .85), .002, 3.0)
    A.box(P + "/Splashback", (XW - 0.005, 0.0, BT + 0.30), (0.01, 1.6, 0.56), A.mat("SplashTiles", (.62, .72, .74), .3), .001, 6.0)
    cab = A.mat("KitchenCabinetSage", (.48, .56, .47), .5); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.55, 0.0, 0.55)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.box(P + "/Fridge", (-0.90, 1.30, 0.95), (0.70, 0.66, 1.90), A.mat("FridgeSteel", (.78, .79, .80), .25, .8), .02)
    A.prism(P + "/Kettle", (0.88, 0.55, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (0.88, -0.55, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (0.88 + dx, -0.55 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
    glass = A.mat("TumblerGlass", (.86, .90, .92), .08, opacity=0.4)
    A.prism(P + "/Tumbler", (0.86, 0.32, BT + 0.05), 0.035, 0.10, glass, 32, r_top=0.04)
    lamp = A.mat("KitchenLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.0, 8.6))
    for i, x in enumerate((-0.2, 1.0)):
        A.box(P + f"/Lamp{i}", (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return info


def add_counter(A, spec):
    """The counter: a 40 mm laminate top round the sink's cut-out (four colliders) on sage cabinets (lower under the
    sink), the arms' riser plates; the sink: a stainless basin (floor and four walls, colliders), its rim flange and
    drain (visual)."""
    top = A.mat("CounterLaminate", (.82, .80, .76), .35)
    front = A.mat("CounterFronts", (.42, .50, .42), .5)
    pmc = A.pmat("counter", .45, .4)
    x0, x1, y0, y1 = COUNTER_X0, COUNTER_X1, COUNTER_Y0, COUNTER_Y1
    sx, sy, ix, iy, dp, t = SINK
    hx0, hx1, hy0, hy1 = sx - ix / 2 - t, sx + ix / 2 + t, sy - iy / 2 - t, sy + iy / 2 + t
    for name, (a0, a1, b0, b1) in (("TopA", (x0, hx0, y0, y1)), ("TopB", (hx1, x1, y0, y1)), ("TopC", (hx0, hx1, y0, hy0)), ("TopD", (hx0, hx1, hy1, y1))):
        c = ((a0 + a1) / 2, (b0 + b1) / 2, BT - 0.02); sz = (a1 - a0, b1 - b0, 0.04)
        A.box(ROOT + "/Bench/" + name, c, sz, top, .002, .5)
        A.collider_box(ROOT + "/Bench/" + name + "Col", c, sz, pmc)
    for name, (a0, a1, ztop) in (("CabA", (x0 + 0.02, hx0, BT - 0.04)), ("CabS", (hx0, hx1, BT - 0.20)), ("CabB", (hx1, x1 - 0.02, BT - 0.04))):
        A.box(ROOT + "/Bench/" + name, ((a0 + a1) / 2, (y0 + y1) / 2, (ztop + 0.08) / 2), (a1 - a0, y1 - y0 - 0.04, ztop - 0.08), front, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(ROOT + "/Bench/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    steel = A.mat("SinkSteel", (.72, .73, .75), .22, .9); pms = A.pmat("sink_steel", .35, .3)
    zf = BT - dp
    for name, c, sz in (("Floor", (sx, sy, zf - t / 2), (ix + 2 * t, iy + 2 * t, t)),
                        ("WallXm", (sx - ix / 2 - t / 2, sy, zf + dp / 2), (t, iy + 2 * t, dp)), ("WallXp", (sx + ix / 2 + t / 2, sy, zf + dp / 2), (t, iy + 2 * t, dp)),
                        ("WallYm", (sx, sy - iy / 2 - t / 2, zf + dp / 2), (ix, t, dp)), ("WallYp", (sx, sy + iy / 2 + t / 2, zf + dp / 2), (ix, t, dp))):
        A.box(ROOT + "/Sink/" + name, c, sz, steel, .001)
        A.collider_box(ROOT + "/Sink/" + name + "Col", c, sz, pms)
    fl = 0.020
    for name, c, sz in (("FlangeXm", (hx0 - fl / 2, sy, BT + 0.0006), (fl, hy1 - hy0 + 2 * fl, 0.0012)), ("FlangeXp", (hx1 + fl / 2, sy, BT + 0.0006), (fl, hy1 - hy0 + 2 * fl, 0.0012)),
                        ("FlangeYm", (sx, hy0 - fl / 2, BT + 0.0006), (hx1 - hx0, fl, 0.0012)), ("FlangeYp", (sx, hy1 + fl / 2, BT + 0.0006), (hx1 - hx0, fl, 0.0012))):
        A.box(ROOT + "/Sink/" + name, c, sz, steel, .0005)
    A.prism(ROOT + "/Sink/Drain", (sx, sy, zf + 0.0003), DRAIN, 0.0006, A.mat("DrainGrid", (.35, .35, .37), .4, .9), 32)
    A.prism(ROOT + "/Sink/DrainHole", (sx, sy, zf + 0.0007), DRAIN * 0.35, 0.0002, A.mat("DrainDark", (.03, .03, .03), .8), 24)
    A.box(ROOT + "/Sink/Tap", (sx + ix / 2 + 0.06, sy, BT + 0.15), (0.03, 0.03, 0.30), steel, .006)
    A.box(ROOT + "/Sink/Spout", (sx + ix / 2 + 0.01, sy, BT + 0.29), (0.11, 0.025, 0.025), steel, .006)
    return {"counter_top_z": BT, "sink": [hx0, hx1, hy0, hy1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("KitchenTiles", (.70, .66, .60), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["counter"] = add_counter(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]}, floor_z=0.0, base_color=(.78, .80, .82),
                                             stripe=(.95, .55, .10), cabinet=True)
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_pts(poly_xy, z0, z1):
    return [[x, y, z] for x, y in poly_xy for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0006):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _ring(A, path, r_in, r_out, z0, z1, look, n=64):
    """A flat ring about z (visual)."""
    c = _poly(1.0, n); pts = [[r * x, r * y, z] for r, z in ((r_out, z0), (r_out, z1), (r_in, z1), (r_in, z0)) for x, y in c]
    faces = [[a * n + k, a * n + (k + 1) % n, b * n + (k + 1) % n, b * n + k] for a, b in ((0, 1), (1, 2), (2, 3), (3, 0)) for k in range(n)]
    return A.mesh(path, pts, faces, look)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def handle_pieces():
    """A handle's convex pieces in its own frame (origin on the wall at the handle's middle, level with the bar's
    underside; x along the wall, y outward, z up): the bar and the two posts (each 1.5 mm into the wall)."""
    bar = box_pts([-BAR_L / 2, GAP, 0.0], [BAR_L / 2, GAP + BAR_T, BAR_H])
    posts = [box_pts([s * POST_X - POST_W / 2, -0.003, 0.0], [s * POST_X + POST_W / 2, GAP + 0.0005, BAR_H]) for s in (-1, 1)]
    return [("Bar", bar), ("PostA", posts[0]), ("PostB", posts[1])]


def add_task(A, spec):
    """The hob (static), the pot and its two handles (free rigid bodies; the rivets are added in post_build). The sink
    is built with the counter."""
    hb = spec["hob"]; hx, hy = hb["center_xy"]; sx, sy = hb["size_xy"]; ht = HOB[4]
    glass = A.mat("HobGlass", (.03, .03, .035), .15, .3)
    A.box(ROOT + "/Hob/Plate", (hx, hy, BT + ht / 2), (sx, sy, ht), glass, .002)
    A.collider_box(ROOT + "/Hob/PlateCol", (hx, hy, BT + ht / 2), (sx, sy, ht), A.pmat("hob_glass", .35, .3))
    ring = A.mat("HobRingHot", (.55, .08, .03), .5, 0, emissive=(2.2, 0.35, 0.08))
    for k, (dx, dy, r) in enumerate(((0.0, 0.0, 0.095), (0.0, 0.0, 0.065))):
        A.prism(ROOT + f"/Hob/Ring{k}", (hx + dx, hy + dy, BT + ht + 0.0001), r, 0.0002, ring if k == 0 else glass, 48)
    A.box(ROOT + "/Hob/Knobs", (hx - sx / 2 + 0.02, hy, BT + ht + 0.004), (0.02, 0.10, 0.008), A.mat("HobKnob", (.6, .6, .62), .3, .8), .003)
    # ---- the pot: a free rigid body, its frame at the middle of its base
    p = spec["pot"]; px, py = p["center_xy"]; yaw = p["yaw_deg"]; z0 = p["base_z"]
    PP = PARTS["pot"]
    pp = S._rigid(A, PP, (float(px), float(py), float(z0)), float(yaw), float(p["mass_kg"]))
    UsdPhysics.MassAPI(pp).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, POT_COM))
    prb = PhysxSchema.PhysxRigidBodyAPI(pp); prb.CreateLinearDampingAttr(POT_DAMP[0]); prb.CreateAngularDampingAttr(POT_DAMP[1])
    pm_pot = A.pmat("pot_steel", .35, .3)
    _hull(A, PP + "/BodyCol", _prism_pts(_poly(POT_R, 32), 0.0, POT_H), pm=pm_pot, offset=0.0006)
    steel = A.mat("PotSteel", (.78, .79, .80), .18, .95); dark = A.mat("PotBase", (.22, .22, .23), .4, .8)
    soup = A.mat("Soup", (.62, .38, .12), .35, 0.0, emissive=(0.06, 0.03, 0.0))
    A.prism(PP + "/Body", (0.0, 0.0, 0.006 + (POT_H - 0.012) / 2), POT_R, POT_H - 0.012, steel, 64)
    A.prism(PP + "/Base", (0.0, 0.0, 0.003), POT_R - 0.004, 0.006, dark, 64)
    _ring(A, PP + "/Rim", POT_R - 0.004, POT_R + 0.002, POT_H - 0.006, POT_H, steel)
    A.prism(PP + "/Soup", (0.0, 0.0, POT_H - 0.0045), POT_R - 0.004, 0.002, soup, 64)     # full: 3.5 mm below the rim (the collider is solid)
    for k in range(5):                                    # a few vegetables floating in it (visual)
        a = 2 * math.pi * k / 5 + 0.4
        A.box(PP + f"/Veg{k}", (0.06 * math.cos(a), 0.06 * math.sin(a), POT_H - 0.0045), (0.016, 0.016, 0.006),
              A.mat(f"Veg{k % 3}", ((.85, .45, .10), (.30, .55, .20), (.90, .85, .70))[k % 3], .5), .002)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(PP + "/BodyCol")).MakeInvisible()
    # ---- the handles: free rigid bodies (riveted to the pot in post_build)
    hm = A.mat("HandleSteel", (.70, .71, .73), .25, .95); pm_h = A.pmat("handle_steel", .45, .4)
    out = {"pot": PP}
    for side, key in (("r", "handle_r"), ("l", "handle_l")):
        h = spec["handles"][side]; HP = PARTS[key]
        hp = S._rigid(A, HP, tuple(float(v) for v in h["root_xyz"]), float(h["yaw_deg"]), HANDLE_MASS)
        for name, pts in handle_pieces():
            _hull(A, HP + "/Col" + name, pts, pm=pm_h, offset=0.0005)
            _hull(A, HP + "/" + name, pts, hm)
        for s_ in (-1, 1):                                # rivet heads on the wall (visual)
            A.prism(HP + f"/Rivet{'A' if s_ < 0 else 'B'}", (s_ * POST_X, -0.0010, BAR_H / 2), 0.0035, 0.002, hm, 16, axis="Y")
        UsdPhysics.FilteredPairsAPI.Apply(hp).CreateFilteredPairsRel().SetTargets([Sdf.Path(PP)])
        out[key] = HP
    return out


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual); the declared rivets:
    a fixed joint pot -> handle for each handle (disabled by the runtime hook when the push on it exceeds the rivets'
    hidden strength)."""
    from robodiy_sim import bimanual as BIM
    stage = H["stage"]; p = spec["pot"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    for side, key in (("r", "handle_r"), ("l", "handle_l")):
        h = spec["handles"][side]
        lx, ly = _rot(-p["yaw_deg"], h["root_xyz"][0] - p["center_xy"][0], h["root_xyz"][1] - p["center_xy"][1])
        k = UsdPhysics.FixedJoint.Define(stage, RIVET_J[side])
        k.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["pot"])]); k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[key])])
        k.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), float(H_Z)))
        k.CreateLocalRot0Attr().Set(_q(h["yaw_deg"] - p["yaw_deg"]))
        k.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
        k.CreateBreakForceAttr(1.0e9); k.CreateBreakTorqueAttr(1.0e9)              # broken by the runtime hook only
        k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    info = BIM.add_second_arm(H, spec, None)
    info["rivets"] = dict(RIVET_J)
    return info


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 650., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.),
             ("TaskLamp", (0.52, 0.0, BT + 0.75), (0.40, 0.30), 220., 5000.)]
    return S.add_rect_lights(A, rects, (0.52, 0.0, 0.95), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Bench/" in p: return "counter"
    if "/Hob/" in p: return "hob"
    if "/Sink/Floor" in p: return "sink floor"
    if "/Sink/" in p: return "sink"
    return None


def _R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def handle_rest(spec, side):
    """A handle's rest pose in the pot's frame: (origin, its x axis, its y axis = outward)."""
    p = spec["pot"]; h = spec["handles"][side]
    lx, ly = _rot(-p["yaw_deg"], h["root_xyz"][0] - p["center_xy"][0], h["root_xyz"][1] - p["center_xy"][1])
    a = math.radians(h["yaw_deg"] - p["yaw_deg"])
    return np.array([lx, ly, H_Z]), np.array([math.cos(a), math.sin(a), 0.0]), np.array([-math.sin(a), math.cos(a), 0.0])


def pot_geom(env):
    """The pot: its tilt (deg), its base's middle (world xyz), and each handle's offset from its riveted place (mm)."""
    sp = env.spec; st = env.part_state("pot"); R = _R(st["quat_wxyz"]); pos = np.asarray(st["pos"], float)
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))
    off = {}
    for side, key in (("r", "handle_r"), ("l", "handle_l")):
        o, _, _ = handle_rest(sp, side)
        hp = np.asarray(env.part_state(key)["pos"], float)
        off[side] = float(np.linalg.norm(R.T @ (hp - pos) - o)) * 1000.0
    return tilt, pos, off


def on_contact_wants(n0, n1):
    return ("handle_r" in (n0, n1) or "handle_l" in (n0, n1)) and any(n.startswith("tool:") or n.startswith("robot:") for n in (n0, n1))


def on_contact(env, n0, n1, pts, friction=None):
    """The push of the robot and its tools on each handle: the contact impulses of each pair, summed (as vectors) until
    the next 1/30 s row."""
    st = _st(env)
    side = "r" if "handle_r" in (n0, n1) else "l"
    key = n0 + "|" + n1
    acc = st["imp"][side].setdefault(key, np.zeros(3))
    for _, imp in pts:
        acc += np.asarray(imp, float)


def _st(env):
    st = getattr(env, "_pt", None)
    if st is None:
        st = env._pt = {"tmax": 0.0, "torn": [], "lifted": False, "on": False, "imp": {"r": {}, "l": {}}, "t_prev": None,
                        "load_max": {"r": 0.0, "l": 0.0}, "changes": [], "hist": {"r": [], "l": []}}
    return st


def handle_loads(env, st):
    """Each handle's load (N): the robot's and its tools' push on it, up or down, averaged since the previous row."""
    t = float(env.world.current_time); dt = None if st["t_prev"] is None else t - st["t_prev"]; st["t_prev"] = t
    out = {}
    for side in ("r", "l"):
        f = sum(abs(float(v[2])) for v in st["imp"][side].values())        # the vertical load on the handle, up or down
        out[side] = f / dt if dt and dt > 1e-6 else 0.0
        st["imp"][side] = {}
        h = st["hist"][side]; h.append(out[side])
        if len(h) > LOAD_ROWS:
            h.pop(0)
    return out


def extra_state(env):
    """30 Hz: pot_tilt_deg, pot_tilt_max_deg, pot_dx_mm / pot_dy_mm (its base's middle from the drain's centre),
    pot_up_mm (its base above the sink's floor), pot_lift_mm (above the hob's top), handle_r_off_mm / handle_l_off_mm
    (each handle's offset from its riveted place in the pot's frame), torn (latched: a handle came off). Events:
    pot_lifted, pot_in_sink, handle_torn."""
    sp = env.spec; st = _st(env)
    tilt, pos, off = pot_geom(env); load = handle_loads(env, st)
    st["tmax"] = max(st["tmax"], tilt)
    sk = sp["sink"]; dx = float(pos[0] - sk["center_xy"][0]); dy = float(pos[1] - sk["center_xy"][1])
    up = float(pos[2] - sk["floor_z"]); lift = float(pos[2] - sp["hob"]["top_z"])
    for side in ("r", "l"):
        held = sum(st["hist"][side]) / max(1, len(st["hist"][side]))        # the load held over the last 0.5 s
        st["load_max"][side] = max(st["load_max"][side], held)
        if held > float(sp["rivet_N"]) and side not in st["torn"]:
            st["torn"].append(side)
            UsdPhysics.Joint(env.stage.GetPrimAtPath(RIVET_J[side])).GetJointEnabledAttr().Set(False)
            tnow = round(float(env.world.current_time), 4)
            st["changes"].append({"joint": RIVET_J[side], "change": "jointEnabled -> False (the rivets gave way)", "t": tnow,
                                  "load_N": round(held, 2)})
            env.event("handle_torn", handle=("right" if side == "r" else "left"), load_N=round(held, 1),
                      label="a handle tore off the pot")
    if not st["lifted"] and lift > 0.010:
        st["lifted"] = True
        env.event("pot_lifted", label="the pot is off the hob")
    if not st["on"] and abs(up) < 0.002 and math.hypot(dx, dy) < 0.030 and tilt < 2.0:
        st["on"] = True
        env.event("pot_in_sink", label="the pot stands in the sink")
    return {"pot_tilt_deg": round(tilt, 3), "pot_tilt_max_deg": round(st["tmax"], 3), "pot_dx_mm": round(1000 * dx, 2),
            "pot_dy_mm": round(1000 * dy, 2), "pot_up_mm": round(1000 * up, 2), "pot_lift_mm": round(1000 * lift, 2),
            "handle_r_off_mm": round(off["r"], 2), "handle_l_off_mm": round(off["l"], 2), "handle_r_load_N": round(load["r"], 2),
            "handle_l_load_N": round(load["l"], 2), "torn": list(st["torn"])}


def audit_extra(env):
    st = getattr(env, "_pt", None) or {}
    return {"declared_joint_changes": st.get("changes", []), "handle_load_max_N": st.get("load_max", {}),
            "note": "the pot and its two handles are free rigid bodies; each handle is riveted on by a declared fixed joint "
                    "(/Mech/RivetR, /Mech/RivetL), disabled once by the runtime hook if the push of the robot and its tools on that handle, "
                    "up or down (averaged over 0.5 s), exceeds the rivets' hidden strength. No pose writes to parts."}


def hud(env):
    try:
        tilt, pos, off = pot_geom(env); st = getattr(env, "_pt", None) or {}
        lift = 1000.0 * (float(pos[2]) - env.spec["hob"]["top_z"])
        return (f"Measured: pot tilted {tilt:.1f} deg (max {st.get('tmax', 0.0):.1f}), {lift:+.0f} mm above the hob · handles "
                f"{'on' if not st.get('torn') else 'TORN: ' + ','.join(st['torn'])} · active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return np.asarray(env.part_state("handle_r")["pos"], float)


def _handle_obs(env, side, key):
    sp = env.spec; st = env.part_state(key); R = _R(st["quat_wxyz"]); o = np.asarray(st["pos"], float)
    mid = o + R @ np.array([0.0, GAP + BAR_T / 2, 0.0])
    return {"pos": np.round(o, 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
            "bar_underside_middle_xyz": np.round(mid, 5).tolist(),
            "outward_xyz": np.round(R[:, 1], 5).tolist(), "along_xyz": np.round(R[:, 0], 5).tolist(),
            "geometry_m": {"bar_long": BAR_L, "bar_thick": BAR_T, "bar_tall": BAR_H, "gap_bar_to_wall": GAP,
                           "posts_at": [-POST_X, POST_X], "post_wide": POST_W},
            "note": "pos = the handle's middle on the pot's wall, level with the bar's underside; local x along the wall, "
                    "local y outward, z up. The bar runs along x from -23 to +23 mm, its inner face 8 mm out from the "
                    "wall; two posts (6 mm wide) at x = -20 and +20 mm join it to the wall"}


def privileged_observation(env):
    sp = env.spec; st = getattr(env, "_pt", None) or {}
    sc = env.part_state("pot"); tilt, pos, off = pot_geom(env)
    objs = {"pot": {"pos": np.round(sc["pos"], 5).tolist(), "quat_wxyz": np.round(sc["quat_wxyz"], 5).tolist(), "r_m": POT_R,
                    "h_m": POT_H, "tilt_deg": round(tilt, 3), "tilt_max_deg": round(st.get("tmax", 0.0), 3),
                    "note": "pos = the middle of the pot's base; it stands free (its mass is not reported). It is hot: "
                            "only its handles may be touched"},
            "handle_r": dict(_handle_obs(env, "r", "handle_r"), offset_from_rivets_mm=round(off["r"], 2)),
            "handle_l": dict(_handle_obs(env, "l", "handle_l"), offset_from_rivets_mm=round(off["l"], 2))}
    fx = {"counter_top_z": BT, "counter_x": [COUNTER_X0, COUNTER_X1], "counter_y": [COUNTER_Y0, COUNTER_Y1],
          "hob": {"center_xy": sp["hob"]["center_xy"], "size_xy": sp["hob"]["size_xy"], "top_z": sp["hob"]["top_z"]},
          "sink": {"drain_center_xy": sp["sink"]["center_xy"], "inside_xy": sp["sink"]["inside_xy"], "floor_z": sp["sink"]["floor_z"],
                   "rim_z": sp["sink"]["rim_z"], "drain_r": sp["sink"]["drain_r"],
                   "note": "a basin set into the counter: its inside is inside_xy (x, y) about drain_center_xy, its floor at floor_z, "
                           "its rim flush with the counter top"},
          "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                   "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
          "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21,
                         "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist cameras on the hands
    are added by the platform (wrist, wrist_left)."""
    hz = BT + HOB[4] + H_Z
    return {
        "overview": MAIN_CAM,
        "pot_side": ((0.53, -0.75, hz + 0.05), (0.53, 0.0, hz - 0.02), 28.0),     # from the right arm's side, level with the handles
        "pot_top": ((0.95, 0.0, BT + 0.90), (0.53, 0.0, BT + 0.10), 30.0),         # from above and beyond
        "sink": ((0.66, -0.55, BT + 0.30), (0.66, 0.0, BT - 0.10), 32.0),          # into the basin from the right arm's side
    }
