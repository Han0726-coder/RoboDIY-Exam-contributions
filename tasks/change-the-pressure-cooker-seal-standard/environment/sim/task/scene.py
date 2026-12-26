"""Scene module of the RoboDIY Exam task change-the-pressure-cooker-seal: change the sealing ring of a pressure cooker's
lid and clear its vent.

A kitchen counter. The lid lies upside down in a round stand, its inside up, fixed. All round it stands a rim 35 mm high.
On the inside face: a raised vent (a hole 7 mm across) under a clipped-on steel sieve cap; a safety valve; a clamp plate held
by a captive nut in a collar, which reaches over the sealing ring; the ring itself in a groove, its top 2 mm below the groove's
edge, a notch in its outside on a pin of the lid; and two gaps in the groove's outer wall. Under the stand a drip tray; beside
it a mat with a cork, a round holder with the new ring, a bin.

Coordinates: metres, Z up, robot base on the counter (top z = 0.80). The lid's own frame: origin on its axis at the height of
its inside face; +x from the axis to the pin, the gaps at +-y, the clamp plate at -x, the vent at +x inside the ring.

Declared mechanisms (all joints under /World/Cell/Mech/):
  * Crimp, Crimp_<n>: the sieve cap's clip, a breakable D6 joint world -> cap that resists a pull up (it lets go above a
    hidden force); made again when the cap has been pressed home (the click);
  * CapDetent_<n>: the clip's springs hold a cap that is put back 1.2 mm above its seat until it is pressed down with more than
    a hidden force: a D6 joint with a lower limit only, that PhysX breaks. Made whenever a loose cap lies on the vent, straight,
    cocked or flat;
  * Stick: the worn ring sticks in its groove: a breakable D6 joint world -> ring that resists a pull up (hidden force);
  * Spring_<n>_<k>: the new ring is soft and springy (the body is rigid): in the groove's mouth six springs round it, D6 joints
    world -> ring with a stiffness along z (hidden), push it back up to 1.6 mm above its seat wherever it is not held down. It
    snaps home, and the springs are switched off, when at the same moment (any physics step) it is down to 0.5 mm at all six places and a tool presses
    on it in each sixth of the circle, either face up: pressed at one or two places, a real ring goes down there and comes up again elsewhere;
  * PeaWedge: the pea's wedging, a breakable D6 joint world -> pea that resists a push down (hidden force);
  * PlateArt/NutTurn: the captive nut turns in the clamp plate (a revolute joint of a free articulation plate + nut) against a
    friction torque (hidden) while it is on the stud's thread, with a stop at its seat; off the thread it turns freely, without a stop;
  * PlateClamp_<n>: while the nut is on the thread the plate cannot come off the stud: a fixed joint world -> plate, released
    when the nut has been loosened one full turn and made again when the plate is down over the stud again, at any yaw, and the nut has been turned
    20 deg the closing way (the thread catches: its seat is then 340 deg further, however far the nut was turned while it was off).
    The nut's travel along the thread is not modelled.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "change-the-pressure-cooker-seal"
TITLE = "Pressure cooker lid: sieve cap, blocked vent and sealing ring"
GOAL = ("Change the sealing ring of the pressure cooker's lid and clear its vent: the worn ring into the bin, the pea out of the "
        "vent, the new ring pressed into its groove, then the clamp plate, its nut and the sieve cap back in place.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 73000
FOOTER = "Tool change and 3D print = assumed black-box service · clips, sticking, wedging, thread = declared joints (forces hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: every holding force, the nut's torque, how deep the pea sits."
BT = 0.80                                     # counter top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.07, 0.74, 1.52), (0.46, -0.02, 0.86), 24.0)
PIP_OFF = (0.17, 0.13, 0.15)
PIP_FOCAL = 34.0
MECH = ROOT + "/Mech"
ART = MECH + "/PlateArt"
PARTS = {"sieve_cap": ROOT + "/SieveCap", "clamp_plate": ART + "/Plate", "worn_ring": ROOT + "/WornRing", "new_ring": ROOT + "/NewRing",
         "pea": ROOT + "/Pea"}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [MECH + "/"]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

COUNTER_X0, COUNTER_X1 = -0.34, 1.08          # counter top: x and y
COUNTER_Y0, COUNTER_Y1 = -0.45, 0.78
# --- the lid (its own frame; z = 0 at its inside face)
FACE_H = 0.085                                # the inside face above the counter
LID_T = 0.016                                 # the lid's thickness
RIM_R, RIM_W, RIM_H = 0.090, 0.003, 0.035     # the rim: inner radius, wall, height
G_RI, G_RO, G_D, G_CH = 0.0656, 0.0754, 0.006, 0.001    # the groove: inner / outer radius, depth, chamfer of both edges
GAP_RO, GAP_HALF, GAP_D = 0.087, 7.5, 0.011   # the two gaps (at +-90 deg): outer radius, half-angle (deg), depth
PIN_R, PIN_AT = 0.0025, 0.0759                # the pin for the ring's notch (at 0 deg): radius, distance from the axis
R_RI, R_RO, R_T = 0.0660, 0.0750, 0.004       # the ring: inner / outer radius, thickness (150 mm across, 9 mm wide)
NOTCH_RI, NOTCH_HALF = 0.0720, 3.2            # its notch: down to this radius, half-angle (deg)
R_SKIN = 0.0002                               # its colliders are this much smaller all round and keep this distance (rest offset)
R_MASS = 0.050
VENT_X = 0.030                                # the vent's axis
VENT_R, BOSS_R, BOSS_H = 0.0035, 0.0145, 0.0095   # its hole, the raised boss round it
VALVE_X, VALVE_R, VALVE_H = -0.012, 0.007, 0.025  # the safety valve (a post)
# --- the sieve cap (frame: the middle of its top disc's underside, on the boss's top when seated)
CAP_R, CAP_IN, CAP_T, CAP_SKIRT = 0.018, 0.0155, 0.0015, 0.0065
CAP_MASS, CAP_MU = 0.060, 0.15
CAP_UP = 0.0012                               # the clip's springs hold a loose cap this far above its seat
# --- the clamp plate and its captive nut (frame: the middle of the stud hole, the plate's underside)
STUD_X, STUD_R, STUD_H = -0.042, 0.0030, 0.0105
PLATE_X, PLATE_HW, PLATE_T, PLATE_HOLE = (-0.044, 0.016), 0.016, 0.004, 0.0036   # along the lid's x from the stud, half-width, thickness
COLLAR_RI, COLLAR_RO, COLLAR_H = 0.013, 0.015, 0.014   # the collar round the nut (above the plate)
NUT_AF, NUT_H, NUT_GAP = 0.013, 0.007, 0.0003
PLATE_MASS, NUT_MASS, I_NUT = 0.150, 0.030, 5e-6
LOOSE_DEG, TIGHT_DEG, CATCH_DEG = 360.0, 30.0, 20.0
# --- the pea
PEA_R, PEA_MASS = 0.0034, 0.015        # (a real one weighs 0.3 g; heavier for solver stability: a rod sank into a 3 g pea)
PLACES = 6                                    # the new ring's springs: places round the groove, from 30 deg every 60 deg
RING_UP = 0.0016                              # they push the ring up to this height above its seat (its top 0.4 mm below the edge)
SNAP_UP, SNAP_DEG = 0.0005, 30.0              # home: every place this low, with a tool on the ring within this angle of it
HOLD_R, HOLD_H, HUB_R, HUB_H = 0.0675, 0.030, 0.0652, 0.0030   # the new ring's holder: a round table and its centring hub
BIN_IN, BIN_H = 0.210, 0.045
TRAY_R, TRAY_H = 0.055, 0.014                 # the drip tray
CORK_R, CORK_H = 0.0125, 0.0130               # the cork on the mat
MAT = (0.170, 0.110, 0.003)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: round(float(rng.uniform(a, b)), 4)   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    z0 = BT + FACE_H
    lid = {"center_xy": r5([0.50 + j(0.012), 0.03 + j(0.012)]), "yaw_deg": round(j(15.0), 3), "face_z": round(z0, 5), "rim_top_z": round(z0 + RIM_H, 5),
           "groove_floor_z": round(z0 - G_D, 5)}
    holder = {"center_xy": r5([0.40 + j(0.012), -0.29 + j(0.012)]), "top_z": round(BT + HOLD_H, 5), "ring_yaw_deg": round(j(50.0), 3)}
    bin_ = {"center_xy": r5([0.42 + j(0.012), 0.34 + j(0.010)]), "inner": [BIN_IN, BIN_IN], "wall_h": BIN_H, "floor_z": BT + 0.004}
    mat = {"center_xy": r5([0.68 + j(0.008), -0.19 + j(0.012)]), "top_z": BT + MAT[2]}
    pea_top = u(0.0135, 0.0165)
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012], "clear_top_z": z0 + RIM_H,
        "lid": lid, "holder": holder, "bin": bin_, "mat": mat,
        "cap": {"pull_N": u(40.0, 60.0), "click_N": u(12.0, 20.0)},
        "nut": {"friction_torque_Nm": u(0.6, 1.1), "yaw_deg": round(float(rng.uniform(0.0, 60.0)), 3), "loose_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "worn_ring": {"stick_N": u(9.0, 16.0)},
        "new_ring": {"spring_N": [u(5.0, 8.0) for _ in range(PLACES)]},      # at each place, when the ring is down on its seat
        "pea": {"r": PEA_R, "top_below_vent_m": pea_top, "push_N": u(8.0, 15.0), "z": round(z0 + BOSS_H - pea_top - PEA_R, 5)},
        "drip_tray": {"r": TRAY_R, "floor_z": BT + 0.003, "wall_h": TRAY_H},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.pull_N", "cap.click_N", "nut.friction_torque_Nm", "worn_ring.stick_N", "new_ring.spring_N", "pea.top_below_vent_m", "pea.push_N"],
    }
    spec["drip_tray"]["center_xy"] = r5(lid_xy(spec, VENT_X, 0.0))
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def _rot(yaw_deg):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s], [s, c]])


def lid_xy(spec, x, y):
    """World xy of a point of the lid's frame."""
    return (np.array(spec["lid"]["center_xy"]) + _rot(spec["lid"]["yaw_deg"]) @ np.array([x, y])).tolist()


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
    A.prism(P + "/Kettle", (0.12, 0.64, BT + 0.10), 0.075, 0.20, A.mat("KettleRed", (.70, .12, .10), .3, .2), 32)
    A.prism(P + "/FruitBowl", (-0.17, 0.58, BT + 0.04), 0.12, 0.08, A.mat("BowlWhite", (.92, .92, .90), .3), 32, r_top=0.14)
    for i, (dx, dy, col) in enumerate([(-0.03, 0.02, (.85, .45, .05)), (0.04, -0.01, (.75, .10, .08)), (0.0, -0.05, (.90, .80, .20))]):
        A.prism(P + f"/Fruit{i}", (-0.17 + dx, 0.58 + dy, BT + 0.10), 0.035, 0.06, A.mat(f"Fruit{i}", col, .4), 16)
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
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .45, .4))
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
    UsdGeom.Scope.Define(A.stage, MECH)
    add_lid(A, spec); add_stand(A, spec); add_cap(A, spec); add_plate(A, spec); add_rings(A, spec); add_pea(A, spec); add_bin(A, spec); add_mat(A, spec)
    return info


# ------------------------------------------------------------------------------------------------ geometry helpers
def _circle(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _sector(r0, r1, a0, a1):
    """The four corners (xy) of an annulus sector between the angles a0 and a1 (deg)."""
    return [[r * math.cos(math.radians(a)), r * math.sin(math.radians(a))] for r, a in ((r0, a0), (r1, a0), (r1, a1), (r0, a1))]


def _solid(A, path, rings, look=None, pm=None, offset=.0003):
    """The convex hull of polygons at heights [(poly, z), ...]: a visual with `look`, a collider with `pm`, or both. Authored 100 times
    larger and scaled back: the hull cooking drops vertices closer than an absolute 0.7 (mesh units, mm scale) to the hull."""
    h = A.hull(path, [[100.0 * x, 100.0 * y, 100.0 * z] for poly, z in rings for x, y in poly], look)
    UsdGeom.XformCommonAPI(UsdGeom.Xformable(h)).SetScale(Gf.Vec3f(.01, .01, .01))
    if pm is not None:
        A.make_collider(h, pm, offset)
        if look is None:
            UsdGeom.Imageable(h).MakeInvisible()
    return h


def _tube(A, path, r0, r1, z0, z1, look=None, pm=None, n=32, c=(0.0, 0.0), offset=.0003):
    """A tube of n convex segments; the inner faces are tangent to r0 (nothing reaches into the bore)."""
    ri = r0 / math.cos(math.pi / n)
    for k in range(n):
        q = [[c[0] + x, c[1] + y] for x, y in _sector(ri, r1, 360.0 * k / n, 360.0 * (k + 1) / n)]
        _solid(A, f"{path}{k:02d}", [(q, z0), (q, z1)], look, pm, offset)


# ------------------------------------------------------------------------------------------------ the lid (static)
def add_lid(A, spec):
    L = spec["lid"]; P = ROOT + "/Lid"
    A.xform(P, (*L["center_xy"], L["face_z"]), L["yaw_deg"])
    alu = A.mat("LidAluminium", (.66, .68, .70), .35, .85); rim = A.mat("LidRim", (.55, .57, .60), .28, .9); dark = A.mat("GrooveGrey", (.40, .42, .45), .5, .6)
    brass = A.mat("VentBrass", (.72, .56, .24), .3, .9); red = A.mat("ValveRed", (.70, .10, .08), .4)
    pm = A.pmat("lid_aluminium", .35, .30); pv = A.pmat("vent_brass", .3, .25)
    zb = -LID_T
    is_gap = lambda a: abs(abs((a + 180.0) % 360.0 - 180.0) - 90.0) < GAP_HALF   # noqa: E731
    # the groove: its floor (15 deg sectors; the two gap sectors lie deeper and reach out to GAP_RO), its inner and outer walls
    for k in range(24):
        a0, a1 = 15.0 * k - 7.5, 15.0 * k + 7.5; gap = is_gap(15.0 * k)
        q = _sector(0.0645, GAP_RO + 0.001 if gap else 0.0770, a0, a1)
        _solid(A, P + f"/Groove/Floor{k:02d}", [(q, zb), (q, -GAP_D if gap else -G_D)], dark, pm)
    ro = G_RO / math.cos(math.radians(2.5))
    for k in range(72):
        a = 5.0 * k; a0, a1 = a - 2.5, a + 2.5
        lo, hi = _sector(0.0600, G_RI, a0, a1), _sector(0.0600, G_RI - G_CH, a0, a1)
        _solid(A, P + f"/Groove/In{k:02d}", [(lo, zb), (lo, -G_CH), (hi, 0.0)], alu, pm)
        r = GAP_RO if is_gap(a) else ro
        lo, hi = _sector(r, RIM_R + 0.001, a0, a1), _sector(r + G_CH, RIM_R + 0.001, a0, a1)
        _solid(A, P + f"/Groove/Out{k:02d}", [(lo, zb), (lo, -G_CH), (hi, 0.0)], alu, pm)
    _tube(A, P + "/Rim/S", RIM_R, RIM_R + RIM_W, zb, RIM_H, rim, pm, n=72)
    _solid(A, P + "/Pin", [([[PIN_AT + x, y] for x, y in _circle(PIN_R, 16)], -G_D - 0.001), ([[PIN_AT + x, y] for x, y in _circle(PIN_R, 16)], -0.0020),
                           ([[PIN_AT + x, y] for x, y in _circle(PIN_R - 0.001, 16)], -0.0005)], brass, pm)
    # the inside face within the groove, with a square opening round the vent; the vent: boss and tube in one
    s = 0.0135; ring = _circle(0.0605, 48)
    clip = lambda f: [p for p in ring if f(p)]   # noqa: E731
    yy = lambda x: math.sqrt(0.0605 ** 2 - x * x)   # noqa: E731
    x0, x1 = VENT_X - s, VENT_X + s
    pieces = [clip(lambda p: p[0] < x0) + [[x0, yy(x0)], [x0, -yy(x0)]], clip(lambda p: p[0] > x1) + [[x1, yy(x1)], [x1, -yy(x1)]],
              clip(lambda p: x0 < p[0] < x1 and p[1] > 0) + [[x0, yy(x0)], [x1, yy(x1)], [x0, s], [x1, s]],
              clip(lambda p: x0 < p[0] < x1 and p[1] < 0) + [[x0, -yy(x0)], [x1, -yy(x1)], [x0, -s], [x1, -s]]]
    for k, q in enumerate(pieces):
        _solid(A, P + f"/Face{k}", [(q, zb), (q, 0.0)], alu, pm)
    _tube(A, P + "/Vent/Tube", VENT_R, 0.0195, zb, -0.0002, alu, pv, n=24, c=(VENT_X, 0.0))
    n = 24
    for k in range(n):
        a0, a1 = 360.0 * k / n, 360.0 * (k + 1) / n; ri = VENT_R / math.cos(math.pi / n)
        at = lambda r0: [[VENT_X + x, y] for x, y in _sector(r0, BOSS_R, a0, a1)]   # noqa: E731
        _solid(A, P + f"/Vent/Boss{k:02d}", [(at(ri), -0.001), (at(ri), BOSS_H - 0.001), (at(ri + 0.001), BOSS_H)], brass, pv)
    # the safety valve and the stud
    _solid(A, P + "/Valve", [([[VALVE_X + x, y] for x, y in _circle(VALVE_R, 24)], z) for z in (-0.001, VALVE_H)], red, pm)
    st = lambda r: [[STUD_X + x, y] for x, y in _circle(r, 16)]   # noqa: E731
    _solid(A, P + "/Stud", [(st(STUD_R), -0.001), (st(STUD_R), STUD_H - 0.003), (st(STUD_R - 0.0015), STUD_H)], A.mat("StudSteel", (.75, .76, .78), .25, 1.), pm)


def add_stand(A, spec):
    """The lid's stand: a ring under the lid on four legs, and the drip tray under the vent (static)."""
    L = spec["lid"]; P = ROOT + "/Stand"; h = FACE_H - LID_T
    A.xform(P, (*L["center_xy"], BT), L["yaw_deg"])
    wood = A.mat("StandWood", (.58, .40, .24), .6); pm = A.pmat("stand_wood", .5, .45)
    _tube(A, P + "/Ring", 0.076, 0.096, h - 0.012, h - 0.0002, wood, pm, n=36)
    for k in range(4):
        c, s = math.cos(math.radians(45 + 90 * k)), math.sin(math.radians(45 + 90 * k))
        _solid(A, P + f"/Leg{k}", [([[0.086 * c + x, 0.086 * s + y] for x, y in _circle(0.008, 16)], z) for z in (0.0, h - 0.006)], wood, pm)
    T = ROOT + "/DripTray"; d = spec["drip_tray"]
    A.xform(T, (*d["center_xy"], BT), 0.0)
    enamel = A.mat("TrayEnamel", (.90, .91, .93), .25); pt = A.pmat("tray_enamel", .6, .55)
    _solid(A, T + "/Floor", [(_circle(TRAY_R, 40), 0.0), (_circle(TRAY_R, 40), 0.003)], enamel, pt)
    _tube(A, T + "/Wall", TRAY_R - 0.002, TRAY_R, 0.0, 0.003 + TRAY_H, enamel, pt, n=40)


# ------------------------------------------------------------------------------------------------ the parts
def add_cap(A, spec):
    L = spec["lid"]; P = PARTS["sieve_cap"]
    prim = S.rigid(A, P, (*lid_xy(spec, VENT_X, 0.0), L["face_z"] + BOSS_H), L["yaw_deg"], CAP_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(1.2e-5, 1.2e-5, 2e-5))
    steel = A.mat("SieveSteel", (.80, .81, .83), .2, .95); hole = A.mat("SieveHoles", (.05, .05, .06), .7); pm = A.pmat("cap_steel", CAP_MU, CAP_MU, "min")
    _solid(A, P + "/Top", [(_circle(CAP_R, 40), 0.0), (_circle(CAP_R - 0.0005, 40), CAP_T)], steel, pm)
    _tube(A, P + "/Skirt", CAP_IN, CAP_R, -CAP_SKIRT, 0.0, steel, pm, n=24, offset=.0002)
    for r, m in ((0.0, 1), (0.005, 6), (0.010, 12), (0.0145, 18)):
        for k in range(m):
            a = 2 * math.pi * k / m
            A.prism(P + f"/Hole{int(r * 1e4)}_{k}", (r * math.cos(a), r * math.sin(a), CAP_T + 0.00005), 0.0011, 0.0001, hole, 10)


def add_plate(A, spec):
    """The clamp plate (root) and its captive nut: a free articulation. The nut's collider ignores the stud: it is on its thread."""
    st = A.stage; L = spec["lid"]; P = PARTS["clamp_plate"]; N = ART + "/Nut"
    x, y = lid_xy(spec, STUD_X, 0.0); z = L["face_z"] + 0.0001; yaw = L["yaw_deg"]
    art = UsdGeom.Xform.Define(st, ART).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4); pa.CreateSleepThresholdAttr(0.0)
    prim = S.rigid(A, P, (x, y, z), yaw, PLATE_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(3e-5, 6e-5, 8e-5)); UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(-0.008, 0.0, 0.004))
    blue = A.mat("ClampBlue", (.12, .30, .62), .35, .5); steel = A.mat("NutSteel", (.76, .76, .74), .28, 1.0); pm = A.pmat("clamp_steel", .35, .30)
    c = 0.009; (xa, xb), w = PLATE_X, PLATE_HW
    for k, (px, py, sx, sy) in enumerate((((xa - c) / 2, 0.0, -c - xa, 2 * w), ((xb + c) / 2, 0.0, xb - c, 2 * w), (0.0, (w + c) / 2, 2 * c, w - c), (0.0, -(w + c) / 2, 2 * c, w - c))):
        q = [[px + a * sx / 2, py + b * sy / 2] for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        _solid(A, P + f"/Slab{k}", [(q, 0.0), (q, PLATE_T)], blue, pm)
    _tube(A, P + "/Hole", PLATE_HOLE, 0.0128, 0.0, PLATE_T, blue, pm, n=16, offset=.0002)
    _tube(A, P + "/Collar", COLLAR_RI, COLLAR_RO, PLATE_T - 0.0005, PLATE_T + COLLAR_H, blue, pm, n=24)
    zn = PLATE_T + NUT_GAP; hy = spec["nut"]["yaw_deg"]
    np_ = S.rigid(A, N, (x, y, z + zn), yaw + hy, NUT_MASS)
    UsdPhysics.MassAPI(np_).CreateDiagonalInertiaAttr(Gf.Vec3f(I_NUT, I_NUT, I_NUT))
    rc = NUT_AF / math.sqrt(3); hexa = _circle(rc, 6, math.radians(30.0))                      # flats perpendicular to its x
    _solid(A, N + "/Hex", [(hexa, 0.0), (hexa, NUT_H - 0.0008), ([[.93 * a, .93 * b] for a, b in hexa], NUT_H)], steel, A.pmat("nut_steel", .2, .15))
    A.prism(N + "/Thread", (0, 0, NUT_H + 0.00005), 0.0031, 0.0001, A.mat("NutThread", (.10, .10, .11), .6), 20)
    UsdPhysics.FilteredPairsAPI.Apply(np_).CreateFilteredPairsRel().SetTargets([Sdf.Path(ROOT + "/Lid/Stud")])
    j = UsdPhysics.RevoluteJoint.Define(st, ART + "/NutTurn")
    j.CreateBody0Rel().SetTargets([Sdf.Path(P)]); j.CreateBody1Rel().SetTargets([Sdf.Path(N)]); j.CreateAxisAttr("Z"); j.CreateCollisionEnabledAttr(False)
    a = math.radians(hy) / 2
    j.CreateLocalPos0Attr(Gf.Vec3f(0, 0, float(zn))); j.CreateLocalRot0Attr(Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateLowerLimitAttr(-0.3); j.CreateUpperLimitAttr(7200.0)                              # right-hand thread: seated at 0
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(0.02); d.CreateTargetVelocityAttr(0.0)
    d.CreateMaxForceAttr(float(spec["nut"]["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)


def _ring(A, path, xyz, yaw, look, stripe):
    """A sealing ring: 40 convex segments and a narrower one at its notch (at its local +x). Frame: its middle.
    The colliders are R_SKIN smaller and have R_SKIN as rest offset, so they touch where the visible ring is. Without it PhysX met the faces
    of a press with separate pads exactly coplanar and pushed them apart sideways (thousands of newtons at a light touch)."""
    S.rigid(A, path, xyz, yaw, R_MASS)

    def solid(name, r0, r1, a0, a1, s0=0.0, s1=0.0):
        """One segment: what is seen, and its collider (s0, s1: the skin at an end that faces the notch, as an angle)."""
        q = _sector(r0, r1, a0, a1); _solid(A, path + "/" + name, [(q, -h), (q, h)], look)
        q = _sector(r0 + R_SKIN, r1 - R_SKIN, a0 + s0, a1 - s1); c = _solid(A, path + "/Col" + name, [(q, R_SKIN - h), (q, h - R_SKIN)], None, pm, 2 * R_SKIN)
        PhysxSchema.PhysxCollisionAPI(c.GetPrim()).GetRestOffsetAttr().Set(R_SKIN)
    pm = A.pmat("ring_silicone", .9, .8); h = R_T / 2; n = 40; w = (360.0 - 2 * NOTCH_HALF) / n; ri = R_RI / math.cos(math.radians(w / 2))
    solid("Notch", ri, NOTCH_RI, -NOTCH_HALF, NOTCH_HALF); skin = math.degrees(R_SKIN / R_RO)
    for k in range(n):
        solid(f"S{k:02d}", ri, R_RO, NOTCH_HALF + k * w, NOTCH_HALF + (k + 1) * w, skin * (k == 0), skin * (k == n - 1))
        for s in (-1, 1):
            q = _sector(0.0700, 0.0710, NOTCH_HALF + k * w, NOTCH_HALF + (k + 1) * w)
            _solid(A, path + f"/Line{'P' if s > 0 else 'M'}{k:02d}", [(q, s * h), (q, s * (h + 0.00006))], stripe)


def add_rings(A, spec):
    L = spec["lid"]; H = spec["holder"]
    _ring(A, PARTS["worn_ring"], (*L["center_xy"], L["groove_floor_z"] + R_T / 2 + 0.0001), L["yaw_deg"], A.mat("RingWorn", (.07, .06, .055), .85), A.mat("RingWornLine", (.16, .13, .10), .9))
    P = ROOT + "/Holder"; A.xform(P, (*H["center_xy"], BT), 0.0)
    teal = A.mat("HolderTeal", (.20, .48, .50), .5); pm = A.pmat("holder_plastic", .4, .35)
    _solid(A, P + "/Foot", [(_circle(0.050, 40), 0.0), (_circle(0.050, 40), 0.006)], teal, pm)
    _solid(A, P + "/Stem", [(_circle(0.030, 32), 0.0), (_circle(0.030, 32), HOLD_H - 0.004)], teal, pm)
    _solid(A, P + "/Table", [(_circle(HOLD_R, 48), HOLD_H - 0.005), (_circle(HOLD_R, 48), HOLD_H)], teal, pm)
    _solid(A, P + "/Hub", [(_circle(HUB_R, 48), HOLD_H), (_circle(HUB_R, 48), HOLD_H + 0.0015), (_circle(HUB_R - 0.0015, 48), HOLD_H + HUB_H)], teal, pm)
    _ring(A, PARTS["new_ring"], (*H["center_xy"], H["top_z"] + R_T / 2 + 0.0001), H["ring_yaw_deg"], A.mat("RingNew", (.93, .93, .90), .55), A.mat("RingNewLine", (.70, .74, .76), .6))


def add_pea(A, spec):
    P = PARTS["pea"]; p = spec["pea"]
    prim = S.rigid(A, P, (*lid_xy(spec, VENT_X, 0.0), p["z"]), 0.0, PEA_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6))
    px = PhysxSchema.PhysxRigidBodyAPI(prim); px.CreateAngularDampingAttr(8.0); px.CreateLinearDampingAttr(0.2)   # a dried pea is not a smooth ball
    s = UsdGeom.Sphere.Define(A.stage, P + "/Body"); s.CreateRadiusAttr(PEA_R)
    from pxr import UsdShade
    UsdShade.MaterialBindingAPI.Apply(s.GetPrim()).Bind(A.mat("PeaGreen", (.55, .62, .22), .7))
    A.make_collider(s.GetPrim(), A.pmat("pea", .3, .25), .0001, convex=False)


def add_bin(A, spec):
    b = spec["bin"]; P = ROOT + "/Bin"; h = b["wall_h"]; w = 0.004; i = BIN_IN
    A.xform(P, (*b["center_xy"], BT), 0.0)
    grey = A.mat("BinGrey", (.26, .28, .30), .6); pm = A.pmat("bin", .5, .45)
    for nm, c, sz in (("Floor", (0, 0, 0.002), (i + 2 * w, i + 2 * w, 0.004)), ("N", (0, (i + w) / 2, 0.004 + h / 2), (i + 2 * w, w, h)), ("S", (0, -(i + w) / 2, 0.004 + h / 2), (i + 2 * w, w, h)),
                      ("E", ((i + w) / 2, 0, 0.004 + h / 2), (w, i, h)), ("W", (-(i + w) / 2, 0, 0.004 + h / 2), (w, i, h))):
        A.box(P + "/" + nm, c, sz, grey, .001); A.collider_box(P + "/" + nm + "Col", c, sz, pm)


def add_mat(A, spec):
    m = spec["mat"]; P = ROOT + "/Mat"
    A.xform(P, (*m["center_xy"], BT), 0.0)
    A.box(P + "/Sheet", (0, 0, MAT[2] / 2), MAT, A.mat("MatOlive", (.42, .46, .26), .9), .001); pm = A.pmat("mat_rubber", .7, .6)
    A.collider_box(P + "/SheetCol", (0, 0, MAT[2] / 2), MAT, pm)
    q = lambda r: [[CORK_X + x, y] for x, y in _circle(r, 32)]   # noqa: E731
    _solid(A, P + "/Cork", [(q(CORK_R), MAT[2]), (q(CORK_R), MAT[2] + CORK_H - 0.0015), (q(CORK_R - 0.0015), MAT[2] + CORK_H)], A.mat("Cork", (.74, .56, .36), .9), pm)


CORK_X = -0.045                               # the cork on the mat (along world x from the mat's middle)


# ------------------------------------------------------------------------------------------------ the declared joints
def _d6(stage, path, body, p0, yaw, p1, lim, force=None, lock_rot=False):
    """A D6 joint world -> body between the world point p0 (turned by yaw) and the body's point p1: transZ limited to `lim`, x and y
    free, the rotations locked on request; PhysX breaks it above `force`."""
    j = UsdPhysics.Joint.Define(stage, path); prim = j.GetPrim()
    j.GetBody1Rel().SetTargets([Sdf.Path(body)])
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(float(lim[0])); la.CreateHighAttr(float(lim[1]))
    for ax in ("rotX", "rotY", "rotZ") if lock_rot else ():                  # low > high: locked
        la = UsdPhysics.LimitAPI.Apply(prim, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    a = math.radians(yaw) / 2
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, p0))); j.CreateLocalRot0Attr(Gf.Quatf(math.cos(a), 0.0, 0.0, math.sin(a)))
    j.CreateLocalPos1Attr(Gf.Vec3f(*map(float, p1))); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    if force is not None:
        j.CreateBreakForceAttr(float(force)); j.CreateBreakTorqueAttr(1.0e6)
    j.CreateCollisionEnabledAttr(True); j.CreateJointEnabledAttr(True)
    return prim


def _clamp(stage, path, pos, quat):
    """The nut holds the plate on the stud: a fixed joint world -> plate at its present pose."""
    j = UsdPhysics.FixedJoint.Define(stage, path)
    j.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["clamp_plate"])])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); j.CreateLocalRot0Attr(Gf.Quatf(*map(float, quat)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    j.CreateExcludeFromArticulationAttr(True)                                # else the plate would become a fixed base for good
    j.CreateJointEnabledAttr(True)


def _crimp(stage, spec, n):
    _d6(stage, MECH + ("/Crimp" if n == 0 else f"/Crimp_{n}"), PARTS["sieve_cap"], (*lid_xy(spec, VENT_X, 0.0), spec["lid"]["face_z"] + BOSS_H),
        spec["lid"]["yaw_deg"], (0, 0, 0), (-0.010, 0.0), spec["cap"]["pull_N"], lock_rot=(n == 0))


def post_build(H, spec):
    stage = H["stage"]; L = spec["lid"]; yaw = L["yaw_deg"]; a = math.radians(yaw) / 2
    _crimp(stage, spec, 0)
    _clamp(stage, MECH + "/PlateClamp_0", (*lid_xy(spec, STUD_X, 0.0), L["face_z"] + 0.0001), (math.cos(a), 0.0, 0.0, math.sin(a)))
    _d6(stage, MECH + "/Stick", PARTS["worn_ring"], (*L["center_xy"], L["groove_floor_z"] + R_T / 2 + 0.0001), yaw, (0, 0, 0), (-0.010, 0.0),
        spec["worn_ring"]["stick_N"], lock_rot=True)
    _d6(stage, MECH + "/PeaWedge", PARTS["pea"], (*spec["drip_tray"]["center_xy"], spec["pea"]["z"]), 0.0, (0, 0, 0), (0.0, 0.0005), spec["pea"]["push_N"])
    return {"mech": MECH}


def add_lights(A, spec):
    rects = [("KitchenA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 4800.), ("KitchenB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 4800.),
             ("KeyFront", (1.4, 1.0, 2.0), (1.0, 0.8), 550., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.48, 0.0, 0.88), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime
def name_of(p):
    if p.startswith(ART + "/Nut"): return "nut"
    if "/Lid/Vent" in p: return "vent"
    for k in ("Lid", "Stand", "DripTray", "Holder", "Bin", "Mat"):
        if ROOT + "/" + k in p: return {"DripTray": "drip_tray"}.get(k, k.lower())
    if "/Bench/" in p: return "counter"
    return None


def _mat(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _rel(env, part, x, z):
    """A part's pose against the lid point (x, 0, z): horizontal offset (mm), height (mm), tilt (deg), yaw (deg)."""
    s = env.part_state(part); p, q = s["pos"], s["quat_wxyz"]; c = lid_xy(env.spec, x, 0.0); L = env.spec["lid"]
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, _mat(q)[2, 2]))))
    return 1000 * math.hypot(p[0] - c[0], p[1] - c[1]), 1000 * (p[2] - L["face_z"] - z), tilt, (_yaw(q) - L["yaw_deg"] + 180.0) % 360.0 - 180.0


def _state(env):
    st = getattr(env, "_lid", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        nut = SingleRigidPrim(prim_path=ART + "/Nut", name="clamp_nut"); nut.initialize()
        st = env._lid = {"nut": nut, "prev": None, "turn": 0.0, "max": 0.0, "zero": 0.0, "clamp": MECH + "/PlateClamp_0", "nclamp": 0, "off_max": 0.0,
                         "cap": "clicked", "ncap": 0, "springs": 0, "nspring": 0, "home": False, "press": {}, "down": -100, "step": -1, "worn_out": False, "pea_free": False}
    return st


def _enable(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))


def _nut(env, st):
    """The nut's turn against the plate (deg; 0 = its seat, + = loosened: counter-clockwise from above), and the plate's clamp.
    st["zero"]: the joint's angle at the seat; it moves when the thread catches at another angle than it was left at."""
    y = _yaw(np.asarray(st["nut"].get_world_pose()[1], float)) - _yaw(env.part_state("clamp_plate")["quat_wxyz"])
    if st["prev"] is not None:
        st["turn"] += (y - st["prev"] + 180.0) % 360.0 - 180.0
    st["prev"] = y; a = st["turn"]; st["max"] = max(st["max"], a)
    turn = env.stage.GetPrimAtPath(ART + "/NutTurn"); drive = UsdPhysics.DriveAPI(turn, "angular").GetMaxForceAttr(); stop = UsdPhysics.RevoluteJoint(turn).GetLowerLimitAttr()
    if st["clamp"] and a >= LOOSE_DEG:
        _enable(env, st["clamp"], False); st["clamp"] = None; st["off_max"] = a; drive.Set(0.005); stop.Set(-7200.0)
        env.event("plate_released", nut_deg=round(a, 1), label="declared: the nut is off the stud's thread (one full turn)")
    elif not st["clamp"]:
        off, up, tilt, dy = _rel(env, "clamp_plate", STUD_X, 0.0)
        if off > 1.0 or abs(up) > 0.5 or tilt > 1.0:                        # not down over the stud: the nut turns freely. (At any yaw: a
            st["off_max"] = a                                               # thread does not mind it, and the key can knock the loose plate round)
        st["off_max"] = max(st["off_max"], a)
        if a < st["off_max"] - CATCH_DEG:
            s = env.part_state("clamp_plate"); st["nclamp"] += 1; st["clamp"] = MECH + f"/PlateClamp_{st['nclamp']}"
            st["zero"] += a - (LOOSE_DEG - CATCH_DEG); a = st["turn"] = LOOSE_DEG - CATCH_DEG; stop.Set(st["zero"] - 0.3)
            _clamp(env.stage, st["clamp"], s["pos"], s["quat_wxyz"]); drive.Set(float(env.spec["nut"]["friction_torque_Nm"]))
            env.event("thread_caught", nut_deg=round(a, 1), plate_off_mm=round(off, 2), plate_yaw_deg=round(dy, 2), label="declared: the nut is on the stud's thread again")


def _cap(env, st):
    """The sieve cap's clip: clicked -> (pulled off) loose -> (on the vent) held 1.2 mm up by the springs -> (pressed) clicked.
    A cap that lies cocked on the vent, or that a press or a fall brought flat between two samples, is on the vent too."""
    off, up, tilt, _ = _rel(env, "sieve_cap", VENT_X, BOSS_H); sp = env.spec
    if st["cap"] == "clicked" and (up > 1.0 or tilt > 5.0):
        st["cap"] = "loose"; env.event("cap_unclipped", label="the sieve cap's clip lets go")
    elif st["cap"] == "loose" and off < 5.0 and up < 8.0 and tilt < 20.0:
        st["ncap"] += 1; st["cap"] = "sprung"
        _d6(env.stage, MECH + f"/CapDetent_{st['ncap']}", PARTS["sieve_cap"], (*lid_xy(sp, VENT_X, 0.0), sp["lid"]["face_z"] + BOSS_H), 0.0, (0, 0, 0), (CAP_UP, 10.0), sp["cap"]["click_N"])
    elif st["cap"] == "sprung" and (off > 6.0 or up > 9.0):
        _enable(env, MECH + f"/CapDetent_{st['ncap']}", False); st["cap"] = "loose"
    elif st["cap"] == "sprung" and abs(up) < 0.25 and off < 2.0 and tilt < 1.0:
        _enable(env, MECH + f"/CapDetent_{st['ncap']}", False); _crimp(env.stage, sp, st["ncap"]); st["cap"] = "clicked"
        env.event("cap_clicked", up_mm=round(up, 2), off_mm=round(off, 2), label="the sieve cap clicks on")


def _place(k):
    return 360.0 / PLACES * (k + 0.5)


def _under(env):
    """The points of the new ring (in its own frame) that are underneath at the six places, either face up, and their heights above the groove's floor."""
    L = env.spec["lid"]; s = env.part_state("new_ring"); R = _mat(s["quat_wxyz"]); pts = []
    for k in range(PLACES):
        a = math.radians(_place(k) + L["yaw_deg"]); d = R.T @ np.array([math.cos(a), math.sin(a), 0.0]); d *= (R_RI + R_RO) / 2 / max(math.hypot(d[0], d[1]), 1e-6)
        pts.append(np.array([d[0], d[1], -math.copysign(R_T / 2, R[2, 2])]))
    return pts, [s["pos"][2] + float((R @ p)[2]) - L["groove_floor_z"] for p in pts]


def _ring_springs(env, st):
    """The new ring's springs: on while it lies in the groove's mouth, off when it is taken away or has snapped home. Its two faces
    are alike: either may be up."""
    sp = env.spec; L = sp["lid"]; off, up, tilt, dy = _rel(env, "new_ring", 0.0, -G_D + R_T / 2); r = (R_RI + R_RO) / 2; tilt = min(tilt, 180.0 - tilt)
    now = env.world.current_time_step_index; pts, ups = _under(env)
    path = lambda k: MECH + f"/Spring_{st['nspring']}_{k}"   # noqa: E731
    if not st["home"] and not st["springs"] and off < 1.0 and tilt < 2.0 and abs(dy) < 3.0 and up < 1000 * RING_UP + 0.4:
        st["nspring"] += 1; st["springs"] = PLACES
        for k in range(PLACES):
            w = math.radians(_place(k))
            prim = _d6(env.stage, path(k), PARTS["new_ring"], (*lid_xy(sp, r * math.cos(w), r * math.sin(w)), L["groove_floor_z"]), 0.0,
                       pts[k], (-1.0, 1.0))
            d = UsdPhysics.DriveAPI.Apply(prim, "transZ"); d.CreateTypeAttr("force"); d.CreateTargetPositionAttr(RING_UP)
            d.CreateStiffnessAttr(float(sp["new_ring"]["spring_N"][k]) / RING_UP); d.CreateDampingAttr(20.0); d.CreateMaxForceAttr(100.0)
        env.event("ring_in_mouth", off_mm=round(off, 2), notch_deg=round(dy, 2), label="the new ring lies in the groove's mouth, on its springs")
    pressed = [now - st["press"].get(k, -100) <= 8 for k in range(PLACES)]
    if st["springs"] and (up > 1000 * RING_UP + 1.0 or off > 2.0):           # taken away again
        for k in range(PLACES):
            _enable(env, path(k), False)
        st["springs"] = 0
    elif st["springs"] and all(pressed) and now - st["down"] <= 8:           # a short press between two samples counts too
        for k in range(PLACES):
            _enable(env, path(k), False)
        st["springs"] = 0; st["home"] = True
        env.event("ring_home", highest_mm=round(1000 * max(ups), 2), label="the new ring, pressed down all the way round, snaps home")
    elif st["home"] and max(ups) > 0.002:
        st["home"] = False                                                   # pulled out again
    return sum(pressed)


def on_contact_wants(n0, n1):
    return "new_ring" in (n0, n1) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """Every physics step: which of the six places of the new ring a tool presses on from above (contact points in the upper half of
    the ring), and whether the ring is down at all of them."""
    st = _state(env); L = env.spec["lid"]; c = L["center_xy"]; z = env.part_state("new_ring")["pos"][2]; now = env.world.current_time_step_index
    if st["step"] != now:
        st["step"] = now
        if max(_under(env)[1]) < SNAP_UP:
            st["down"] = now
    for p, _ in points:
        if p[2] > z:
            a = math.degrees(math.atan2(p[1] - c[1], p[0] - c[0])) - L["yaw_deg"]
            for k in range(PLACES):
                if abs((a - _place(k) + 180.0) % 360.0 - 180.0) <= SNAP_DEG:
                    st["press"][k] = now


def ring_high_mm(spec, pos, quat):
    """The highest point of the ring's lower outer edge above the groove's floor (mm)."""
    R = _mat(quat); n = R[:, 2] * math.copysign(1.0, R[2, 2])
    c = np.asarray(pos, float) - R_T / 2 * n
    return 1000 * (c[2] + R_RO * math.hypot(n[0], n[1]) - spec["lid"]["groove_floor_z"])


def extra_state(env):
    """30 Hz: nut_deg (0 = its seat, + = loosened), nut_max_deg, plate_held (the nut is on the thread), cap_clicked, cap_was_off,
    ring_high_mm (the new ring's highest point above its seat), ring_home (it has snapped home), ring_places (how many of its six places
    a tool presses on), wrist_N (the net contact force at the wrist, mean of the 1/30 s); and the declared joints' switches."""
    st = _state(env)
    _nut(env, st); _cap(env, st); places = _ring_springs(env, st)
    if not st["worn_out"] and _rel(env, "worn_ring", 0.0, -G_D + R_T / 2)[1] > 1.0:
        st["worn_out"] = True; env.event("worn_ring_unstuck", label="the worn ring comes off its groove")
    if not st["pea_free"] and env.spec["pea"]["z"] - env.part_state("pea")["pos"][2] > 0.001:
        st["pea_free"] = True; env.event("pea_unwedged", label="the pea lets go")
    n = env.part_state("new_ring")
    return {"nut_deg": round(st["turn"], 2), "nut_max_deg": round(st["max"], 2), "plate_held": bool(st["clamp"]), "cap_clicked": st["cap"] == "clicked",
            "cap_was_off": st["ncap"] > 0 or st["cap"] != "clicked", "ring_high_mm": round(ring_high_mm(env.spec, n["pos"], n["quat_wxyz"]), 3),
            "ring_home": bool(st["home"]), "ring_places": int(places), "wrist_N": round(float(np.linalg.norm(env.wrist_wrench()[0])), 3)}


def hud(env):
    st = getattr(env, "_lid", None)
    return "" if st is None else f"Measured: nut loosened {st['turn']:.0f} deg · plate {'held' if st['clamp'] else 'free'} · sieve cap {st['cap']}"


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def privileged_observation(env):
    sp = env.spec; L = sp["lid"]; o = {}; r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    for k in PARTS:
        if k == "pea" and not getattr(env, "_lid", {}).get("pea_free"):      # how deep it sits is hidden
            o[k] = {"diameter_m": 2 * PEA_R, "note": "wedged in the vent's hole, out of sight; how deep is not reported"}; continue
        s = env.part_state(k); o[k] = {"pos": r5(s["pos"]), "quat_wxyz": r5(s["quat_wxyz"]), "yaw_deg": round(_yaw(s["quat_wxyz"]), 3)}
    o["pea"]["diameter_m"] = 2 * PEA_R
    o["sieve_cap"].update(diameter_m=2 * CAP_R, inner_diameter_m=2 * CAP_IN, height_m=CAP_T + CAP_SKIRT, lower_edge_below_pos_m=CAP_SKIRT,
                          note="pos = the middle of its top disc's underside; its lower edge is 3 mm above the lid's face when it is on the vent")
    o["clamp_plate"].update(size_m=[PLATE_X[1] - PLATE_X[0], 2 * PLATE_HW, PLATE_T], collar={"outer_diameter_m": 2 * COLLAR_RO, "inner_diameter_m": 2 * COLLAR_RI, "top_above_pos_m": PLATE_T + COLLAR_H},
                            note="pos = the middle of its stud hole, at its underside; local +x points to the lid's axis when it is in place")
    for k in ("worn_ring", "new_ring"):
        o[k].update(outer_diameter_m=2 * R_RO, inner_diameter_m=2 * R_RI, thickness_m=R_T, note="pos = its middle; its notch is at its local +x")
    st = getattr(env, "_lid", None)
    if st is not None:
        q = np.asarray(st["nut"].get_world_pose()[1], float); p = np.asarray(st["nut"].get_world_pose()[0], float)
        o["nut"] = {"pos": r5(p), "hex_yaw_deg": round(_yaw(q), 3), "across_flats_m": NUT_AF, "height_m": NUT_H, "turned_deg": round(st["turn"], 1),
                    "note": "captive in the clamp plate; pos = its underside; hex_yaw = the normal of a flat; turned_deg = against the plate, + = counter-clockwise (loosening)"}
    f = {"lid": {"center_xy": L["center_xy"], "yaw_deg": L["yaw_deg"], "face_z": L["face_z"], "rim_top_z": L["rim_top_z"], "rim_inner_diameter_m": 2 * RIM_R,
                 "groove": {"inner_diameter_m": 2 * G_RI, "outer_diameter_m": 2 * G_RO, "floor_z": L["groove_floor_z"]},
                 "gaps": {"angles_deg": [90.0, 270.0], "outer_radius_m": GAP_RO, "width_m": round(2 * G_RO * math.sin(math.radians(GAP_HALF)), 4), "floor_z": round(L["face_z"] - GAP_D, 5)},
                 "pin": {"angle_deg": 0.0, "radius_m": PIN_AT, "diameter_m": 2 * PIN_R}, "stud_xy": r5(lid_xy(sp, STUD_X, 0.0)), "stud_top_z": round(L["face_z"] + STUD_H, 5),
                 "valve": {"center_xy": r5(lid_xy(sp, VALVE_X, 0.0)), "diameter_m": 2 * VALVE_R, "top_z": round(L["face_z"] + VALVE_H, 5)},
                 "note": "fixed; angles from the lid's local +x (yaw_deg), counter-clockwise"},
         "vent": {"center_xy": r5(lid_xy(sp, VENT_X, 0.0)), "top_z": round(L["face_z"] + BOSS_H, 5), "hole_diameter_m": 2 * VENT_R, "boss_diameter_m": 2 * BOSS_R},
         "drip_tray": dict(sp["drip_tray"]), "bin": dict(sp["bin"]), "new_ring_holder": {"center_xy": sp["holder"]["center_xy"], "top_z": sp["holder"]["top_z"], "table_diameter_m": 2 * HOLD_R},
         "mat": {"center_xy": sp["mat"]["center_xy"], "size_m": list(MAT[:2]), "top_z": sp["mat"]["top_z"]},
         "cork": {"center_xy": [round(sp["mat"]["center_xy"][0] + CORK_X, 5), sp["mat"]["center_xy"][1]], "diameter_m": 2 * CORK_R, "top_z": round(sp["mat"]["top_z"] + CORK_H, 5)},
         "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": o, "fixtures": f}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "further_up_width_x_thickness": [21, 24], "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The kitchen's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added by the
    platform."""
    z = BT + FACE_H
    return {"overview": MAIN_CAM,
            "lid_top": ((0.54, 0.03, z + 0.46), (0.50, 0.03, z), 34.0),                    # from above, into the lid
            "lid_side": ((0.86, 0.26, z + 0.20), (0.50, 0.03, z), 40.0),
            "counter_top": ((0.95, 0.02, BT + 0.75), (0.50, 0.02, BT), 24.0),              # holder, bin and mat
            "under_lid": ((0.90, 0.12, BT + 0.075), (0.52, 0.03, BT + 0.02), 45.0)}        # the drip tray, between the stand's legs
