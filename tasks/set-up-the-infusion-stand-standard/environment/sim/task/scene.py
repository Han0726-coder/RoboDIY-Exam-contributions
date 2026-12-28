"""Scene module of the RoboDIY Exam task set-up-the-infusion-stand.

Make an infusion ready on a ward's trolley (top z = 0.80, robot base on a riser plate at z = 0.812; metres, Z up):
  * a holder with three glass infusion bottles in a row, 6 mm apart, necks upwards (static); on each crimped neck a smooth
    plastic cap disc, 0.6 mm inside the crimp's edge, a slot 2 mm high under its edge; one bottle has a green band;
  * a stand (static): a plate between two side walls, open in front; on it, hung by its two wings, the drip set (one rigid
    piece: a hollow spike of 6 mm, a collar, the wings, the clear drip chamber, a head with the air vent), the spike in its sleeve;
  * under the marked bottle's cap disc the rubber stopper with the marked port, 9 mm across, off the middle at a random angle;
  * the roller clamp (static) with its roller in a track 10 mm wide and 25 mm deep under a mouth of 7 mm; the waste bin.
The tube span is omitted; the compressed wall at occlusion sets the limit of roller travel. Everything a part or a tool can touch is a real PhysX collider; the room around is visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  CapSeal0..2  fixed joints world -> cap disc; the runtime hook switches one off once the pull up from under the disc's edge (contact
               force of what reaches at least 0.8 mm in under it, capped by net upward load, median over 0.1 s) exceeds the hidden force; not while the tool bears
               down on the crimp with more than half of it (a lip too thick for the slot, jammed in by the solver);
  SleeveFit    fixed joint drip set -> sleeve; switched off once the pull down that goes through it, i.e. what the stand's plate
               holds the set up with beyond its weight and any push on the set or its lever (mean over 50 ms), exceeds the hidden
               force while the tool pulls down on the sleeve (net axial force, median over 0.1 s);
  PortGrip_n   the rubber round the spike: made when the spike's tip enters the marked port: a D6 joint world -> drip set, every
               axis free, with velocity-0 drives capped at the hidden force along z (Coulomb friction, as a press fit) and small
               ones across and about it; switched off when the spike is out again;
  VentHinge    the vent's lever on the set's head: a revolute joint, 0 .. 30 deg, with a capped velocity-0 drive as friction;
  VentLatch    fixed joint drip set -> lever; switched off once the push down on the lever (downward net contact force, median over 0.1 s) exceeds
               the hidden force; then the lever turns, and clicks at 25 deg;
  RollerSlide  the roller in its track: a prismatic joint with a capped velocity-0 drive as friction and a travel stop at tube occlusion (both hidden).
"""
import math
from collections import deque

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "set-up-the-infusion-stand"
TITLE = "Infusion set-up: bottle cap, spike, vent and clamp"
GOAL = ("Make the infusion ready: take the cap disc off the green-banded bottle and the sleeve off the drip set's spike, both into the waste "
        "bin, push the spike through the marked port of the bottle's stopper, open the air vent and close the roller clamp.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 310000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · cap seal, sleeve fit, rubber port, vent latch, clamp roller = declared joints (forces hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: resistance, spike length and tube pinch point."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((-0.10, -0.95, 1.62), (0.45, 0.03, 0.90), 23.0)
PIP_OFF = (-0.14, -0.16, 0.12)
PIP_FOCAL = 42.0
PP = ROOT + "/Parts/"
MECH = ROOT + "/Mech"
CAPS3 = ("cap", "other_cap0", "other_cap1")
PARTS = {"cap": PP + "MarkedCap", "other_cap0": PP + "OtherCap0", "other_cap1": PP + "OtherCap1",
         "set": PP + "DripSet", "sleeve": PP + "SpikeSleeve", "vent": PP + "VentLever", "roller": PP + "ClampRoller"}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [MECH + "/"]
SEAL_J = {k: MECH + f"/CapSeal{i}" for i, k in enumerate(CAPS3)}
SLEEVE_J, VENT_J, LATCH_J, ROLLER_J, PORT_J = (MECH + n for n in ("/SleeveFit", "/VentHinge", "/VentLatch", "/RollerSlide", "/PortGrip"))
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

BENCH_X0, BENCH_X1, BENCH_Y0, BENCH_Y1 = -0.34, 1.02, -0.45, 0.80
# ---- a bottle (heights above its bottom); its top = the crimp's and the stopper's level upper face
BOTTLE_PITCH, BODY_R, BODY_H, SHOULDER_H = 0.054, 0.024, 0.100, 0.118
NECK_IN, NECK_R, CRIMP_R, CRIMP_H, TOP_H = 0.0112, 0.0140, 0.0166, 0.010, 0.152     # (the crimp stands 0.6 mm
# proud of the cap disc: what rides up its side does not catch the disc's edge)
RUBBER_R, PORT_R, PORT_OFF = 0.0110, 0.0045, 0.0055      # the stopper's open face; the marked port: radius, off the bottle's axis
HOLDER = (0.070, 0.176, 0.045)
CAP_R, CAP_T, SLOT_H, POST_R, CAP_MASS, CAP_MU = 0.0160, 0.003, 0.002, 0.0125, 0.040, 0.15   # the disc, the slot, what stands
# in it (a real disc weighs 2 g: under a light one the solver let lips thicker than the slot sink in and pop through)
CAP_H, UNDER = SLOT_H + CAP_T, 0.0008         # its height; a pull counts from this far in under its edge
SEAL_N = (30.0, 45.0)                         # the pull up that frees a cap disc (hidden)
# ---- the drip set (its frame: the middle of the wings' underside; the spike points down)
SPIKE_R, SPIKE_TIP_R, SPIKE_TIP_L, SPIKE_L = 0.0030, 0.0010, 0.006, (0.020, 0.026)   # (its length is hidden in the sleeve)
WING, COLLAR_R, COLLAR_H = (0.030, 0.012, 0.003), 0.0070, 0.005    # the collar under the wings lands on the crimp; the spike starts below it
CHAMBER_R, CHAMBER_TOP, HEAD_TOP = 0.0075, 0.060, 0.076     # the head is as wide as the chamber: no ledge to lift the set by
SET_MASS, CHAMBER_MU = 0.120, 0.08
WELL_X, WELL_Y, COVER_Z = (0.000, 0.006), 0.0025, 0.0705   # the vent's recess: along x, half width; the cover over the hinge
HINGE, LEVER_X, LEVER_HY, LEVER_HT, VENT_MAX = (-0.0045, 0.067), (-0.0010, 0.0100), 0.0020, 0.0010, 30.0   # x, z; the lever from the hinge
VENT_MASS, VENT_ARM, VENT_DRAG, VENT_N = 0.008, 0.0075, 0.015, (3.0, 7.0)    # where it is pushed; its friction (N m); the push that unlatches it (hidden)
# ---- the sleeve (its frame: the middle of its upper rim, 0.5 mm under the collar)
SLEEVE_GAP, SLEEVE_IN, SLEEVE_R, SLEEVE_BORE, KNOB_R, SLEEVE_LEN, SLEEVE_MASS = 0.0005, 0.0039, 0.0055, 0.029, 0.0070, 0.034, 0.015
SLEEVE_N = (8.0, 15.0)                        # the pull that frees it (hidden)
PORT_N = (20.0, 35.0)                         # the rubber's grip on the spike (hidden)
# ---- the stand (its frame on the trolley; its open front faces -x)
PLATE_TOP, PLATE_T, PLATE_HX, PLATE_HOLE = 0.090, 0.006, 0.012, 0.0078
WALL_IN, WALL_OUT, WALL_HX, WALL_TOP, STAND_BASE = 0.0135, 0.0175, 0.028, 0.120, (0.090, 0.070, 0.008)
RAIL_Y, RAIL_X, RAIL_H = (0.0066, 0.0090), (0.0085, 0.0120), 0.0025
WING_RAILS = [(*sorted((u * RAIL_X[0], u * RAIL_X[1])), *sorted((v * RAIL_Y[0], v * RAIL_Y[1])), PLATE_TOP, PLATE_TOP + RAIL_H)
              for u, v in ((-1, -1), (-1, 1), (1, -1), (1, 1))]       # each one's box: x0, x1, y0, y1, z0, z1
# ---- the clamp (its frame on the trolley; the roller goes towards +x, to the closed end)
CLAMP_X, CLAMP_HY, CLAMP_FLOOR, CLAMP_TOP, MOUTH_Z = (-0.038, 0.030), 0.012, 0.008, 0.033, 0.027
TRACK_HY, MOUTH_HY, TRACK_END, ROLLER_R, ROLLER_HL, ROLLER_MASS = 0.0050, 0.0035, 0.026, 0.0040, 0.0045, 0.100
ROLLER_N = (8.0, 16.0)                        # the roller's friction (hidden)
BIN = (0.090, 0.090, 0.003, 0.070)            # the bin: outside x, y; floor; height
LIMITS = {"chamber_N": 6.0, "neck_N": 150.0, "vent_open_deg": 25.0, "vent_stop_N": 20.0, "sleeve_squeeze_N": 42.0, "axle_N": 42.0}


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    bx, by, byaw = 0.500 + j(0.010), j(0.008), j(3.0)           # the bottle holder
    lift = float(rng.uniform(0.008, 0.016))                     # the bottles' bottoms above the trolley
    marked = int(rng.integers(0, 3))                            # which bottle has the green band
    port = float(rng.uniform(0.0, 360.0))                       # where its port is, seen from the bottle's axis
    sx, sy, syaw = 0.470 + j(0.008), 0.270 + j(0.010), j(6.0)   # the stand
    cx, cy, cyaw = 0.350 + j(0.008), -0.170 + j(0.008), j(20.0)  # the clamp
    start = float(rng.uniform(0.0, 0.006))                      # the roller's start
    nx, ny = 0.600 + j(0.010), -0.270 + j(0.008)                # the bin
    spike = float(rng.uniform(*SPIKE_L))                        # hidden, as are the forces:
    seal, slv, grip, vent, roll = (float(rng.uniform(*v)) for v in (SEAL_N, SLEEVE_N, PORT_N, VENT_N, ROLLER_N))
    xy = [r5([bx + d[0], by + d[1]]) for d in (_rot(byaw, 0.0, (k - 1) * BOTTLE_PITCH) for k in range(3))]
    top = BT + lift + TOP_H; m = xy[marked]; a = math.radians(port); x0 = -0.012 + start
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + 0.26, 5),
        "bottles": {"center_xy": r5([bx, by]), "yaw_deg": round(byaw, 3), "xy": xy, "bottom_z": round(BT + lift, 5), "top_z": round(top, 5), "marked": marked},
        "cap": {"pull_N": round(seal, 3)},
        "port": {"xy": r5([m[0] + PORT_OFF * math.cos(a), m[1] + PORT_OFF * math.sin(a)]), "dir_deg": round(port, 2), "grip_N": round(grip, 3)},
        "stand": {"center_xy": r5([sx, sy]), "yaw_deg": round(syaw, 3), "plate_top_z": round(BT + PLATE_TOP, 5)},
        "set": {"spike_l": round(spike, 5)}, "sleeve": {"pull_N": round(slv, 3)}, "vent": {"push_N": round(vent, 3)},
        "clamp": {"center_xy": r5([cx, cy]), "yaw_deg": round(cyaw, 3), "roller_x0": round(x0, 5), "travel": round(TRACK_END - ROLLER_R - x0 - rng.uniform(0.004, 0.020), 5), "friction_N": round(roll, 3)},
        "bin": {"center_xy": r5([nx, ny]), "floor_z": round(BT + BIN[2], 5), "rim_z": round(BT + BIN[3], 5)},
        "limits": dict(LIMITS),
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.pull_N (the pull that frees the cap disc)", "sleeve.pull_N (the pull that frees the sleeve)", "set.spike_l (how long the spike in the sleeve is)",
                   "port.grip_N (how hard the stopper's rubber resists the spike)", "vent.push_N (the push that turns the vent's lever)", "clamp.friction_N (how hard the roller moves)", "clamp.travel (where the tube occludes)"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.85], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only ward room round the trolley, out of the arm's reach: vinyl floor, pale walls, wall cabinets, a shelf
    of boxes, a window, an infusion stand, a glove box and a hand-gel bottle."""
    P = "/World/Room"; XW = BENCH_X1 + 0.10
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("WardVinyl", (.58, .66, .68), .5), .001, 3.0)
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("WardWall", (.84, .90, .88), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), A.mat("WardWall2", (.90, .92, .90), .85), .002, 3.0)
    A.box(P + "/WallRail", (XW - 0.01, 0.0, BT + 0.30), (0.02, 3.0, 0.10), A.mat("WallRail", (.35, .60, .62), .5), .004)
    cab = A.mat("WardCabinet", (.94, .95, .95), .4); handle = A.mat("CabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-0.45, 0.10, 0.65)):
        A.box(P + f"/WallCab{i}", (XW - 0.18, yy, 2.05), (0.34, 0.54, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (XW - 0.355, yy + 0.20, 1.80), (0.012, 0.012, 0.12), handle, .002)
    A.box(P + "/Window", (0.2, 1.585, 1.55), (1.2, 0.01, 0.8), A.mat("WindowSky", (.75, .85, .95), .2, 0, emissive=(1.6, 1.8, 2.1)), .002)
    A.prism(P + "/IVPole", (-0.75, 1.25, 1.0), 0.014, 2.0, handle, 16); A.box(P + "/IVArm", (-0.75, 1.25, 1.98), (0.30, 0.012, 0.012), handle, .002)
    A.box(P + "/IVBag", (-0.63, 1.25, 1.80), (0.12, 0.03, 0.20), A.mat("IVBag", (.85, .92, .96), .15), .01)
    A.box(P + "/GloveBox", (0.94, 0.62, BT + 0.045), (0.12, 0.24, 0.09), A.mat("GloveBox", (.20, .45, .75), .6), .003)
    A.box(P + "/GloveSlot", (0.94, 0.62, BT + 0.0902), (0.04, 0.14, 0.0006), A.mat("GloveSlot", (.90, .92, .95), .8), .0001)
    A.prism(P + "/Gel", (0.93, -0.40, BT + 0.08), 0.035, 0.16, A.mat("GelBottle", (.70, .86, .92), .2), 24)
    A.prism(P + "/GelPump", (0.93, -0.40, BT + 0.18), 0.012, 0.04, cab, 16)
    lamp = A.mat("WardLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.4))
    for n, x in (("A", -0.2), ("B", 1.0)):
        A.box(P + "/Lamp" + n, (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    return {"props": []}


def add_bench(A, spec):
    """The trolley: a 40 mm steel top (collider) on a closed cabinet, the robot's riser plate."""
    x0, x1, y0, y1 = BENCH_X0, BENCH_X1, BENCH_Y0, BENCH_Y1; c = ((x0 + x1) / 2, (y0 + y1) / 2)
    A.box(ROOT + "/Bench/Top", (*c, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.mat("TrolleySteel", (.66, .70, .72), .35, .3), .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", (*c, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("trolley", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", (*c, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), A.mat("BenchWhite", (.86, .89, .89), .45), .006)
    A.box(ROOT + "/Bench/Plinth", (*c, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)

# ------------------------------------------------------------------------------------------------- geometry helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism(poly, z0, z1, cx=0.0, cy=0.0):
    return [[cx + x, cy + y, z] for x, y in poly for z in (z0, z1)]


def _box(x0, x1, y0, y1, z0, z1):
    return [[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _solid(A, path, pts, look, pm, offset=0.0003):
    """A convex piece seen as it collides."""
    _hull(A, path + "Col", pts, pm=pm, offset=offset); return _hull(A, path, pts, look)


def _shell(A, path, prof, n, pm=None, look=None, offset=0.0003, cx=0.0, cy=0.0):
    """A ring of sectors of a shell of revolution about (cx, cy): prof = [(r_in, r_out, z), ...] from bottom to top; one
    convex piece per sector and profile step. Collider pieces have their inner chords pushed out to clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        for m in range(len(prof) - 1):
            pts = [[cx + r * math.cos(a), cy + r * math.sin(a), z] for ri, ro, z in (prof[m], prof[m + 1]) for a in (a0, a1)
                   for r in ((ri * c if pm is not None else ri), ro)]
            _hull(A, path + f"{k:02d}_{m}", pts, look=look, pm=pm, offset=offset)


def _part(A, name, pos, yaw, mass, com, inertia, ang_damp=0.5):
    """A workpiece: a rigid body with its mass properties."""
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in pos), yaw, mass); m = UsdPhysics.MassAPI(prim)
    m.CreateCenterOfMassAttr(Gf.Vec3f(*[float(v) for v in com])); m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(ang_damp)
    return prim, PARTS[name]


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))



def _slab_with_hole(A, path, hole, r, edge, z0, z1, n, pm=None, look=None, phase=0.0, offset=0.0003):
    """A slab z0..z1 with a round hole: n sectors from the hole out to the outline edge(angle seen from the hole) (m). The
    colliders' inner chords are pushed out to clear r."""
    c = 1.0 / math.cos(math.pi / n) if pm is not None else 1.0
    for k in range(n):
        aa = [phase + 2 * math.pi * (k + i) / n for i in (0, 1)]
        pts = [[hole[0] + q * math.cos(a), hole[1] + q * math.sin(a), z] for a in aa for q in (r * c, edge(a)) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, look=look, pm=pm, offset=offset)


def _boxes(A, P, items, look, pm):
    for n, b in items:
        c = [(b[i] + b[i + 1]) / 2 for i in (0, 2, 4)]; sz = [b[i + 1] - b[i] for i in (0, 2, 4)]
        A.box(P + "/" + n, c, sz, look, min(.0008, min(sz) / 5)); A.collider_box(P + f"/{n}Col", c, sz, pm, .0003)


# ---------------------------------------------------------------------------------------------------------- the stations
def add_bottles(A, spec):
    """The holder and the three bottles (static) and their cap discs (rigid bodies, their frames on the crimps' tops)."""
    b = spec["bottles"]; P = ROOT + "/Holder"; A.xform(P, (*b["center_xy"], BT), b["yaw_deg"]); X, Y, Z = HOLDER
    _boxes(A, P, [("Block", (-X / 2, X / 2, -Y / 2, Y / 2, 0.0, Z))], A.mat("HolderGrey", (.42, .47, .52), .5, .2), A.pmat("holder", .4, .35))
    glass = A.mat("InfusionGlass", (.62, .78, .84), .10); paper = A.mat("InfusionLabel", (.95, .95, .93), .7); green = A.mat("BandGreen", (.05, .62, .22), .5)
    alu = A.mat("CrimpAlu", (.80, .81, .82), .25, .95); rubber = A.mat("StopperRubber", (.36, .37, .40), .85); mark = A.mat("PortMark", (.96, .96, .92), .6)
    skin = A.mat("PortSkin", (.24, .25, .28), .9); disc = A.mat("CapDisc", (.16, .36, .70), .35); under = A.mat("CapPost", (.70, .74, .80), .5)
    pg = A.pmat("infusion_glass", .3, .25); pr = A.pmat("stopper_top", .5, .45); pc = A.pmat("cap_plastic", CAP_MU, CAP_MU - .02, "min")
    others = iter(CAPS3[1:]); zc = TOP_H - CRIMP_H; port = spec["port"]["xy"]
    for k, (x, y) in enumerate(b["xy"]):
        on = k == b["marked"]; Q = ROOT + "/Bottles/" + ("Marked" if on else f"Other{k}"); A.xform(Q, (x, y, b["bottom_z"]), 0.0)
        body = _prism(_poly(BODY_R, 32), 0.0, BODY_H) + _prism(_poly(NECK_R, 32), SHOULDER_H - 0.001, SHOULDER_H)
        _hull(A, Q + "/BodyCol", _prism(_poly(BODY_R, 32), 0.0, BODY_H), pm=pg); _hull(A, Q + "/Body", body, glass)
        _hull(A, Q + "/ShoulderCol", _prism(_poly(BODY_R, 32), BODY_H - 0.001, BODY_H) + _prism(_poly(NECK_R, 32)[::2], SHOULDER_H - 0.001, SHOULDER_H), pm=pg)
        A.prism(Q + "/Label", (0, 0, 0.066), BODY_R + 0.0002, 0.034, paper, 48)
        if on:
            A.prism(Q + "/Band", (0, 0, 0.091), BODY_R + 0.0004, 0.010, green, 48)
        _shell(A, Q + "/NeckCol", [(NECK_IN, NECK_R, SHOULDER_H - 0.001), (NECK_IN, NECK_R, zc)], 16, pm=pg)
        A.prism(Q + "/Neck", (0, 0, (SHOULDER_H + zc) / 2), NECK_R, zc - SHOULDER_H, glass, 32)
        _shell(A, Q + "/Crimp", [(RUBBER_R, CRIMP_R, zc), (RUBBER_R, CRIMP_R, TOP_H)], 48, look=alu)
        if not on:                                                            # closed for good: one solid top
            _hull(A, Q + "/TopCol", _prism(_poly(CRIMP_R, 32), zc, TOP_H), pm=pr); A.prism(Q + "/Rubber", (0, 0, (zc + TOP_H) / 2), RUBBER_R, CRIMP_H, rubber, 32)
        else:                                                                 # the rubber gives way in the marked port only
            h = (port[0] - x, port[1] - y)
            edge = lambda R: lambda a: (lambda d: -d + math.sqrt(d * d - h[0] ** 2 - h[1] ** 2 + R * R))(math.cos(a) * h[0] + math.sin(a) * h[1])   # noqa: E731
            _slab_with_hole(A, Q + "/TopCol", h, PORT_R, edge(CRIMP_R), zc, TOP_H, 20, pm=pr)
            _slab_with_hole(A, Q + "/Rubber", h, PORT_R, edge(RUBBER_R), zc, TOP_H, 32, look=rubber)
            A.prism(Q + "/PortSkin", (*h, TOP_H - 0.0007), PORT_R, 0.0010, skin, 32)
            _shell(A, Q + "/PortRing", [(PORT_R - 0.0008, PORT_R, TOP_H - 0.0002), (PORT_R - 0.0008, PORT_R, TOP_H + 0.0001)], 32, look=mark, cx=h[0], cy=h[1])
        c = "cap" if on else next(others)
        cp, C = _part(A, c, (x, y, b["top_z"]), 0.0, CAP_MASS, (0, 0, 0.003), (1.3e-5, 1.3e-5, 2e-5))
        PhysxSchema.PhysxRigidBodyAPI(cp).GetSolverPositionIterationCountAttr().Set(128)
        _hull(A, C + "/DiscCol", _prism(_poly(CAP_R, 32), SLOT_H, CAP_H), pm=pc); _hull(A, C + "/PostCol", _prism(_poly(POST_R, 32), 0.0, SLOT_H + 0.0005), pm=pc)
        A.prism(C + "/Disc", (0, 0, SLOT_H + CAP_T / 2), CAP_R, CAP_T, disc, 48); A.prism(C + "/Post", (0, 0, SLOT_H / 2), POST_R, SLOT_H, under, 32)
        A.prism(C + "/Emboss", (0, 0, CAP_H + 0.0001), CAP_R * 0.55, 0.0002, under, 32)


def add_stand(A, spec):
    """The stand (static): a base, two side walls and between them the plate the set hangs on, with two low rails that keep the
    wings straight. The drip set, its vent lever and the sleeve on its spike (rigid bodies)."""
    s = spec["stand"]; P = ROOT + "/Stand"; A.xform(P, (*s["center_xy"], BT), s["yaw_deg"]); X, Y, Z = STAND_BASE
    wht = A.mat("StandWhite", (.90, .92, .93), .4); grey = A.mat("StandPlate", (.55, .62, .68), .4); pm = A.pmat("stand_abs", .4, .35)
    _boxes(A, P, [("Base", (-X / 2, X / 2, -Y / 2, Y / 2, 0.0, Z))] + [(f"Wall{'NP'[g > 0]}", (-WALL_HX, WALL_HX, *sorted((g * WALL_IN, g * WALL_OUT)), Z, WALL_TOP)) for g in (-1, 1)], wht, pm)
    _boxes(A, P, [(f"Rail{i}", b) for i, b in enumerate(WING_RAILS)], grey, pm)
    edge = lambda a: min(PLATE_HX / max(1e-9, abs(math.cos(a))), WALL_IN / max(1e-9, abs(math.sin(a))))   # noqa: E731
    ph = math.atan2(WALL_IN, PLATE_HX) - math.pi / 4
    for kw in ({"pm": pm}, {"look": grey}):
        _slab_with_hole(A, P + ("/PlateCol" if "pm" in kw else "/Plate"), (0.0, 0.0), PLATE_HOLE, edge, PLATE_TOP - PLATE_T, PLATE_TOP, 24, phase=ph, **kw)
    # ---- the drip set
    x, y = s["center_xy"]; yaw = s["yaw_deg"]; z = s["plate_top_z"]; L = spec["set"]["spike_l"]
    _, D = _part(A, "set", (x, y, z), yaw, SET_MASS, (0, 0, 0.022), (6e-5, 6e-5, 1.5e-5), 1.0)
    pw = A.pmat("wing_plastic", .4, .35); pc = A.pmat("wet_smooth", CHAMBER_MU, CHAMBER_MU - .01, "min"); ph_ = A.pmat("spike_plastic", .15, .12, "min")
    clear = A.mat("ChamberClear", (.74, .87, .94), .08); drop = A.mat("DripFluid", (.55, .76, .90), .1); wing = A.mat("WingWhite", (.93, .94, .95), .4)
    head = A.mat("VentHead", (.88, .90, .92), .4); steel = A.mat("SpikeWhite", (.97, .97, .95), .3)
    c = -COLLAR_H; pts = _prism(_poly(SPIKE_R, 16), c - L + SPIKE_TIP_L, c + 0.0005) + [[*p, c - L] for p in _poly(SPIKE_TIP_R, 16)]
    _solid(A, D + "/Spike", pts, steel, ph_); _solid(A, D + "/Collar", _prism(_poly(COLLAR_R, 28), c, 0.0002), wing, pw)
    wx, wy, wz = WING; A.box(D + "/Wing", (0, 0, wz / 2), WING, wing, .0004); A.collider_box(D + "/WingCol", (0, 0, wz / 2), WING, pw, .0003)
    _hull(A, D + "/ChamberCol", _prism(_poly(CHAMBER_R, 28), wz, CHAMBER_TOP), pm=pc)
    A.prism(D + "/Chamber", (0, 0, (wz + CHAMBER_TOP) / 2), CHAMBER_R, CHAMBER_TOP - wz, clear, 40); A.prism(D + "/Fluid", (0, 0, wz + 0.010), CHAMBER_R + 0.0001, 0.014, drop, 40)
    (w0, w1), v, r, z0, z1 = WELL_X, WELL_Y, CHAMBER_R, CHAMBER_TOP, HEAD_TOP      # the head: slices of the same cylinder round the recess
    arc = lambda a, b: [[r * math.cos(t), r * math.sin(t)] for t in np.linspace(a, b, 13)]   # noqa: E731
    t0 = math.asin(v / r); cut = math.sqrt(r * r - v * v)
    for n, poly, zz in (("HeadP", arc(t0, math.pi - t0), z0), ("HeadN", arc(math.pi + t0, 2 * math.pi - t0), z0), ("HeadFront", [[w1, -v], [w1, v]] + arc(-t0, t0), z0),
                        ("HeadCover", [[w0, -v], [w0, v], [-cut, v], [-cut, -v], [-r, 0.0]], COVER_Z)):
        _solid(A, D + "/" + n, _prism(poly, zz, z1), head, pc)
    A.box(D + "/WellFloor", ((w1 - cut) / 2, 0, z0 + 0.0002), (w1 + cut - 0.0004, 2 * v, 0.0004), A.mat("WellDark", (.10, .11, .13), .8), .0001)
    # ---- the vent's lever (its frame on the hinge, pointing along the set's x)
    ox, oy = _rot(yaw, HINGE[0], 0.0)
    _, V = _part(A, "vent", (x + ox, y + oy, z + HINGE[1]), yaw, VENT_MASS, (0, 0, 0), (1e-6, 1e-6, 1e-6), 1.0)     # balanced: it does not creep
    _boxes(A, V, [("Lever", (*LEVER_X, -LEVER_HY, LEVER_HY, -LEVER_HT, LEVER_HT))], A.mat("LeverRed", (.86, .12, .10), .4), A.pmat("lever", .2, .15))
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(V)).CreateFilteredPairsRel().SetTargets([Sdf.Path(D)])     # the hinge guides it
    # ---- the sleeve: a tube of twelve sectors, closed below by a thicker knob
    _, T = _part(A, "sleeve", (x, y, z - COLLAR_H - SLEEVE_GAP), yaw, SLEEVE_MASS, (0, 0, -0.018), (3e-6, 3e-6, 2e-6), 1.0)
    ps = A.pmat("sleeve_plastic", .4, .35); blue = A.mat("SleeveBlue", (.20, .50, .85), .45); tube = [(SLEEVE_IN, SLEEVE_R, -SLEEVE_BORE), (SLEEVE_IN, SLEEVE_R, 0.0)]
    _shell(A, T + "/TubeCol", tube, 12, pm=ps); _shell(A, T + "/Tube", tube, 32, look=blue)
    _hull(A, T + "/KnobCol", _prism(_poly(KNOB_R, 24), -SLEEVE_LEN, -SLEEVE_BORE), pm=ps); A.prism(T + "/Knob", (0, 0, -(SLEEVE_LEN + SLEEVE_BORE) / 2), KNOB_R, SLEEVE_LEN - SLEEVE_BORE, blue, 32)


def add_clamp(A, spec):
    """The roller clamp's body (static): a base, two walls that stand closer together at the mouth, the closed end (red mark);
    its roller. The waste bin (static)."""
    c = spec["clamp"]; P = ROOT + "/Clamp"; A.xform(P, (*c["center_xy"], BT), c["yaw_deg"]); (x0, x1), H, f, t, m = CLAMP_X, CLAMP_HY, CLAMP_FLOOR, CLAMP_TOP, MOUTH_Z
    blue = A.mat("ClampBlue", (.30, .52, .78), .4); pm = A.pmat("clamp_abs", .3, .25)
    _boxes(A, P, [("Base", (x0, x1, -H, H, 0.0, f)), ("End", (TRACK_END, x1, -H, H, f, t))]
           + [(f"Wall{'NP'[g > 0]}", (x0, TRACK_END, *sorted((g * TRACK_HY, g * H)), f, m)) for g in (-1, 1)]
           + [(f"Mouth{'NP'[g > 0]}", (x0, TRACK_END, *sorted((g * MOUTH_HY, g * H)), m, t)) for g in (-1, 1)], blue, pm)
    A.box(P + "/ClosedMark", ((TRACK_END + x1) / 2, 0, t + 0.0001), (x1 - TRACK_END - 0.001, 2 * H - 0.004, 0.0002), A.mat("ClosedRed", (.82, .08, .06), .5), .00005)
    ox, oy = _rot(c["yaw_deg"], c["roller_x0"], 0.0)
    _, R = _part(A, "roller", (c["center_xy"][0] + ox, c["center_xy"][1] + oy, BT + f + ROLLER_R), c["yaw_deg"], ROLLER_MASS, (0, 0, 0), (2e-6, 2e-6, 2e-6))
    ring = [[r * math.cos(2 * math.pi * k / 20), y, r * math.sin(2 * math.pi * k / 20)] for k in range(20) for r in (ROLLER_R,) for y in (-ROLLER_HL, ROLLER_HL)]
    _solid(A, R + "/Wheel", ring, A.mat("RollerWhite", (.95, .95, .93), .4), A.pmat("roller", .3, .25))
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(R)).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])     # the slide guides it
    x, y = spec["bin"]["center_xy"]; Bx, By, Bf, Bh = BIN; Q = ROOT + "/Bin"; A.xform(Q, (x, y, BT), 0.0); t = 0.003
    _boxes(A, Q, [("Floor", (-Bx / 2, Bx / 2, -By / 2, By / 2, 0, Bf)), ("N", (-Bx / 2, Bx / 2, By / 2 - t, By / 2, Bf, Bh)), ("S", (-Bx / 2, Bx / 2, -By / 2, -By / 2 + t, Bf, Bh)),
                  ("E", (Bx / 2 - t, Bx / 2, -By / 2 + t, By / 2 - t, Bf, Bh)), ("W", (-Bx / 2, -Bx / 2 + t, -By / 2 + t, By / 2 - t, Bf, Bh))], A.mat("WasteYellow", (.95, .78, .08), .45), A.pmat("bin", .6, .5))


# Visual fracture witnesses on the loaded parts, hidden until the material fails.
FRACTURES = {"vent_hinge": ("vent", [(0.0008, -0.0019, LEVER_HT), (0.0014, 0, LEVER_HT), (0.0008, 0.0019, LEVER_HT)]),
             "sleeve_wall": ("sleeve", [(0, -SLEEVE_R, -0.008), (0.0008, -SLEEVE_R, -0.016), (0, -SLEEVE_R, -0.025)]),
             "roller_axle": ("roller", [(-0.002, 0, 0.0036), (0, 0.0008, 0.004), (0.002, 0, 0.0036)])}


def add_fractures(A):
    dark = A.mat("SplitPlastic", (.09, .035, .025), .9)
    for part, pts in FRACTURES.values():
        path = PARTS[part] + "/Fracture"
        A.xform(path, (0, 0, 0), 0)
        for j, (a, b) in enumerate(zip(pts, pts[1:])):
            corners = [[x + dx, y + dy, z + dz] for x, y, z in (a, b)
                       for dx in (-.00025, .00025) for dy in (-.00025, .00025) for dz in (0, .0002)]
            _hull(A, path + "/Line" + str(j), corners, look=dark)
        UsdGeom.Imageable(A.stage.GetPrimAtPath(path)).MakeInvisible()


def build_scene(A, spec, backdrop=True):
    if backdrop:
        add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("WardVinyl", (.58, .66, .68), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_bench(A, spec)
    info = {"station": S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)}
    for f in (add_bottles, add_stand, add_clamp):
        f(A, spec)
    add_fractures(A)
    return info


# -------------------------------------------------------------------------------------------------- declared mechanisms
def _joint(stage, kind, path, body1, pos0, rot0, body0=None, pos1=(0.0, 0.0, 0.0)):
    """A joint body0 (or the world) -> body1 (part names) with the given frames."""
    k = kind.Define(stage, path)
    if body0:
        k.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[body0])])
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[body1])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos0))); k.CreateLocalRot0Attr(rot0)
    k.CreateLocalPos1Attr(Gf.Vec3f(*map(float, pos1))); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim()); k.CreateCollisionEnabledAttr(True); k.CreateJointEnabledAttr(True)
    return k


def _friction(joint, axis, damping, cap):
    """Coulomb friction as a velocity-0 drive with a capped force (N, N m)."""
    d = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), axis)
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(float(damping)); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(cap))


def post_build(H, spec):
    """The joints the scene starts with (see the module's docstring)."""
    st = H["stage"]; one = Gf.Quatf(1.0, 0.0, 0.0, 0.0); b = spec["bottles"]; others = iter(CAPS3[1:])
    for k, (x, y) in enumerate(b["xy"]):
        c = "cap" if k == b["marked"] else next(others)
        _joint(st, UsdPhysics.FixedJoint, SEAL_J[c], c, (x, y, b["top_z"]), one)
    _joint(st, UsdPhysics.FixedJoint, SLEEVE_J, "sleeve", (0, 0, -COLLAR_H - SLEEVE_GAP), one, "set")
    v = _joint(st, UsdPhysics.RevoluteJoint, VENT_J, "vent", (HINGE[0], 0, HINGE[1]), one, "set")
    v.CreateAxisAttr("Y"); v.CreateLowerLimitAttr(0.0); v.CreateUpperLimitAttr(VENT_MAX); _friction(v, "angular", 0.5, VENT_DRAG)
    _joint(st, UsdPhysics.FixedJoint, LATCH_J, "vent", (HINGE[0], 0, HINGE[1]), one, "set")
    c = spec["clamp"]; ox, oy = _rot(c["yaw_deg"], c["roller_x0"], 0.0)
    r = _joint(st, UsdPhysics.PrismaticJoint, ROLLER_J, "roller", (c["center_xy"][0] + ox, c["center_xy"][1] + oy, BT + CLAMP_FLOOR + ROLLER_R), _q(c["yaw_deg"]))
    r.CreateAxisAttr("X"); r.CreateLowerLimitAttr(0.0); r.CreateUpperLimitAttr(float(c["travel"])); _friction(r, "linear", 1.0e4, c["friction_N"])
    return {"joints": [*SEAL_J.values(), SLEEVE_J, VENT_J, LATCH_J, ROLLER_J]}


def add_lights(A, spec):
    rects = [("WardA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1500., 5000.), ("WardB", (1.0, 0.3, 2.9), (1.2, 0.3), 1300., 5000.),
             ("KeyFront", (1.4, -1.0, 2.0), (1.0, 0.8), 600., 5400.), ("WindowFill", (0.2, 1.5, 1.6), (0.8, 0.6), 320., 6500.)]
    return S.add_rect_lights(A, rects, (0.42, 0.08, 0.9), dome=(HDRI, 400., 60.0))


# ------------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/Bottles/Marked/", "bottle"), ("/Bottles/Other", "other bottle"), ("/Holder/", "holder"), ("/Stand/", "stand"), ("/Clamp/", "clamp"), ("/Bin/", "bin"), ("/Bench/", "trolley"))
WINDOW = 12                                   # retained at 240 Hz for the original 50 ms fit measurements


def name_of(p):
    return next((n for key, n in STATIC if key in p), None)


def _robot(n):
    return n.startswith(("tool:", "robot:"))


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _state(env):
    st = getattr(env, "_it", None)
    if st is None:
        st = env._it = {"latched": {"cap_freed": False, "sleeve_freed": False, "vent_clicked": False}, "force": {}, "windows": {}, "broken": {}, "pose": (None, None, None), "port": None, "ports": 0, "changes": []}
    return st


def _push(env, key, newtons):
    """Add a force to this step's sum under `key`: (step, sum) pairs, at most WINDOW of them."""
    k = env.world.current_time_step_index; dq = _state(env)["force"].setdefault(key, deque(maxlen=WINDOW))
    if dq and dq[-1][0] == k:
        dq[-1][1] += newtons
    else:
        dq.append([k, newtons])


def _mean(env, key, steps=WINDOW):
    """The mean of a force over the last `steps` steps (a step without contact counts as zero)."""
    k = env.world.current_time_step_index
    return sum(v for i, v in _state(env)["force"].get(key, ()) if i > k - steps) / steps


def _reach(pts):
    """How near a contact patch comes to the axis (0, 0) (m): its points and the lines between them, for the solver reports only the
    corners of a patch, and those of a wide lip lie on the disc's edge however deep the lip reaches in."""
    best = min(math.hypot(x, y) for x, y in pts)
    for i, (ax, ay) in enumerate(pts):
        for bx, by in pts[:i]:
            dx, dy = bx - ax, by - ay; q = dx * dx + dy * dy
            if q > 0.0:
                t = min(1.0, max(0.0, -(ax * dx + ay * dy) / q)); best = min(best, math.hypot(ax + t * dx, ay + t * dy))
    return best


def on_contact_wants(n0, n1):
    return "set" in (n0, n1) or (n0 in (*CAPS3, "sleeve") and _robot(n1)) or (n1 == "vent" and _robot(n0)) or (n0 in ("bottle", "other bottle") and _robot(n1))


def on_contact(env, n0, n1, points, friction=()):
    """Every step: the pull up under each cap disc; the push down on the vent's lever; the vertical forces between the set and the stand's plate and between the set and
    the tool; what touches the clear chamber and the bare spike, told apart by the height on the set. Side loads on the walls of the
    vent's recess are kept apart: the lever at its stop is a slope that pushes the tool against them."""
    if n0 in CAPS3:
        c = env.part_state(n0)["pos"]; low = [((p[0] - c[0], p[1] - c[1]), abs(i[2])) for p, i in points if p[2] < c[2] + SLOT_H + CAP_T / 2]
        if low and _reach([q for q, _ in low]) < CAP_R - UNDER:                # it reaches in under the edge (loaded there or not)
            _push(env, n0, sum(f for _, f in low) * 240.0)
        return
    if n0 == "sleeve" and _robot(n1):
        # The platform gives both fingers one contact name. Split the tube into
        # the two jaw-facing halves and sum the transverse vectors on each.
        st = _state(env)
        tick = env.world.current_time_step_index
        if st.get("sleeve_step") != tick:
            pose = env.part_state("sleeve")
            st["sleeve_frame"] = (np.array(pose["pos"]), _R(pose["quat_wxyz"])[:, 2],
                                  _R(env.hand_pose()[1])[:, 1])
            st["sleeve_step"] = tick
        origin, axis, jaw = st["sleeve_frame"]
        for pt, impulse in points:
            delta = np.asarray(pt) - origin
            radial = delta - axis * (delta @ axis)
            side = "left" if radial @ jaw > 0 else "right"
            load = np.asarray(impulse) - axis * (axis @ impulse)
            # Raw impulse is on collider zero, whose order varies by shape pair.
            if load @ radial > 0:
                load = -load
            for j in range(3):
                _push(env, side + str(j), 240.0 * load[j])
        return
    if "set" not in (n0, n1) and n0 in ("bottle", "other bottle"):
        _push(env, "crimp", sum(abs(i[2]) for _, i in points) * 240.0)
        return
    if "vent" in (n0, n1):
        if "set" not in (n0, n1):
            _push(env, "vent", sum(abs(i[2]) for _, i in points) * 240.0)
        return
    st = _state(env); k = env.world.current_time_step_index; other = n1 if n0 == "set" else n0
    if st["pose"][0] != k:
        s = env.part_state("set"); st["pose"] = (k, np.asarray(s["pos"], float), _R(s["quat_wxyz"]))
    _, o, R = st["pose"]; up = R[:, 2]
    if other == "stand":
        _push(env, "hold", sum(abs(i[2]) for _, i in points) * 240.0)
    if _robot(other):
        _push(env, "push", sum(abs(i[2]) for _, i in points) * 240.0)
    zones = {}
    for p, i in points:
        d = (p[0] - o[0], p[1] - o[1], p[2] - o[2]); x, y, h = (d[0] * R[0, a] + d[1] * R[1, a] + d[2] * R[2, a] for a in range(3)); f = math.sqrt(i[0] ** 2 + i[1] ** 2 + i[2] ** 2) * 240.0
        if _robot(other) and h > WING[2] + 0.0012:
            side = abs(i[0] * up[0] + i[1] * up[1] + i[2] * up[2]) * 240.0 < 0.5 * f
            zone = "recess" if side and WELL_X[0] - 0.0003 < x < WELL_X[1] + 0.0003 and abs(y) < WELL_Y + 0.0003 else "chamber"
        elif h < -COLLAR_H - 0.0012 and other not in ("bottle", "sleeve"):
            zone = "spike"
        else:
            continue
        zones.setdefault(zone, np.zeros(3))[:] += i
    for zone, impulse in zones.items():
        _push(env, zone, float(np.linalg.norm(impulse)) * 240.0)


def _switch_off(env, path, why, **kw):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(False)
    _state(env)["changes"].append({"joint": path, "change": "disabled: " + why, "t": round(float(env.world.current_time), 4)})


def geometry(env):
    """Where every part is, relative to where it belongs (m, deg)."""
    sp = env.spec; pose = {k: (np.asarray(s["pos"], float), _R(s["quat_wxyz"])) for k, s in ((k, env.part_state(k)) for k in PARTS)}
    top = sp["bottles"]["top_z"]; n = sp["bin"]; q = np.array(sp["port"]["xy"]); g = {}
    in_bin = lambda m: (float(m[0] - n["center_xy"][0]), float(m[1] - n["center_xy"][1]), float(m[2] - n["floor_z"]))   # noqa: E731
    lift = {k: float(np.linalg.norm(pose[k][0] - np.array([*xy, top]))) for k, xy in _cap_places(sp)}
    p, R = pose["cap"]; g["cap"] = {"moved": lift["cap"], "bin": in_bin(p + R[:, 2] * CAP_H / 2), "tilt": _tilt(R)}
    g["others"] = max(lift["other_cap0"], lift["other_cap1"])
    ps, Rs = pose["set"]; tip, low = ps - Rs[:, 2] * (COLLAR_H + sp["set"]["spike_l"]), ps - Rs[:, 2] * COLLAR_H
    g["set"] = {"tilt": _tilt(Rs), "tip": tip, "tip_off": float(np.linalg.norm(tip[:2] - q)), "off": float(np.linalg.norm(low[:2] - q)), "up": float(low[2] - top), "x": Rs[:, 0]}
    p, R = pose["sleeve"]; d = Rs.T @ (p - ps)
    g["sleeve"] = {"down": float(-d[2] - COLLAR_H - SLEEVE_GAP), "off_spike": bool(-d[2] > COLLAR_H + sp["set"]["spike_l"] or math.hypot(d[0], d[1]) > 0.012), "bin": in_bin(p - R[:, 2] * SLEEVE_LEN / 2)}
    lever = Rs.T @ pose["vent"][1][:, 0]; g["vent"] = {"deg": math.degrees(math.atan2(-lever[2], lever[0]))}
    c = sp["clamp"]; a = math.radians(c["yaw_deg"]); x = float((pose["roller"][0][:2] - np.array(c["center_xy"])) @ np.array([math.cos(a), math.sin(a)]))
    g["roller"] = {"left": TRACK_END - ROLLER_R - x}
    return g


def _cap_places(sp):
    b = sp["bottles"]; others = iter(CAPS3[1:])
    return [("cap" if k == b["marked"] else next(others), xy) for k, xy in enumerate(b["xy"])]


def _tool_force(env, part):
    """Signed 1/30 s mean robot contact on a part, in world coordinates."""
    force = np.zeros(3)
    for key, contact in env.contact_tick.items():
        a, b = key.split("|")
        if a == part and _robot(b):
            force += np.asarray(contact["net"]) / 8
        elif b == part and _robot(a):
            force -= np.asarray(contact["net"]) / 8
    return force


def _median3(env, name, value):
    window = _state(env)["windows"].setdefault(name, deque([0.0, 0.0], maxlen=3))
    window.append(float(value))
    return sorted(window)[1]


def _damage(env, part, reading, limit):
    st = _state(env)
    median = _median3(env, part, reading)
    if median > limit and part not in st["broken"]:
        st["broken"][part] = round(float(env.world.current_time), 4)
        path = PARTS[FRACTURES[part][0]] + "/Fracture"
        UsdGeom.Imageable(env.stage.GetPrimAtPath(path)).MakeVisible()
        # A split sleeve can still be handled. A fractured pivot no longer
        # guides its part; the surrounding housing now carries it by contact.
        if part in ("vent_hinge", "roller_axle"):
            body = "vent" if part == "vent_hinge" else "roller"
            joint = VENT_J if body == "vent" else ROLLER_J
            _switch_off(env, joint, "fractured pivot")
            prim = env.stage.GetPrimAtPath(PARTS[body])
            UsdPhysics.FilteredPairsAPI(prim).GetFilteredPairsRel().SetTargets([])
        env.event(part + "_broken", median_N=round(median, 4), label="Permanent damage: " + part)


def _mechanisms(env, g):
    """What changes in the declared mechanisms, 30 times a second."""
    st = _state(env); L = st["latched"]; sp = env.spec
    for k in CAPS3:
        seal = sp["cap"]["pull_N"]
        under = _mean(env, k, 8)
        pull = min(under, max(0.0, _tool_force(env, k)[2]))
        if (not L.get(k + "_free") and _median3(env, k + "_pull", pull) > seal
                and pull > seal and _mean(env, "crimp") < 0.5 * pull):
            L[k + "_free"] = True; _switch_off(env, SEAL_J[k], "pulled up harder than the seal holds")
            env.event("cap_freed", part=k, pull_N=round(pull, 2), label="declared: the cap disc's seal let go")
    L["cap_freed"] = bool(L.get("cap_free"))
    pull = _mean(env, "hold") - _mean(env, "push") - _mean(env, "vent") - 9.81 * (SET_MASS + SLEEVE_MASS + VENT_MASS)
    pull = min(pull, -_tool_force(env, "sleeve")[2])
    st["sleeve_squeeze_N"] = sum(math.hypot(*(_mean(env, side + str(j), 8) for j in range(3)))
                                 for side in ("left", "right"))
    _damage(env, "sleeve_wall", st["sleeve_squeeze_N"], LIMITS["sleeve_squeeze_N"])
    if _median3(env, "sleeve_pull", pull) > sp["sleeve"]["pull_N"] and pull > sp["sleeve"]["pull_N"] and not L["sleeve_freed"]:
        L["sleeve_freed"] = True; _switch_off(env, SLEEVE_J, "pulled down harder than it fits")
        env.event("sleeve_freed", pull_N=round(pull, 2), label="declared: the sleeve came loose on the spike")
    s = g["set"]; below = sp["bottles"]["top_z"] - float(s["tip"][2])
    if st["port"] is None and 0.0003 < below < 0.03 and s["tip_off"] < PORT_R and s["tilt"] < 10.0 and L["cap_freed"]:
        path = f"{PORT_J}_{st['ports']}"; st["ports"] += 1; q = env.part_state("set")
        k = _joint(env.stage, UsdPhysics.Joint, path, "set", q["pos"], Gf.Quatf(*map(float, q["quat_wxyz"])))
        for axis, damp, cap in (("transZ", 1.0e5, sp["port"]["grip_N"]), ("transX", 1.0e4, 5.0), ("transY", 1.0e4, 5.0), ("rotX", 1.0e2, 0.15), ("rotY", 1.0e2, 0.15), ("rotZ", 1.0e2, 0.15)):
            _friction(k, axis, damp, cap)
        st["port"] = path; st["changes"].append({"joint": path, "change": "created: the spike enters the port", "t": round(float(env.world.current_time), 4)})
        env.event("spike_in_port", off_mm=round(1000 * s["tip_off"], 2), label="declared: the rubber grips the spike")
    elif st["port"] and below < -0.0005:
        _switch_off(env, st["port"], "the spike is out of the port"); st["port"] = None; env.event("spike_out_of_port")
    clamp = sp["clamp"]
    roller_limit = TRACK_END - ROLLER_R - clamp["roller_x0"] - clamp["travel"]
    st["to_pinch_mm"] = (g["roller"]["left"] - roller_limit) * 1000
    direction = _rot(clamp["yaw_deg"], 1.0, 0.0)
    at_stop = st["to_pinch_mm"] <= 0.25
    st["axle_N"] = max(0.0, float(_tool_force(env, "roller")[:2] @ direction)) if at_stop else 0.0
    _damage(env, "roller_axle", st["axle_N"], LIMITS["axle_N"])
    lever_load = max(0.0, -_tool_force(env, "vent")[2])
    push = min(_mean(env, "vent"), lever_load)
    st["vent_stop_N"] = lever_load if g["vent"]["deg"] >= 28.0 else 0.0
    _damage(env, "vent_hinge", st["vent_stop_N"], LIMITS["vent_stop_N"])
    if (not L.get("vent_free") and _median3(env, "vent_press", push) > sp["vent"]["push_N"]
            and push > sp["vent"]["push_N"]):
        L["vent_free"] = True; _switch_off(env, LATCH_J, "pushed harder than the latch holds")
        env.event("vent_unlatched", push_N=round(push, 2), label="declared: the vent's lever let go")
    if not L["vent_clicked"] and g["vent"]["deg"] >= LIMITS["vent_open_deg"]:
        L["vent_clicked"] = True; env.event("vent_clicked", deg=round(g["vent"]["deg"], 1), label="the air vent clicks open")


def extra_state(env):
    """30 Hz, for verify.py (mm, deg, N). Latched: cap_freed, sleeve_freed, vent_clicked. chamber_N: all contacts of the robot and its
    tool with the clear chamber and its head (side loads in the vent's recess: only what exceeds the push on the lever); spike_N: contacts
    of the bare spike with anything but the bottle; neck_N: the load on the marked bottle: contacts of the set and the robot with it (the
    1/30 s net forces), and the rubber's grip whenever the tool presses on the set in the port; wrist_N: the net force the wrist sensor reads
    (the others: means over 1/30 s). The rest is where each part is now."""
    g = geometry(env); _mechanisms(env, g); st = _state(env); mm = lambda v: round(1000 * v, 2)   # noqa: E731
    tick = env.contact_tick
    neck = sum(float(np.linalg.norm(v["net"])) / 8 for k, v in tick.items() if "bottle" in k.split("|") and any(p == "set" or _robot(p) for p in k.split("|")))
    if st["port"] and _mean(env, "push", 8) > 0.5:
        neck += env.spec["port"]["grip_N"]
    s, c, sl = g["set"], g["cap"], g["sleeve"]
    return {"broken": dict(st["broken"]), **{k: round(st[k], 5) for k in ("vent_stop_N", "sleeve_squeeze_N", "axle_N", "to_pinch_mm")}, **{k: st["latched"][k] for k in ("cap_freed", "sleeve_freed", "vent_clicked")}, "in_port": bool(st["port"]),
            "chamber_N": round(_mean(env, "chamber", 8) + max(0.0, _mean(env, "recess", 8) - _mean(env, "vent", 8)), 3), "spike_N": round(_mean(env, "spike", 8), 3), "neck_N": round(neck, 2),
            "wrist_N": round(float(np.linalg.norm(env.wrist_wrench()[0])), 3),
            "cap_pull_N": round(_mean(env, "cap"), 2), "cap_moved_mm": mm(c["moved"]), "cap_bin_dx_mm": mm(c["bin"][0]), "cap_bin_dy_mm": mm(c["bin"][1]), "cap_bin_up_mm": mm(c["bin"][2]),
            "other_caps_moved_mm": mm(g["others"]), "sleeve_down_mm": mm(sl["down"]), "sleeve_off": sl["off_spike"],
            "sleeve_bin_dx_mm": mm(sl["bin"][0]), "sleeve_bin_dy_mm": mm(sl["bin"][1]), "sleeve_bin_up_mm": mm(sl["bin"][2]),
            "collar_up_mm": mm(s["up"]), "set_off_port_mm": mm(s["off"]), "set_tilt_deg": round(s["tilt"], 2), "vent_deg": round(g["vent"]["deg"], 2), "roller_left_mm": mm(g["roller"]["left"])}


def hud(env):
    try:
        g = geometry(env)
        return f"Measured: collar {1000 * g['set']['up']:+.1f} mm over the crimp · vent {g['vent']['deg']:.0f} deg · roller {1000 * g['roller']['left']:.0f} mm from the red end"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); N = lambda v, n=5: np.round(np.asarray(v, float), n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": N(s["pos"]), "quat_wxyz": N(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    s = env.part_state("set"); o, R = np.asarray(s["pos"], float), _R(s["quat_wxyz"]); L = _state(env)["latched"]
    objs = {
        "cap": {**pose("cap"), "r_m": CAP_R, "height_m": CAP_H, "slot_m": [0.0, SLOT_H], "slot_depth_m": round(CAP_R - POST_R, 5), "mass_kg": CAP_MASS, "moved_m": round(g["cap"]["moved"], 5),
                "note": "the green-banded bottle's cap disc; pos = the middle of its underside, on the crimp; its edge overhangs a slot slot_m above pos; smooth (mu 0.15); how hard it holds is not reported"},
        **{k: pose(k) for k in CAPS3[1:]},
        "set": {**pose("set"), "wings_dir_xy": N(R[:2, 0], 4), "wings_m": list(WING), "collar_r_m": COLLAR_R, "collar_height_m": COLLAR_H, "chamber_r_m": CHAMBER_R, "top_above_wings_m": round(HEAD_TOP - WING[2], 5), "mass_kg": SET_MASS,
                "tilt_deg": round(g["set"]["tilt"], 2), "collar_above_crimp_m": round(g["set"]["up"], 5), "off_port_m": round(g["set"]["off"], 5),
                "note": "pos = the middle of the wings' underside, on the spike's axis; the wings reach 15 mm either way along wings_dir_xy; the collar under them lands on the crimp; how long the spike in its sleeve is, is not reported"},
        "sleeve": {**pose("sleeve"), "r_m": SLEEVE_R, "length_m": SLEEVE_LEN, "knob_r_m": KNOB_R, "knob_top_below_rim_m": SLEEVE_BORE, "pulled_down_m": round(g["sleeve"]["down"], 5), "loose": bool(L["sleeve_freed"]),
                   "note": "pos = the middle of its upper rim; it hangs down from there; how hard it holds is not reported"},
        "vent": {"open_deg": round(g["vent"]["deg"], 2), "clicked": L["vent_clicked"], "push_point_xyz": N(o + R @ np.array([HINGE[0] + VENT_ARM, 0.0, HINGE[1] + LEVER_HT])),
                 "recess_top_xyz": N(o + R @ np.array([HINGE[0] + VENT_ARM, 0.0, HEAD_TOP])), "recess_m": [WELL_X[1] - WELL_X[0], 2 * WELL_Y],
                 "note": "the lever lies in the recess of the head; push_point_xyz = its upper side near its end while closed; pushed down it turns 30 deg to its stop and clicks at 25"},
        "roller": {**pose("roller"), "r_m": ROLLER_R, "left_to_red_end_m": round(g["roller"]["left"], 5), "note": "pos = its axis; feel the tube bottom out before the red end"}}
    b, c, t = sp["bottles"], sp["clamp"], sp["stand"]
    fx = {"bottles": {k: b[k] for k in ("center_xy", "yaw_deg", "xy", "top_z", "marked")} | {"crimp_r_m": CRIMP_R, "body_r_m": BODY_R, "note": "marked = the index in xy of the bottle with the green band; top_z = the upper face of crimp and stopper"},
          "port": {"center_xy": sp["port"]["xy"], "z": b["top_z"], "r_m": PORT_R, "note": "the marked port of the green-banded bottle's stopper, under the cap disc; how hard the rubber grips is not reported"},
          "stand": {**t, "wall_inner_half_m": WALL_IN, "wall_half_length_m": WALL_HX, "wall_top_z": round(BT + WALL_TOP, 5), "base_top_z": round(BT + STAND_BASE[2], 5), "note": "open in front, towards minus its x"},
          "wing_rails": {"boxes_m": [{"x": N(b[:2]), "y": N(b[2:4]), "z": N(b[4:])} for b in WING_RAILS],
                         "note": "four small fixed rails on the stand's plate, beside the sides of the drip set's wings; each one's box in the stand's frame: origin at the stand's center_xy on the worktop, x and y turned by its yaw_deg"},
          "clamp": {"center_xy": c["center_xy"], "yaw_deg": c["yaw_deg"], "top_z": round(BT + CLAMP_TOP, 5), "track_floor_z": round(BT + CLAMP_FLOOR, 5), "mouth_width_m": 2 * MOUTH_HY, "track_width_m": 2 * TRACK_HY,
                    "track_x_m": [CLAMP_X[0], TRACK_END], "note": "the track runs along its x; the red end is at +x; the tube occludes before it"},
          "waste_bin": {**sp["bin"], "outside_m": [BIN[0], BIN[1]]},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "No pose writes to parts."}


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


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The ward's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added by
    the platform."""
    return {
        "overview": MAIN_CAM,
        "bottles_top": ((0.42, 0.00, BT + 0.50), (0.50, 0.00, BT + 0.16), 48.0),       # onto the caps, later the stopper's port
        "bottles_side": ((0.20, -0.06, BT + 0.22), (0.50, 0.00, BT + 0.15), 38.0),     # the slot under the cap discs, the vent
        "stand_front": ((0.18, 0.22, BT + 0.14), (0.47, 0.27, BT + 0.08), 36.0),       # the sleeve below the wings
        "stand_top": ((0.42, 0.24, BT + 0.52), (0.47, 0.27, BT + 0.12), 70.0),
        "clamp_top": ((0.33, -0.19, BT + 0.38), (0.35, -0.17, BT + 0.02), 75.0),       # down into the track
        "bin": ((0.78, -0.42, BT + 0.38), (0.60, -0.27, BT + 0.02), 28.0),
    }
