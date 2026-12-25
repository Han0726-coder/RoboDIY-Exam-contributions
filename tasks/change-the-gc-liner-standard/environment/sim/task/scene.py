"""Scene module of the RoboDIY Exam task change-the-gc-liner.

Change the glass liner and the septum in the inlet of a gas chromatograph.

An analysis laboratory. The instrument is let into the bench: its steel deck plate is 10 mm above the bench top. In the deck
a round well opens upwards. From the top (mm below the deck's face): the septum nut (hexagonal, 25 mm across flats, on a
round flange, 20-30), under it the septum in a seat in the collar of the ring nut (24.5-27.5), the ring nut (its body 30-40,
two blind slots in its top face), and under the ring nut the glass liner (6.5 mm outside, 75 mm long) in a bore 7.1 mm
wide. The old liner was never pushed home: about 8 mm of it stand out of the bore, inside the hollow ring nut. A liner that
is home ends 3-5 mm below the bore's mouth, on its seal (how deep exactly is hidden). Beside the well: a rack with the new
liner (blue band) between two others, a beaker for broken glass, a waste bin, a dish with the new septum, a mat.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a part can
touch is a real PhysX collider; the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * threads of the septum nut and the ring nut: for each a spindle, the link of a fixed-base articulation without colliders,
    on a revolute joint with a Coulomb friction torque (saturated velocity-0 drive: the hidden break torque for the first
    10 deg, 40 % of it after) and a one-sided stop at the seat; right-hand threads. The nut, a free body, is held to its
    spindle by a fixed joint while it is on the thread: switched off once it has turned 540 deg open, made anew when the nut
    has been lifted off and stands straight on its seat again. The axial travel on the thread is not modelled;
  * the old septum's seat: a fixed joint world -> septum, switched off once the robot pulls it up with the
    hidden force (mean over 1/30 s);
  * the seal ring in the bore: a D6 joint world -> liner, all axes free, with a velocity-0 drive along the bore capped at the
    hidden force; it exists only while a liner's end is within 15 mm of the bottom seal, for either liner, either way.
The bottom seal itself is a compliant contact (static). Measured, not simulated: the load of the tools on the two liners
(squeeze, sideways, along the axis); glass does not break in the simulator, the verifier judges the loads.
"""
import math

import numpy as np
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "change-the-gc-liner"
TITLE = "Gas chromatograph inlet: septum, ring nut and glass liner"
GOAL = ("Change the septum and the glass liner of the gas chromatograph's inlet: take out the old ones, push the liner with the "
        "blue band home on its seal, and close the inlet again with the new septum in it.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 99000
FOOTER = ("Tool change and 3D print = assumed black-box service · threads, septum seat, seal ring = declared joints (torques and "
          "forces hidden) · load on the glass measured")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: both break torques, how hard septum and liner sit, the seal's depth."
BENCH_Z = BT = 0.80                           # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.75, 1.42), (0.47, 0.0, 0.84), 36.0)
PIP_OFF = (0.07, -0.09, 0.17)
PIP_FOCAL = 45.0
LINERS = ("old_liner", "new_liner", "red_liner", "yellow_liner")
PARTS = {"septum_nut": ROOT + "/SeptumNut", "ring_nut": ROOT + "/RingNut", "old_septum": ROOT + "/OldSeptum", "new_septum": ROOT + "/NewSeptum",
         "old_liner": ROOT + "/OldLiner", "new_liner": ROOT + "/NewLiner", "red_liner": ROOT + "/RedLiner", "yellow_liner": ROOT + "/YellowLiner"}
SEALABLE = {k: k == "new_septum" for k in PARTS}   # the old septum has a needle hole, everything else is too narrow or stepped
DECLARED_JOINTS = [ROOT + "/Mech/"]
MECH = ROOT + "/Mech"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True                       # on_contact needs the friction impulses
IK_SMOOTH = True
PHYS_DT = 1.0 / 240.0

# ---- the inlet: heights above the deck's face (negative = down the well)
DECK_Z = BT + 0.010
DECK = (0.200, 0.200)
WELL_R, STEP = 0.0205, -0.029                 # the well down to the step
NEST_R, SHOULDER = 0.0176, -0.040             # the ring nut's nest under the step; its floor = the mouth of the liner's bore
NEST_CH, BORE_R, BORE_CH = 0.0012, 0.00355, 0.0015
HOLE = 0.046                                  # the square hole through bench and deck round the well's wall
# ---- the ring nut (its frame: the middle of its underside)
RN_R, RN_H, RN_IN = 0.0170, 0.010, 0.0050     # body: outer radius, height; the hollow for the liner's end
RN_HOLLOW = 0.0095
SLOT_R0, SLOT_R1, SLOT_HALF, SLOT_D = 0.0115, 0.0150, 10.0, 0.004    # the two blind slots: radii, half angle (deg), depth
COL_R, COL_H = 0.0095, 0.006                  # its threaded collar, above the body
SEAT_R, SEAT_D = 0.0080, 0.0035               # the septum's seat in the collar
# ---- the septum nut (its frame: the middle of its underside)
SN_FL_R, SN_FL_H, SN_IN = 0.0160, 0.002, 0.0101
SN_AF, SN_H, SN_CAV = 0.025, 0.010, 0.0065
# ---- septum and liners (frames: the middle of the underside)
SEP_R, SEP_T = 0.0060, 0.0030
LIN_R, LIN_RI, LIN_L, LIN_OPEN = 0.00325, 0.0020, 0.075, 0.012       # LIN_OPEN: the inside is open this deep (quartz wool below)
RN_MASS, SN_MASS, SEP_MASS, LIN_MASS = 0.060, 0.045, 0.005, 0.030
RIDE = 0.0002                                 # a nut on its thread rides this far above its seat
RELEASE_DEG, BREAK_DEG, RUN = 540.0, 10.0, 0.4
SEAL_LEN = 0.015
SEAL_K, SEAL_C = 4.0e4, 80.0                  # the bottom seal (compliant contact)
# ---- beside the inlet
RACK_CELL, RACK_H, RACK_FLOOR, RACK_R = (0.0105, 0.030), 0.040, 0.005, 0.0039
BEAKER_R, BEAKER_W, BEAKER_H, BEAKER_T = 0.027, 0.003, 0.060, 0.003
BIN_IN, BIN_W, BIN_H, BIN_T = (0.080, 0.070), 0.004, 0.030, 0.003
DISH_R, DISH_H, DISH_T, PED_R, PED_H = 0.022, 0.006, 0.002, 0.0045, 0.0030
MAT = (0.180, 0.110, 0.002)


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    wx, wy = 0.500 + j(0.012), 0.020 + j(0.015)
    sn_yaw, rn_yaw = float(rng.uniform(0.0, 60.0)), float(rng.uniform(-90.0, 90.0))
    rx, ry, ryaw = 0.410 + j(0.012), 0.250 + j(0.012), j(20.0)
    red_side = 1 if rng.random() < 0.5 else -1
    kx, ky = 0.560 + j(0.012), 0.245 + j(0.012)
    bx, by = 0.325 + j(0.010), -0.270 + j(0.010)
    dx, dy = 0.350 + j(0.010), -0.130 + j(0.010)
    mx, my = 0.535 + j(0.010), -0.225 + j(0.010)
    proud = float(rng.uniform(0.0075, 0.0085))
    home = float(rng.uniform(0.003, 0.005))                            # hidden from here on
    t_sn, t_rn = float(rng.uniform(0.30, 0.42)), float(rng.uniform(0.70, 1.10))
    f_sep = float(rng.uniform(3.0, 8.0))
    f_old, f_new = float(rng.uniform(4.0, 10.0)), float(rng.uniform(4.0, 8.0))
    z = lambda h: round(DECK_Z + h, 5)   # noqa: E731
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012], "clear_top_z": BT + 0.09,
        "inlet": {"center_xy": r5([wx, wy]), "deck_z": DECK_Z, "well_r": WELL_R, "step_z": z(STEP), "nest_r": NEST_R, "shoulder_z": z(SHOULDER),
                  "bore_r": BORE_R, "seal_z": z(SHOULDER - home - LIN_L), "liner_home_below_mouth_m": round(home, 5)},
        "ring_nut": {"seat_z": z(SHOULDER), "yaw_deg": round(rn_yaw, 3), "break_torque_Nm": round(t_rn, 4), "mass": RN_MASS},
        "septum_nut": {"seat_z": z(SHOULDER + RIDE + RN_H), "yaw_deg": round(sn_yaw, 3), "break_torque_Nm": round(t_sn, 4), "mass": SN_MASS},
        "septum": {"r": SEP_R, "t": SEP_T, "seat_z": z(SHOULDER + RIDE + RN_H + COL_H - SEAT_D), "seat_r": SEAT_R, "stuck_N": round(f_sep, 3), "mass": SEP_MASS},
        "liner": {"r": LIN_R, "length": LIN_L, "old_proud_m": round(proud, 5), "old_seal_N": round(f_old, 3), "new_seal_N": round(f_new, 3), "mass": LIN_MASS},
        "rack": {"center_xy": r5([rx, ry]), "yaw_deg": round(ryaw, 3), "pitch": RACK_CELL[0], "floor_z": BT + RACK_FLOOR, "top_z": BT + RACK_H, "red_side": red_side},
        "beaker": {"center_xy": r5([kx, ky]), "r": BEAKER_R, "floor_z": BT + BEAKER_T, "rim_z": BT + BEAKER_H},
        "bin": {"center_xy": r5([bx, by]), "inner": list(BIN_IN), "floor_z": BT + BIN_T, "rim_z": BT + BIN_H},
        "dish": {"center_xy": r5([dx, dy]), "r": DISH_R, "pedestal_top_z": round(BT + DISH_T + PED_H, 5)},
        "mat": {"center_xy": r5([mx, my]), "size": list(MAT), "top_z": BT + MAT[2]},
        "limits": {"squeeze_N": 25.0, "side_N": 15.0, "push_N": 80.0},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["septum_nut.break_torque_Nm", "ring_nut.break_torque_Nm", "septum.stuck_N", "liner.old_seal_N", "liner.new_seal_N",
                   "inlet.seal_z / inlet.liner_home_below_mouth_m"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.06, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    UsdGeom.Scope.Define(A.stage, MECH)
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    add_inlet(A, spec); add_beside(A, spec); add_nuts(A, spec); add_septa(A, spec); add_liners(A, spec)
    return info


# ---------------------------------------------------------------------------------------------------------- the lab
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
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets, the robot
    on a riser plate; the instrument is let into it: a square hole for the inlet, covered by the instrument's deck plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05); frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78; P = ROOT + "/Bench"; cx, cy = spec["inlet"]["center_xy"]
    _plate_with_hole(A, P + "/Top", (x0, x1, y0, y1), (cx, cy), HOLE / 2, BT - 0.04, BT, top, A.pmat("bench", .5, .45))
    A.box(P + "/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, 0.31), (x1 - x0 - 0.04, y1 - y0 - 0.04, 0.50), frame, .006)
    A.box(P + "/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


# ----------------------------------------------------------------------------------------------------------- helpers
def _plate_with_hole(A, path, rect, c, h, z0, z1, mat, pm):
    """A slab over the rectangle (x0, x1, y0, y1) round a square hole of half side h at c: four boxes (visual = collider)."""
    x0, x1, y0, y1 = rect; cx, cy = c
    for k, (a, b, d, e) in enumerate(((x0, cx - h, y0, y1), (cx + h, x1, y0, y1), (cx - h, cx + h, y0, cy - h), (cx - h, cx + h, cy + h, y1))):
        ctr, sz = ((a + b) / 2, (d + e) / 2, (z0 + z1) / 2), (b - a, e - d, z1 - z0)
        A.box(path + str(k), ctr, sz, mat, .0002); A.collider_box(path + f"{k}Col", ctr, sz, pm, .0005)


def _hull(A, path, pts, look=None, pm=None, offset=0.0002, k=100.0):
    """A convex piece, visible if look is given, a collider if pm is given. Authored k times larger and scaled back: the hull
    cooking drops details below an absolute tolerance (0.7 mm of mesh units)."""
    h = A.hull(path, [[k * float(c) for c in q] for q in pts], look)
    UsdGeom.XformCommonAPI(UsdGeom.Xformable(h)).SetScale(Gf.Vec3f(1 / k, 1 / k, 1 / k))
    if pm is not None:
        A.make_collider(h, pm, offset)
    if look is None:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring(A, path, ri, ro, z0, z1, n, look=None, pm=None, a0=0.0, a1=360.0, ri1=None, arc=1, offset=0.0002):
    """The annulus ri..ro, z0..z1 from angle a0 to a1 (deg) as n convex sectors; the inner chords clear ri (ri1 at the top: a
    cone); arc: chords of each sector's outside."""
    da = math.radians((a1 - a0) / n); c = math.cos(da / 2); ri1 = ri if ri1 is None else ri1
    for k in range(n):
        b = math.radians(a0) + da * k; pts = []
        for z, r in ((z0, ri / c), (z1, ri1 / c)):
            pts += [[r * math.cos(t), r * math.sin(t), z] for t in (b, b + da)]
            pts += [[ro * math.cos(b + da * i / arc), ro * math.sin(b + da * i / arc), z] for i in range(arc + 1)]
        _hull(A, path + f"{k:02d}", pts, look, pm, offset)


def _cyl(r, z0, z1, n=32, ch0=0.0, ch1=0.0):
    """Points of an n-gon cylinder, its lower and upper edges chamfered by ch0 and ch1."""
    prof = [(r - ch0, z0)] + ([(r, z0 + ch0)] if ch0 else []) + ([(r, z1 - ch1)] if ch1 else []) + [(r - ch1, z1)]
    return [[q * math.cos(2 * math.pi * k / n), q * math.sin(2 * math.pi * k / n), z] for q, z in prof for k in range(n)]


def _tube(A, path, ro, ri, z0, z1, mat, n=40):
    """Visual tube about the local z axis."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            pts += [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n)]
    for k in range(n):
        q = (k + 1) % n
        faces += [[k, q, n + q, n + k], [2 * n + q, 2 * n + k, 3 * n + k, 3 * n + q], [n + k, n + q, 3 * n + q, 3 * n + k], [q, k, 2 * n + k, 2 * n + q]]
    return A.mesh(path, pts, faces, mat)


def _body(A, name, xyz, yaw, mass, inertia, com):
    p = S.rigid(A, PARTS[name], xyz, yaw, mass); m = UsdPhysics.MassAPI(p)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia)); m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, com))
    return PARTS[name]


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


# --------------------------------------------------------------------------------------------------- the inlet (static)
def add_inlet(A, spec):
    i = spec["inlet"]; cx, cy = i["center_xy"]; P = ROOT + "/Inlet"
    deck = A.mat("DeckSteel", (.74, .76, .78), .35, .7); wall = A.mat("WellSteel", (.50, .52, .55), .35, .8); dark = A.mat("BoreDark", (.03, .03, .035), .8)
    pm = A.pmat("inlet_steel", .3, .25); pb = A.pmat("bore_steel", .12, .10, "min")
    _plate_with_hole(A, P + "/Deck", (cx - DECK[0] / 2, cx + DECK[0] / 2, cy - DECK[1] / 2, cy + DECK[1] / 2), (cx, cy), HOLE / 2, BT, DECK_Z, deck, pm)
    A.xform(P + "/Well", (cx, cy, DECK_Z)); W = P + "/Well"; ro = HOLE / 2 * math.sqrt(2.0) + 0.0008
    _ring(A, W + "/Wall", WELL_R, ro, STEP, -0.0010, 24, wall, pm)
    _ring(A, W + "/Lip", WELL_R, ro, -0.0010, -0.0001, 24, deck, pm, ri1=WELL_R + 0.0009)
    _ring(A, W + "/Nest", NEST_R, 0.026, SHOULDER, STEP - NEST_CH, 24, wall, pm)
    _ring(A, W + "/NestMouth", NEST_R, 0.026, STEP - NEST_CH, STEP, 24, wall, pm, ri1=NEST_R + NEST_CH)
    zs = i["seal_z"] - DECK_Z
    _ring(A, W + "/Bore", BORE_R, 0.026, zs - 0.003, SHOULDER - BORE_CH, 12, wall, pb)
    _ring(A, W + "/BoreMouth", BORE_R, 0.026, SHOULDER - BORE_CH, SHOULDER, 12, wall, pb, ri1=BORE_R + BORE_CH)
    ps = A.pmat("bottom_seal", .3, .25); px = PhysxSchema.PhysxMaterialAPI(ps.GetPrim())
    px.CreateCompliantContactStiffnessAttr(SEAL_K); px.CreateCompliantContactDampingAttr(SEAL_C)
    _hull(A, W + "/BottomSeal", _cyl(BORE_R, zs - 0.004, zs, 16), dark, ps)
    label = A.mat("DeckLabel", (.10, .22, .40), .5)
    A.box(P + "/Label", (cx - 0.07, cy, DECK_Z + 0.0002), (0.018, 0.090, 0.0004), label, .0001)
    for k, (u, v) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        A.prism(P + f"/DeckScrew{k}", (cx + u * 0.088, cy + v * 0.088, DECK_Z + 0.0006), 0.0035, 0.0012, dark, 12)


# --------------------------------------------------------------------------------------------- beside the inlet (static)
def add_beside(A, spec):
    r = spec["rack"]; R = ROOT + "/Rack"; hx, hy = RACK_CELL[0] / 2, RACK_CELL[1] / 2
    white = A.mat("RackWhitePP", (.90, .91, .89), .55); pm = A.pmat("rack_pp", .3, .25)
    A.xform(R, (*r["center_xy"], BT), r["yaw_deg"])
    A.box(R + "/Floor", (0, 0, RACK_FLOOR / 2), (3 * RACK_CELL[0] + 0.012, RACK_CELL[1], RACK_FLOOR), white, .0005)
    A.collider_box(R + "/FloorCol", (0, 0, RACK_FLOOR / 2), (3 * RACK_CELL[0] + 0.012, RACK_CELL[1], RACK_FLOOR), pm, .0003)
    for s in (-1, 1):
        c, sz = (s * (3 * hx + 0.003), 0, (RACK_FLOOR + RACK_H) / 2), (0.006, RACK_CELL[1], RACK_H - RACK_FLOOR)
        A.box(R + f"/End{s + 1}", c, sz, white, .0005); A.collider_box(R + f"/End{s + 1}Col", c, sz, pm, .0003)
    n = 12; corner = math.atan2(hy, hx)
    def edge(a):                                                       # noqa: E306  the cell's outline in the direction a
        c, s = math.cos(a), math.sin(a); t = min(hx / max(abs(c), 1e-9), hy / max(abs(s), 1e-9)); return [t * c, t * s]
    for h in range(3):
        x = (h - 1) * RACK_CELL[0]
        for k in range(n):
            a, b = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n; ri = RACK_R / math.cos(math.pi / n)
            poly = [[ri * math.cos(t), ri * math.sin(t)] for t in (a, b)] + [edge(a), edge(b)]
            poly += [[hx * math.copysign(1, math.cos(t)), hy * math.copysign(1, math.sin(t))] for t in (corner, math.pi - corner, math.pi + corner, 2 * math.pi - corner) if a < t < b]
            _hull(A, R + f"/Hole{h}_{k:02d}", [[x + p[0], p[1], z] for p in poly for z in (RACK_FLOOR, RACK_H)], white, pm)
    b = spec["beaker"]; B = ROOT + "/Beaker"; glass = A.mat("BeakerGlass", (.86, .92, .95), .06, opacity=0.35); pg = A.pmat("beaker_glass", .35, .3)
    A.xform(B, (*b["center_xy"], BT))
    _hull(A, B + "/Floor", _cyl(BEAKER_R + BEAKER_W, 0.0, BEAKER_T, 32), glass, pg)
    _ring(A, B + "/Wall", BEAKER_R, BEAKER_R + BEAKER_W, BEAKER_T, BEAKER_H, 20, None, pg)
    _tube(A, B + "/WallVis", BEAKER_R + BEAKER_W, BEAKER_R, BEAKER_T, BEAKER_H, glass)
    A.prism(B + "/Coaster", (0, 0, 0.0004), BEAKER_R + BEAKER_W + 0.010, 0.0008, A.mat("CoasterRed", (.75, .10, .08), .6), 40)
    w = spec["bin"]; N = ROOT + "/Bin"; ix, iy = BIN_IN; W = BIN_W; yellow = A.mat("BinYellow", (.88, .70, .08), .5); pw = A.pmat("bin_pp", .5, .45)
    A.xform(N, (*w["center_xy"], BT))
    for nm, c, sz in (("Floor", (0, 0, BIN_T / 2), (ix + 2 * W, iy + 2 * W, BIN_T)),
                      ("Xm", (-(ix + W) / 2, 0, BIN_H / 2), (W, iy + 2 * W, BIN_H)), ("Xp", ((ix + W) / 2, 0, BIN_H / 2), (W, iy + 2 * W, BIN_H)),
                      ("Ym", (0, -(iy + W) / 2, BIN_H / 2), (ix, W, BIN_H)), ("Yp", (0, (iy + W) / 2, BIN_H / 2), (ix, W, BIN_H))):
        A.box(N + "/" + nm, c, sz, yellow, .0008); A.collider_box(N + "/" + nm + "Col", c, sz, pw, .0005)
    d = spec["dish"]; D = ROOT + "/Dish"; blue = A.mat("DishBlue", (.12, .30, .58), .4); pd = A.pmat("dish_ps", .4, .35)
    A.xform(D, (*d["center_xy"], BT))
    _hull(A, D + "/Floor", _cyl(DISH_R, 0.0, DISH_T, 32), blue, pd); _ring(A, D + "/Rim", DISH_R - 0.002, DISH_R, DISH_T, DISH_H, 16, blue, pd)
    _hull(A, D + "/Pedestal", _cyl(PED_R, DISH_T, DISH_T + PED_H, 24), blue, pd)
    m = spec["mat"]; M = ROOT + "/Mat"
    A.xform(M, (*m["center_xy"], BT))
    A.box(M + "/Rubber", (0, 0, MAT[2] / 2), MAT, A.mat("MatGreen", (.16, .36, .28), .85), .0005)
    A.collider_box(M + "/RubberCol", (0, 0, MAT[2] / 2), MAT, A.pmat("mat_rubber", .7, .6), .0005)


# --------------------------------------------------------------------------------------------------- the two nuts
def add_nuts(A, spec):
    cx, cy = spec["inlet"]["center_xy"]
    r = spec["ring_nut"]; brass = A.mat("RingNutBrass", (.72, .55, .25), .32, .9); pr = A.pmat("ring_nut_oily", .20, .17, "min")
    P = _body(A, "ring_nut", (cx, cy, r["seat_z"] + RIDE), r["yaw_deg"], RN_MASS, (8e-6, 8e-6, 1.2e-5), 0.006)
    _ring(A, P + "/Base", RN_IN, RN_R, 0.0, RN_H - SLOT_D, 12, brass, pr, arc=4)
    for s, a in (("P", 0.0), ("M", 180.0)):
        _ring(A, P + "/Top" + s, RN_IN, RN_R, RN_H - SLOT_D, RN_H, 5, brass, pr, a + SLOT_HALF, a + 180.0 - SLOT_HALF, arc=4)
        _ring(A, P + "/SlotIn" + s, RN_IN, SLOT_R0, RN_H - SLOT_D, RN_H, 1, brass, pr, a - SLOT_HALF, a + SLOT_HALF, arc=4)
        _ring(A, P + "/SlotOut" + s, SLOT_R1, RN_R, RN_H - SLOT_D, RN_H, 1, brass, pr, a - SLOT_HALF, a + SLOT_HALF, arc=4)
    _hull(A, P + "/Web", _cyl(COL_R, RN_HOLLOW, RN_H + COL_H - SEAT_D, 32), brass, pr)
    _ring(A, P + "/Collar", SEAT_R, COL_R, RN_H + COL_H - SEAT_D, RN_H + COL_H, 16, brass, pr, arc=2)
    A.prism(P + "/NeedleHole", (0, 0, RN_H + COL_H - SEAT_D + 0.0001), 0.0008, 0.0002, A.mat("BoreDark", (.03, .03, .035), .8), 12)
    n = spec["septum_nut"]; steel = A.mat("SeptumNutSteel", (.80, .81, .83), .22, .95); pn = A.pmat("septum_nut_polished", .15, .12, "min")
    Q = _body(A, "septum_nut", (cx, cy, n["seat_z"] + RIDE), n["yaw_deg"], SN_MASS, (5e-6, 5e-6, 8e-6), 0.005)
    rc = SN_AF / math.sqrt(3.0)
    _ring(A, Q + "/Flange", SN_IN, SN_FL_R, 0.0, SN_FL_H, 12, steel, pn, arc=4)
    _ring(A, Q + "/Hex", SN_IN, rc, SN_FL_H, SN_CAV, 6, steel, pn)
    _hull(A, Q + "/Roof", [[rc * math.cos(math.pi / 3 * k), rc * math.sin(math.pi / 3 * k), z] for k in range(6) for z in (SN_CAV, SN_H)], steel, pn)
    A.prism(Q + "/NeedleHole", (0, 0, SN_H + 0.0001), 0.0016, 0.0002, A.mat("BoreDark", (.03, .03, .035), .8), 16)
    for name, z in (("ring_nut", r["seat_z"]), ("septum_nut", n["seat_z"])):
        _spindle(A, name, (cx, cy, z), spec[name]["break_torque_Nm"])


def _spindle(A, name, pos, torque):
    """The thread of a nut: a fixed-base articulation whose link, without colliders, turns about the inlet's axis; friction drive,
    a stop at the seat (angle 0), free the opening way (counter-clockwise)."""
    st = A.stage; P = MECH + "/Thread_" + name; pos = tuple(map(float, pos))
    art = UsdGeom.Xform.Define(st, P).GetPrim(); UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(P + "/Base", pos).GetPrim(); UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, P + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([P + "/Base"])
    fj.CreateLocalPos0Attr(Gf.Vec3f(*pos)); fj.CreateLocalRot0Attr(_q(0.0)); fj.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr(_q(0.0))
    sp = S.rigid(A, P + "/Spindle", pos, 0.0, 0.10); UsdPhysics.MassAPI(sp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-5, 2e-5, 2e-5))
    j = UsdPhysics.RevoluteJoint.Define(st, P + "/Turn")
    j.CreateBody0Rel().SetTargets([P + "/Base"]); j.CreateBody1Rel().SetTargets([P + "/Spindle"]); j.CreateAxisAttr("Z"); j.CreateCollisionEnabledAttr(False)
    j.CreateLocalPos0Attr(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot0Attr(_q(0.0)); j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr(_q(0.0))
    j.CreateLowerLimitAttr(-0.3); j.CreateUpperLimitAttr(7200.0)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular"); d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(20.0)
    d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(torque))
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)


# --------------------------------------------------------------------------------------------- septa and glass liners
def add_septa(A, spec):
    s = spec["septum"]; d = spec["dish"]; pm = A.pmat("septum_rubber", 1.0, .9)
    grey = A.mat("SeptumGrey", (.42, .40, .38), .85); white = A.mat("SeptumWhite", (.94, .94, .92), .7); dark = A.mat("BoreDark", (.03, .03, .035), .8)
    for name, xyz, look in (("old_septum", (*spec["inlet"]["center_xy"], s["seat_z"] + 0.0001), grey), ("new_septum", (*d["center_xy"], d["pedestal_top_z"] + 0.0001), white)):
        P = _body(A, name, xyz, 0.0, SEP_MASS, (5e-7, 5e-7, 5e-7), SEP_T / 2)
        PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(P)).CreateEnableSpeculativeCCDAttr(True)
        _hull(A, P + "/Disc", _cyl(SEP_R, 0.0, SEP_T, 36), look, pm)
        if name == "old_septum":
            A.prism(P + "/NeedleHole", (0, 0, SEP_T + 0.0001), 0.0009, 0.0002, dark, 12)


def add_liners(A, spec):
    i, r, l = spec["inlet"], spec["rack"], spec["liner"]; cx, cy = i["center_xy"]
    band = {"new_liner": ("BandBlue", (.05, .20, .85)), "red_liner": ("BandRed", (.80, .08, .06)), "yellow_liner": ("BandYellow", (.90, .72, .05))}
    slot = {"new_liner": 0.0, "red_liner": r["red_side"] * r["pitch"], "yellow_liner": -r["red_side"] * r["pitch"]}
    glass = A.mat("LinerGlass", (.80, .90, .93), .08); wool = A.mat("QuartzWool", (.96, .96, .95), .9); brown = A.mat("LinerBrown", (.30, .15, .05), .6)
    pm = A.pmat("liner_glass", .80, .70)
    for name in LINERS:
        if name == "old_liner":
            xyz = (cx, cy, i["shoulder_z"] + l["old_proud_m"] - LIN_L)
        else:
            u, v = _rot(r["yaw_deg"], slot[name], 0.0); xyz = (r["center_xy"][0] + u, r["center_xy"][1] + v, r["floor_z"] + 0.0002)
        P = _body(A, name, xyz, 0.0, LIN_MASS, (1.5e-5, 1.5e-5, 2e-6), LIN_L / 2)
        PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(P)).CreateEnableSpeculativeCCDAttr(True)
        _hull(A, P + "/Lower", _cyl(LIN_R, 0.0, LIN_L - LIN_OPEN, 24, ch0=0.0005), None, pm)
        _ring(A, P + "/Upper", LIN_RI, LIN_R, LIN_L - LIN_OPEN, LIN_L, 8, None, pm, arc=3)
        _tube(A, P + "/Glass", LIN_R, LIN_RI, 0.0, LIN_L, brown if name == "old_liner" else glass)
        if name == "old_liner":
            A.prism(P + "/Soot", (0, 0, LIN_L - LIN_OPEN - 0.006), LIN_RI, 0.012, A.mat("Soot", (.08, .05, .03), .9), 16)
        else:
            A.prism(P + "/Wool", (0, 0, LIN_L - LIN_OPEN - 0.006), LIN_RI, 0.012, wool, 16)
            nm, col = band[name]; _tube(A, P + "/Band", LIN_R + 0.00005, LIN_R - 0.0004, LIN_L - 0.026, LIN_L - 0.012, A.mat(nm, col, .4), 24)


# ------------------------------------------------------------------------------------------------ declared world joints
def _world_joint(stage, kind, path, name, pos, quat):
    """A joint world -> part at the part's pose pos, quat (Gf.Quatf)."""
    k = kind.Define(stage, path); k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[name])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); k.CreateLocalRot0Attr(quat)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(_q(0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim()); k.CreateCollisionEnabledAttr(True); k.CreateJointEnabledAttr(True)
    return k


def _seal(stage, path, name, pos, quat, force_N):
    """The seal ring's grip as Coulomb friction: every axis free, a saturated velocity-0 drive along the bore."""
    k = _world_joint(stage, UsdPhysics.Joint, path, name, pos, quat)
    d = UsdPhysics.DriveAPI.Apply(k.GetPrim(), "transZ"); d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0)
    d.CreateDampingAttr(1.0e6); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(force_N))   # 1e4 let a liner sink 6 mm in 200 s


def _couple(stage, path, name, pos, quat):
    """Nut <-> spindle, at the nut's pose pos, quat in the spindle's frame."""
    c = UsdPhysics.FixedJoint.Define(stage, path)
    c.CreateBody0Rel().SetTargets([MECH + "/Thread_" + name + "/Spindle"]); c.CreateBody1Rel().SetTargets([PARTS[name]])
    c.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); c.CreateLocalRot0Attr(quat)
    c.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0)); c.CreateLocalRot1Attr(_q(0.0))
    c.CreateCollisionEnabledAttr(False); c.CreateExcludeFromArticulationAttr(True); c.CreateJointEnabledAttr(True)


def post_build(H, spec):
    """The declared joints as the scene starts: both nuts on their threads, the old septum stuck, the old liner in the seal ring."""
    st = H["stage"]; i, s, l = spec["inlet"], spec["septum"], spec["liner"]; cx, cy = i["center_xy"]
    for name in ("ring_nut", "septum_nut"):
        _couple(st, MECH + "/On_" + name + "_0", name, (0, 0, RIDE), _q(spec[name]["yaw_deg"]))
    k = _world_joint(st, UsdPhysics.FixedJoint, MECH + "/SeptumStick", "old_septum", (cx, cy, s["seat_z"] + 0.0001), _q(0.0))
    _seal(st, MECH + "/Seal_old_liner_0", "old_liner", (cx, cy, i["shoulder_z"] + l["old_proud_m"] - LIN_L), _q(0.0), l["old_seal_N"])
    return {}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.50, 0.02, BT + 0.70), (0.30, 0.30), 260., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    for key, nm in (("/Inlet/Deck", "deck"), ("/Inlet/", "inlet"), ("/Rack/", "rack"), ("/Beaker/", "beaker"), ("/Bin/", "bin"), ("/Dish/", "dish"),
                    ("/Mat/", "mat"), ("/Bench/", "bench")):
        if ROOT + key in p: return nm
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def _tilt(R):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


LOADED = ("old_liner", "new_liner")
MEASURED = {"old_liner": LIN_L / 2, "new_liner": LIN_L / 2, "old_septum": SEP_T / 2}      # the robot's load on these is summed; half their height
DIRS = np.array([[math.cos(math.pi * k / 12), math.sin(math.pi * k / 12)] for k in range(12)])


def on_contact_wants(n0, n1):
    return (n0 in MEASURED or n1 in MEASURED) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """The robot's forces on a liner (or on the old septum) in one physics step: the horizontal normal forces one by one (for the squeeze) and the sum of
    all forces, friction included. A contact normal pushes the part towards its inside: that fixes the reports' sign."""
    name = n0 if n0 in MEASURED else n1; k = env.world.current_time_step_index
    st = env.__dict__.setdefault("_glass", {n: {"k": None, "h": [], "f": np.zeros(3), "sq": 0.0, "sum": np.zeros(3)} for n in MEASURED})[name]
    if st["k"] != k:
        _flush(st); st["k"] = k; s = env.part_state(name); st["c"] = np.asarray(s["pos"], float) + _R(s["quat_wxyz"])[:, 2] * MEASURED[name]
    nf = [np.asarray(imp, float) / PHYS_DT for _, imp in points]
    sg = -1.0 if sum(float((np.asarray(p, float) - st["c"]) @ f) for (p, _), f in zip(points, nf)) > 0.0 else 1.0
    st["h"] += [sg * f[:2] for f in nf]
    st["f"] += sg * (sum(nf, np.zeros(3)) + sum((np.asarray(imp, float) / PHYS_DT for _, imp in friction), np.zeros(3)))


def _flush(st):
    """Close a step: squeeze = the most load that two opposite sides put against each other, over all horizontal directions."""
    if st["k"] is None:
        return
    if st["h"]:
        d = np.asarray(st["h"]) @ DIRS.T; st["sq"] += float(np.max(np.minimum(np.maximum(d, 0).sum(0), np.maximum(-d, 0).sum(0))))
    st["sum"] = st["sum"] + st["f"]; st.update(k=None, h=[], f=np.zeros(3))


def _state(env):
    st = getattr(env, "_gc", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        th = {}
        for name in ("ring_nut", "septum_nut"):
            b = SingleRigidPrim(prim_path=MECH + f"/Thread_{name}/Spindle", name="spindle_" + name); b.initialize()
            th[name] = {"link": b, "prev": 0.0, "deg": 0.0, "max": 0.0, "on": MECH + f"/On_{name}_0", "n": 1, "away": False, "broken": False, "free_at": RELEASE_DEG}
        st = env._gc = {"th": th, "changes": [], "stuck": True, "seal": {"old_liner": MECH + "/Seal_old_liner_0", "new_liner": None}, "n": 1}
    return st


def _change(env, what, label, **kw):
    env._gc["changes"].append({"change": what, "t": round(float(env.world.current_time), 4), **kw}); env.event(what, label=label, **kw)


def on_seat(env, name):
    """A nut over its seat: height above it (m), axis offset (m), tilt (deg)."""
    s = env.part_state(name); p = s["pos"]; c = env.spec["inlet"]["center_xy"]
    return float(p[2]) - env.spec[name]["seat_z"], math.hypot(p[0] - c[0], p[1] - c[1]), _tilt(_R(s["quat_wxyz"]))


def _threads(env, st):
    """The nuts' turning, and the changes of their declared joints: the thread runs freely after 10 deg, lets go at 540 deg, and
    catches again when the nut, lifted off before, stands straight on its seat."""
    for name, t in st["th"].items():
        _, q = t["link"].get_world_pose(); a = _yaw(_R(np.asarray(q, float)))
        t["deg"] += (a - t["prev"] + 180.0) % 360.0 - 180.0; t["prev"] = a; t["max"] = max(t["max"], t["deg"])
        if not t["broken"] and t["deg"] >= BREAK_DEG:
            t["broken"] = True; run = RUN * env.spec[name]["break_torque_Nm"]
            UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(MECH + f"/Thread_{name}/Turn"), "angular").GetMaxForceAttr().Set(float(run))
            _change(env, "thread_broken_loose", "declared: the nut has broken loose, its thread runs easier", part=name)
        if t["on"] and t["deg"] >= t["free_at"]:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(t["on"])).GetJointEnabledAttr().Set(False); t["on"] = None; t["away"] = False
            _change(env, "thread_released", "declared: one and a half turns open, the nut is off its thread", part=name)
        elif not t["on"]:
            up, off, tilt = on_seat(env, name); t["away"] = t["away"] or up > 0.003 or off > 0.003
            base_ok = name == "ring_nut" or st["th"]["ring_nut"]["on"]
            if t["away"] and base_ok and abs(up) < 0.0003 and off < 0.0009 and tilt < 1.5:
                s = env.part_state(name); p0, _ = t["link"].get_world_pose(); Rs = _R(np.asarray(q, float))
                d = Rs.T @ (np.asarray(s["pos"], float) - np.asarray(p0, float))
                t["on"] = MECH + f"/On_{name}_{t['n']}"; t["n"] += 1; t["free_at"] = max(RELEASE_DEG, t["deg"] + 5.0)
                _couple(env.stage, t["on"], name, d, _q(_yaw(Rs.T @ _R(s["quat_wxyz"]))))
                _change(env, "thread_caught", "declared: the nut stands on its seat, the thread has caught", part=name, off_mm=round(1000 * off, 2))


def liner_in(env, name):
    """A liner over the bore: its end above the bottom seal (m), its axis off the bore's there (m), tilt (deg)."""
    s = env.part_state(name); p = s["pos"]; i = env.spec["inlet"]
    return float(p[2]) - i["seal_z"], math.hypot(p[0] - i["center_xy"][0], p[1] - i["center_xy"][1]), _tilt(_R(s["quat_wxyz"]))


def _seals(env, st):
    for name in LOADED:
        up, off, tilt = liner_in(env, name); path = st["seal"][name]; inside = up < SEAL_LEN and off < 0.003
        if path and (up > SEAL_LEN + 0.0005 or off > 0.004):
            UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(False); st["seal"][name] = None
            _change(env, "seal_left", "the liner's end is out of the seal ring", part=name)
        elif not path and inside:
            s = env.part_state(name); path = MECH + f"/Seal_{name}_{st['n']}"; st["n"] += 1; st["seal"][name] = path
            _seal(env.stage, path, name, s["pos"], Gf.Quatf(*map(float, s["quat_wxyz"])), env.spec["liner"][name[:3] + "_seal_N"])
            _change(env, "seal_entered", "the liner's end is in the seal ring", part=name)


def extra_state(env):
    """30 Hz: for each nut its angle from the seat (deg, + = open) and whether its thread holds it; for the old and the new liner the
    robot's load since the last row (for the old septum too: it comes off when pulled up with the hidden force): squeeze_N, side_N (x, y), axial_N (+ = up); the new liner's height above the seal (mm)."""
    st = _state(env); _threads(env, st); _seals(env, st); out = {}
    for name, t in st["th"].items():
        out[name + "_deg"] = round(t["deg"], 2); out[name + "_max_deg"] = round(t["max"], 2); out[name + "_on"] = bool(t["on"])
    g = getattr(env, "_glass", None); n = 8.0
    for name in MEASURED:
        if g is None:
            out[name + "_load"] = [0.0, 0.0, 0.0, 0.0]; continue
        s = g[name]; _flush(s); f = s["sum"] / n; out[name + "_load"] = [round(s["sq"] / n, 3)] + [round(float(v), 3) for v in f]
        s["sq"] = 0.0; s["sum"] = np.zeros(3)
    if st["stuck"] and out["old_septum_load"][3] >= env.spec["septum"]["stuck_N"]:
        st["stuck"] = False; UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH + "/SeptumStick")).GetJointEnabledAttr().Set(False)
        _change(env, "septum_free", "declared: pulled up hard enough, the old septum has come off its seat", part="old_septum", pull_N=out["old_septum_load"][3])
    out["new_liner_above_seal_mm"] = round(1000 * liner_in(env, "new_liner")[0], 3)
    return out


def hud(env):
    try:
        t = env._gc["th"]
        return f"Measured: septum nut {t['septum_nut']['deg']:.0f} deg, ring nut {t['ring_nut']['deg']:.0f} deg open (540 frees them)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = _state(env); i = sp["inlet"]; objs = {}
    for k in PARTS:
        s = env.part_state(k); objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(_yaw(_R(s["quat_wxyz"])), 3)}
    objs["septum_nut"].update(af_m=SN_AF, height_m=SN_H, flange_diameter_m=2 * SN_FL_R, flange_height_m=SN_FL_H, mass_kg=SN_MASS,
                              note="pos = the middle of its underside (every part); a corner of the hexagon points along yaw_deg")
    objs["ring_nut"].update(diameter_m=2 * RN_R, body_height_m=RN_H, collar_diameter_m=2 * COL_R, collar_height_m=COL_H, slot_radii_m=[SLOT_R0, SLOT_R1],
                            slot_half_angle_deg=SLOT_HALF, slot_depth_m=SLOT_D, septum_seat_above_pos_m=round(RN_H + COL_H - SEAT_D, 5), mass_kg=RN_MASS,
                            note="two blind slots in the body's top face, at yaw_deg and opposite")
    for n in ("septum_nut", "ring_nut"):
        objs[n].update(opened_deg=round(st["th"][n]["deg"], 2), on_thread=bool(st["th"][n]["on"]))
    for n in ("old_septum", "new_septum"):
        objs[n].update(diameter_m=2 * SEP_R, thickness_m=SEP_T, mass_kg=SEP_MASS)
    for n in LINERS:
        objs[n].update(diameter_m=2 * LIN_R, inner_diameter_m=2 * LIN_RI, length_m=LIN_L, mass_kg=LIN_MASS)
    fx = {"inlet": {**{k: i[k] for k in ("center_xy", "deck_z", "step_z", "shoulder_z")}, "well_diameter_m": 2 * WELL_R, "nest_diameter_m": 2 * NEST_R, "bore_diameter_m": 2 * BORE_R,
                    "bore_mouth_chamfer_m": BORE_CH, "septum_seat_z": sp["septum"]["seat_z"], "septum_seat_diameter_m": 2 * SEAT_R,
                    "ring_nut_seat_z": sp["ring_nut"]["seat_z"], "septum_nut_seat_z": sp["septum_nut"]["seat_z"],
                    "note": "shoulder_z = the ring nut's seat and the mouth of the liner's bore; how deep the seal lies is not reported"},
          "rack": sp["rack"], "beaker": sp["beaker"], "bin": sp["bin"], "dish": sp["dish"], "mat": sp["mat"], "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "No pose writes to parts."}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added by the
    platform."""
    return {
        "overview": MAIN_CAM,
        "inlet_top": ((0.53, -0.02, BT + 0.42), (0.50, 0.02, DECK_Z - 0.02), 34.0),
        "rack_and_beaker": ((0.74, 0.02, BT + 0.30), (0.47, 0.25, BT + 0.04), 28.0),
        "mat_bin_dish": ((0.66, -0.42, BT + 0.40), (0.43, -0.20, BT), 24.0),
    }
