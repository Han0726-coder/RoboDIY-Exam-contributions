"""Scene module of the RoboDIY Exam task fix-the-leaking-tap.

A pillar tap on the vanity top of a bathroom drips: its washer is worn. The water is off. From the top (mm above the
counter): a coloured cap (22 across) snapped in flush in the top of the cross handle, one notch at its rim; under it a well
11 wide and 35 deep with the handle's slotted screw at its bottom; the handle (hub 30 across, four arms to 32 from the axis,
56.5 tall) on the splined spindle; round the spindle, 20 deep in the tap's round collar (37 wide), the 24 mm nut of the
headgear; under the nut the headgear's barrel in a bore 30 wide; 40 below the bore's mouth the valve seat, a thin raised ring
(19 to 22 across) with the worn washer on it. Everything comes off upwards. Beside the tap: a parts dish, a scrap bin and a
holder with the new washer.

Coordinates: metres, Z up; counter top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a part can
touch is a real PhysX collider; the room, the spout and the basin's inside are visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * headgear and its captive nut: a floating articulation (the barrel with the spindle the root link, the nut on a revolute
    joint with a Coulomb friction torque and a one-way stop at its seat; thread hand and torque hidden). The thread's hold is a
    fixed joint world -> barrel: disabled when the nut is two turns loose, created again when the lifted headgear stands on its
    landing again, or is turned back there (the thread catches); the nut must then be turned back to its stop;
  * handle and its captive screw: the same with a right-hand slotted screw; the fixed joint world -> handle exists while the
    screw is tight: disabled at two turns, created again when the handle is home and the screw, turned in by a full turn or more
    since the handle is on the splines, is back at its seat;
  * limescale / spline fit of the handle: a D6 joint world -> handle, all axes free, with a velocity-0 drive along the spindle
    capped at the hidden force (and small ones against rocking) and locked against turning, while the handle is within 10 mm of home;
  * cartridge O-ring: an annular contact on the ORingGuide prismatic joint; barrel rotation rolls its spring support down the bore;
  * cap snap: a D6 joint handle -> cap with a force-limited axial drive and a tilt lock; made again when the cap lies flush in
    its recess and has been pressed down from above with more than the hidden snap force;
  * the worn washer sticks to the seat: a D6 axial stop released by the hidden upward tool force.
"""
import math

import numpy as np
from pxr import PhysicsSchemaTools, Gf, PhysxSchema, Sdf, UsdGeom, UsdPhysics

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "fix-the-leaking-tap"
TITLE = "Leaking tap: handle, headgear and washer"
GOAL = ("Stop the tap leaking: take off its handle and its headgear, replace the worn washer on the valve seat (the old one into "
        "the scrap bin) and put everything back.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 127000
FOOTER = ("Tool change and 3D print = assumed black-box service · headgear thread, cartridge O-ring, handle screw, spline fit, cap snap, stuck washer = "
          "declared joints (forces and thread hand hidden)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 6 prints). Hidden: the headgear's thread hand and torque, every holding force."
BT = 0.80                                     # counter top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.04, -0.82, 1.42), (0.42, 0.02, 0.88), 27.0)
PIP_OFF = (0.13, -0.17, 0.13)
PIP_FOCAL = 45.0
HG_ART, HD_ART = ROOT + "/Mech/HeadgearArt", ROOT + "/Mech/HandleArt"
PARTS = {"cap": ROOT + "/Cap", "handle": HD_ART + "/Handle", "screw": HD_ART + "/Screw", "headgear": HG_ART + "/Barrel",
         "nut": HG_ART + "/Nut", "old_washer": ROOT + "/OldWasher", "new_washer": ROOT + "/NewWasher"}
SEALABLE = {k: False for k in PARTS}
M = ROOT + "/Mech/"
DECLARED_JOINTS = [M + name for name in ("HeadgearArt/NutTurn", "HandleArt/ScrewTurn", "Thread_", "HandleClamp_",
                                           "SplineFit_", "CapSnap_", "WasherStick", "ORingGuide")]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True
PHYS_DT, ROW_STEPS = 1.0 / 240.0, 8

# ---- the tap's body (heights: SEAT_Z = the seat's edge, LAND_Z = the bore's mouth, where the headgear's collar lands)
BODY_R, BASE_R = 0.0230, 0.0340
BORE_R, RECESS_R = 0.0150, 0.0185
SEAT_RI, SEAT_RO = 0.0095, 0.0110
LAND_Z, SEAT_Z, RIM_Z = BT + 0.070, BT + 0.030, BT + 0.090
TROUGH, PASSAGE = 0.003, 0.012                # how far the floor lies below the seat's edge outside / inside it
# ---- the headgear (its frame: the axis, z = 0 at the collar's underside)
BARREL_R, BARREL_L, COLLAR_R, COLLAR_T = 0.0145, 0.028, 0.0179, 0.003
NUT_AF, NUT_H, NUT_HOLE = 0.024, 0.009, 0.0060
SPINDLE_R, SPINDLE_TOP = 0.0045, 0.037
HG_MASS, NUT_MASS = 0.22, 0.05
# ---- the handle (its frame: the axis, z = 0 at its underside)
HUB_R, HANDLE_H, SOCKET_R, SOCKET_D = 0.0150, 0.0565, 0.0050, 0.014
WEB_T, WELL_R, WELL_D, RECESS_D, CAPSEAT_R = 0.003, 0.0055, 0.035, 0.0045, 0.0113
ARM_L, ARM_W, ARM_Z0, ARM_Z1 = 0.0320, 0.009, 0.014, 0.023
HANDLE_MASS, SCREW_MASS = 0.30, 0.04
HOME_Z = LAND_Z + SPINDLE_TOP - SOCKET_D      # the handle's underside when it is home (its web on the spindle's end)
HEAD_R, HEAD_H, SLOT_W, SLOT_D, SLOT_CH = 0.0045, 0.0045, 0.0020, 0.0025, 0.0003
SCREW_Z = SOCKET_D + WEB_T + HEAD_H + 0.0002  # the screw head's top in the handle's frame
FIT_LEN = 0.010
CAP_Z = SOCKET_D + WEB_T + WELL_D             # the cap recess's floor in the handle's frame
# ---- the cap (its frame: its middle, z = 0 at its feet's undersides, x towards the notch)
CAP_R, CAP_T, CAP_FEET, CAP_MASS = 0.0110, 0.0020, 0.0025, 0.020
# a contact passes on at most mass x 0.5 m/s x 240 Hz x solver iterations: with 32, 77 N pushed a tool through this light disc; with 128, 170 N pushed its
# feet into the handle. 255 carry what the arm can press (about 200 N), but slow everything down 2.4 times: only while the robot touches the cap
CAP_ITERS, CAP_ITERS_PRESSED = 32, 255
NOTCH_X, NOTCH_W = 0.0047, 0.0070             # the notch: from this x to the rim, its width
# ---- the washers (their frame: the middle)
WASHER_RO, OLD_RI, OLD_T, NEW_RI, NEW_T, WASHER_MASS = 0.0120, 0.0045, 0.0025, 0.0060, 0.0030, 0.010
LOOSE_DEG, LIMIT_DEG, TIGHT_DEG = 720.0, 2160.0, 30.0
# ---- beside the tap
DISH_IN, DISH_W, DISH_H, DISH_FLOOR = (0.220, 0.110), 0.004, 0.015, 0.003
BIN_IN, BIN_H, BIN_FLOOR = (0.110, 0.090), 0.045, 0.004
HOLDER_R, HOLDER_H = 0.0115, 0.022


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda *v: [round(float(x), 5) for x in v]   # noqa: E731
    tap = r5(0.50 + j(0.015), 0.05 + j(0.020))
    handle_yaw, cap_yaw = j(44.0), float(rng.uniform(-180.0, 180.0))
    slot_yaw, nut_yaw = float(rng.uniform(-90.0, 90.0)), float(rng.uniform(0.0, 60.0))
    dish = r5(0.47 + j(0.012), -0.215 + j(0.010))
    scrap = r5(0.35 + j(0.012), 0.33 + j(0.012))
    holder = r5(0.52 + j(0.015), 0.27 + j(0.015))
    old_xy = r5(tap[0] + j(0.0008), tap[1] + j(0.0008)); new_yaw = float(rng.uniform(0.0, 360.0))
    sign = 1 if rng.random() < 0.5 else -1                             # hidden from here on
    nut_t, screw_t = float(rng.uniform(0.8, 1.6)), float(rng.uniform(0.08, 0.18))
    pull, press = float(rng.uniform(25.0, 50.0)), float(rng.uniform(25.0, 45.0))
    snap_out, snap_in = float(rng.uniform(6.0, 12.0)), float(rng.uniform(8.0, 16.0))
    stick = float(rng.uniform(2.0, 4.0))
    seal = {"travel_m": float(rng.uniform(.006, .010)), "sliding_N": float(rng.uniform(6, 10)),
            "straight_N": float(rng.uniform(25, 35))}
    return {
        "seal": seal, "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(HOME_Z + HANDLE_H + 0.04, 5),
        "tap": {"axis_xy": tap, "rim_z": RIM_Z, "landing_z": LAND_Z, "seat_z": SEAT_Z, "bore_r": BORE_R, "recess_r": RECESS_R,
                "seat_r": [SEAT_RI, SEAT_RO]},
        "headgear": {"nut_af": NUT_AF, "nut_yaw_deg": round(nut_yaw, 3), "loosen_sign": sign, "friction_torque_Nm": round(nut_t, 4),
                     "loose_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "handle": {"home_z": round(HOME_Z, 5), "yaw_deg": round(handle_yaw, 3), "height": HANDLE_H, "pull_off_N": round(pull, 3),
                   "press_on_N": round(press, 3)},
        "screw": {"slot_yaw_deg": round(slot_yaw, 3), "friction_torque_Nm": round(screw_t, 4), "loose_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG},
        "cap": {"home_z": round(HOME_Z + CAP_Z, 5), "notch_yaw_deg": round(cap_yaw, 3), "snap_out_N": round(snap_out, 3), "snap_in_N": round(snap_in, 3)},
        "old_washer": {"center_xy": old_xy, "r": [OLD_RI, WASHER_RO], "t": OLD_T, "stick_N": round(stick, 3)},
        "new_washer": {"r": [NEW_RI, WASHER_RO], "t": NEW_T, "yaw_deg": round(new_yaw, 3)},
        "dish": {"center_xy": dish, "inner": list(DISH_IN), "floor_z": round(BT + DISH_FLOOR, 5), "rim_z": round(BT + DISH_H, 5)},
        "bin": {"center_xy": scrap, "inner": list(BIN_IN), "floor_z": round(BT + BIN_FLOOR, 5), "rim_z": round(BT + BIN_FLOOR + BIN_H, 5)},
        "holder": {"center_xy": holder, "top_z": round(BT + HOLDER_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["seal.travel_m", "seal.sliding_N", "seal.straight_N", "headgear.loosen_sign", "headgear.friction_torque_Nm", "handle.pull_off_N", "handle.press_on_N",
                   "screw.friction_torque_Nm", "cap.snap_out_N", "cap.snap_in_N", "old_washer.stick_N"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BathFloor", (.62, .60, .56), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_counter(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.15, .45, .70), cabinet=True)
    UsdGeom.Scope.Define(A.stage, ROOT + "/Mech")
    add_body(A, spec)
    add_seal(A, spec)
    add_headgear(A, spec)
    add_handle(A, spec)
    add_cap(A, spec)
    add_beside(A, spec)
    x, y = spec["old_washer"]["center_xy"]; hx, hy = spec["holder"]["center_xy"]
    add_washer(A, "old_washer", (x, y, SEAT_Z + 0.0001), 0.0, OLD_RI, OLD_T, A.mat("RubberWorn", (.035, .035, .04), .85), "rubber_slimy", .25)
    add_washer(A, "new_washer", (hx, hy, spec["holder"]["top_z"] + 0.0001), spec["new_washer"]["yaw_deg"], NEW_RI, NEW_T,
               A.mat("RubberNewRed", (.62, .10, .07), .6), "rubber_new", .8)
    return info


# ----------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only bathroom: tiled floor and walls, a mirror with a lamp, a towel rail, a bath, a shelf. No task collision."""
    P = "/World/Room"
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("BathFloorTiles", (.52, .53, .53), .45), .001, 3.0)
    wall = A.mat("BathWallTiles", (.80, .87, .88), .25); grout = A.mat("BathGrout", (.60, .66, .67), .8)
    XW = 1.12
    A.box(P + "/BackWall", (XW + 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 2.0)
    A.box(P + "/SideWall", (0.4, 1.65, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    for k in range(14):
        A.box(P + f"/GroutH{k}", (XW - 0.0005, 0.0, 0.15 + 0.20 * k), (0.002, 6.0, 0.004), grout, .0003)
        A.box(P + f"/GroutS{k}", (0.4, 1.5895, 0.15 + 0.20 * k), (6.0, 0.002, 0.004), grout, .0003)
    for k in range(15):
        A.box(P + f"/GroutV{k}", (XW - 0.0005, -2.1 + 0.30 * k, 1.6), (0.002, 0.004, 3.2), grout, .0003)
    A.box(P + "/Mirror", (XW - 0.012, 0.10, 1.62), (0.012, 0.90, 0.70), A.mat("MirrorGlass", (.86, .90, .92), .04, 1.0), .003)
    A.box(P + "/MirrorLamp", (XW - 0.05, 0.10, 2.05), (0.06, 0.60, 0.05), A.mat("MirrorLampGlow", (.95, .95, .92), .3, 0, emissive=(7., 7., 6.6)), .006)
    white = A.mat("Enamel", (.93, .94, .94), .15); chrome = A.mat("RoomChrome", (.80, .82, .84), .12, 1.0)
    A.box(P + "/Bath", (-0.95, 1.10, 0.29), (1.60, 0.75, 0.58), white, .05)
    A.prism(P + "/TowelRail", (0.60, 1.54, 1.35), 0.010, 0.70, chrome, 16, axis="X")
    A.box(P + "/Towel", (0.62, 1.53, 1.12), (0.42, 0.03, 0.50), A.mat("TowelBlue", (.20, .36, .55), .95), .012)
    A.prism(P + "/SoapPump", (0.90, 0.46, BT + 0.07), 0.030, 0.14, A.mat("SoapGreen", (.30, .55, .42), .3), 28)
    A.prism(P + "/SoapPumpHead", (0.90, 0.46, BT + 0.16), 0.008, 0.04, chrome, 16)
    A.prism(P + "/Beaker", (0.94, 0.62, BT + 0.05), 0.034, 0.10, A.mat("BeakerGlass", (.70, .82, .86), .1, opacity=.6), 28)
    A.prism(P + "/Toothbrush", (0.94, 0.63, BT + 0.10), 0.004, 0.18, A.mat("BrushPink", (.85, .30, .40), .5), 10)
    lamp = A.mat("BathLamp", (.95, .95, .95), .3, 0, emissive=(8., 8., 7.8))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{int(10 * x + 5)}", (x, 0.0, 3.0), (0.9, 0.25, 0.04), lamp, .002)
    return {"props": []}


def add_counter(A, spec):
    """The vanity: a 40 mm composite top (collider) on white cabinets, the robot's riser plate, a flat basin beyond the tap
    (its rim, 4 mm proud, is a collider box; its inside is painted on)."""
    top = A.mat("VanityTop", (.56, .54, .50), .35); front = A.mat("VanityFronts", (.86, .88, .88), .4)
    x0, x1, y0, y1 = -0.34, 1.06, -0.45, 0.78; cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; B = ROOT + "/Bench"
    A.box(B + "/Top", (cx, cy, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(B + "/TopCol", (cx, cy, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("counter", .45, .4))
    A.box(B + "/Cabinets", (cx, cy, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), front, .006)
    A.box(B + "/Plinth", (cx, cy, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    A.box(B + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    tx, ty = spec["tap"]["axis_xy"]; bx = tx + 0.24
    A.prism(B + "/BasinRim", (bx, ty, BT + 0.002), 0.170, 0.004, A.mat("Enamel2", (.93, .94, .94), .15), 64)
    A.prism(B + "/BasinShade", (bx, ty, BT + 0.0042), 0.155, 0.0006, A.mat("BasinShade", (.74, .77, .78), .15), 64)
    A.prism(B + "/BasinDrain", (bx, ty, BT + 0.0046), 0.022, 0.0008, A.mat("BasinDrain", (.35, .36, .37), .2, 1.0), 32)


# ----------------------------------------------------------------------------------------------------------- helpers
def _tube(A, path, ro, ri, z0, z1, mat, n=48):
    """Visual tube about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            pts += [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n)]
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        faces += [[o0 + k, o0 + q, o1 + q, o1 + k], [i0 + q, i0 + k, i1 + k, i1 + q], [o1 + k, o1 + q, i1 + q, i1 + k], [o0 + q, o0 + k, i0 + k, i0 + q]]
    return A.mesh(path, pts, faces, mat)


def _box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _ring(A, path, r_in, r_out, z0, z1, pm, n=24, offset=0.0003, r_in_top=None, r_in_bot=None):
    """Collider ring of n convex sectors about the local z axis, the inner chords clear of r_in; r_in_top / r_in_bot flare it."""
    c = math.cos(math.pi / n)
    for k in range(n):
        pts = [[r * math.cos(a), r * math.sin(a), z] for a in (2 * math.pi * k / n, 2 * math.pi * (k + 1) / n)
               for r, z in ((r_in / c if r_in_bot is None else r_in_bot / c, z0), (r_in / c if r_in_top is None else r_in_top / c, z1), (r_out, z0), (r_out, z1))]
        _hull(A, path + f"{k:02d}", pts, pm=pm, offset=offset)


def _cyl(r, z0, z1, n=32, ch0=0.0, ch1=0.0):
    """Points of an n-gon cylinder, its lower / upper edge chamfered by ch0 / ch1."""
    ring = lambda rr, z: [[rr * math.cos(2 * math.pi * k / n), rr * math.sin(2 * math.pi * k / n), z] for k in range(n)]   # noqa: E731
    return (ring(r - ch0, z0) + ring(r, z0 + ch0) if ch0 else ring(r, z0)) + (ring(r, z1 - ch1) + ring(r - ch1, z1) if ch1 else ring(r, z1))


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _inertia(prim, ixy, iz, com_z):
    m = UsdPhysics.MassAPI(prim)
    m.CreateDiagonalInertiaAttr(Gf.Vec3f(ixy, ixy, iz)); m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, com_z))


def _art_root(A, path, iters=32):
    art = UsdGeom.Xform.Define(A.stage, path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSleepThresholdAttr(0.0)      # never asleep, as the loose parts
    pa.CreateSolverPositionIterationCountAttr(iters); pa.CreateSolverVelocityIterationCountAttr(4)


def _captive_turn(A, path, root, link, z, yaw, torque, sign, damping):
    """The captive fastener's revolute joint: Coulomb friction (a saturated damping drive), a stop at its seat, loosening the
    way of `sign`."""
    jt = UsdPhysics.RevoluteJoint.Define(A.stage, path)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(root)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(link)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(z))); jt.CreateLocalRot0Attr().Set(_q(yaw))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(damping); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(torque))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.5, LIMIT_DEG) if sign > 0 else (-LIMIT_DEG, 0.5)
    jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)


# --------------------------------------------------------------------------------------------------- the task's parts
def add_body(A, spec):
    """The tap's body (static): base, column, a round collar round the headgear's nut, the bore with the raised seat ring at
    its bottom; the spout (visual)."""
    tx, ty = spec["tap"]["axis_xy"]; P = ROOT + "/Tap"; A.xform(P, (tx, ty, BT))
    chrome = A.mat("TapChrome", (.80, .82, .84), .14, 1.0); brass = A.mat("BoreBrass", (.62, .50, .26), .35, .9)
    dark = A.mat("BoreDark", (.10, .09, .07), .7, .3)
    pm = A.pmat("tap_chrome", .20, .17); ps = A.pmat("tap_seat", .35, .30)
    s, l, r = SEAT_Z - BT, LAND_Z - BT, RIM_Z - BT; bot = s - PASSAGE
    _hull(A, P + "/BaseCol", _cyl(BASE_R, 0.0, 0.006, 32, 0, 0.001), pm=pm); _hull(A, P + "/Base", _cyl(BASE_R, 0.0, 0.006, 64, 0, 0.001), chrome)
    _hull(A, P + "/FootCol", _cyl(BODY_R, 0.005, bot, 32), pm=pm); _hull(A, P + "/Foot", _cyl(BODY_R, 0.005, bot, 64), chrome)
    _ring(A, P + "/TroughCol", SEAT_RI, BODY_R, bot, s - TROUGH, pm)
    _ring(A, P + "/SeatCol", SEAT_RI, SEAT_RO, s - TROUGH, s, ps, offset=0.0002)
    _ring(A, P + "/BoreCol", BORE_R, BODY_R, s - TROUGH, l - 0.0015, pm)
    _ring(A, P + "/MouthCol", BORE_R, BODY_R, l - 0.0015, l, pm, r_in_top=BORE_R + 0.0015)
    _ring(A, P + "/CollarCol", RECESS_R, BODY_R, l, r - 0.0015, pm)
    _ring(A, P + "/RimCol", RECESS_R, BODY_R, r - 0.0015, r, pm, r_in_top=RECESS_R + 0.0015)
    _tube(A, P + "/Trough", BODY_R, SEAT_RI, bot, s - TROUGH, brass)
    _tube(A, P + "/Seat", SEAT_RO, SEAT_RI, s - TROUGH, s, A.mat("SeatBright", (.85, .74, .45), .2, 1.0))
    _tube(A, P + "/Bore", BODY_R - 0.0002, BORE_R, s - TROUGH, l, brass, 64)
    _tube(A, P + "/Skin", BODY_R, BODY_R - 0.0003, bot, r, chrome, 64)
    _tube(A, P + "/Collar", BODY_R, RECESS_R, l, r, chrome, 64)
    A.prism(P + "/Passage", (0, 0, bot + 0.0002), SEAT_RI, 0.0004, dark, 32)
    A.prism(P + "/Spout", (0.075, 0, 0.034), 0.0095, 0.110, chrome, 28, axis="X")       # beyond the tap, over the basin
    A.prism(P + "/SpoutEnd", (0.125, 0, 0.028), 0.0095, 0.024, chrome, 28)


def _nut_hex(af, z0, z1, k, hole):
    """The k-th sixth of a hex nut round its hole; two flats stand perpendicular to local x."""
    a, b = math.radians(60 * k - 30), math.radians(60 * k + 30); r = af / math.sqrt(3.0)
    return [[q * math.cos(t), q * math.sin(t), z] for t in (a, b) for q in (hole / math.cos(math.pi / 6), r) for z in (z0, z1)]


SEAL = M + "ORing"
SEAL_JOINT = M + "ORingGuide"
SEAL_K = 18000.0
SEAL_PARK = -.003


def add_seal(A, spec):
    """Equivalent axial contact for the hidden rubber lip, under the cartridge collar.
    The annular follower slides in a groove in the fixed landing. Only the
    portion of the bore wall swept by this internal element is filtered."""
    x, y = spec["tap"]["axis_xy"]
    body = S._rigid(A, SEAL, (x, y, LAND_Z + SEAL_PARK), 0, .05)
    _inertia(body, 1e-5, 2e-5, -.0004)
    _ring(A, SEAL + "/Contact", .0159, .0172, -.0008, 0, A.pmat("rolling_lip", .02, .01, "min"), n=12, offset=.0001)
    wall = A.stage.GetPrimAtPath(ROOT + "/Tap")
    groove = [prim.GetPath() for prim in wall.GetChildren() if prim.GetName().startswith(("MouthCol", "BoreCol"))]
    UsdPhysics.FilteredPairsAPI.Apply(body).CreateFilteredPairsRel().SetTargets(groove)
    guide = UsdPhysics.PrismaticJoint.Define(A.stage, SEAL_JOINT)
    guide.CreateAxisAttr("Z")
    guide.CreateBody1Rel().SetTargets([Sdf.Path(SEAL)])
    guide.CreateLocalPos0Attr(Gf.Vec3f(x, y, LAND_Z))
    guide.CreateLocalPos1Attr(Gf.Vec3f(0))
    guide.CreateLowerLimitAttr(SEAL_PARK - .0005)
    guide.CreateUpperLimitAttr(.012)
    drive = UsdPhysics.DriveAPI.Apply(guide.GetPrim(), "linear")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(SEAL_K)
    drive.CreateDampingAttr(18.0)
    drive.CreateMaxForceAttr(spec["seal"]["straight_N"] + .05 * 9.81)
    drive.CreateTargetPositionAttr(SEAL_PARK)


def add_headgear(A, spec):
    """The headgear: the barrel (root link: barrel, collar, spindle) and its captive 24 mm nut on the collar."""
    tx, ty = spec["tap"]["axis_xy"]; h = spec["headgear"]
    _art_root(A, HG_ART)
    brass = A.mat("HeadBrass", (.76, .62, .32), .28, .95); steel = A.mat("SpindleBrass", (.85, .74, .45), .25, 1.0)
    pm = A.pmat("headgear_greased", .12, .10, "min"); pg = A.pmat("spindle_dry", .40, .35); pn = A.pmat("nut_brass", .35, .30)
    B = PARTS["headgear"]
    _inertia(S._rigid(A, B, (tx, ty, LAND_Z + 0.0001), 0.0, HG_MASS), 7e-5, 3e-5, -0.004)
    barrel = _cyl(BARREL_R - 0.003, -BARREL_L, -BARREL_L + 0.0001, 32) + _cyl(BARREL_R, -BARREL_L + 0.006, 0.0005, 32)
    _hull(A, B + "/BarrelCol", barrel, pm=pm); _hull(A, B + "/BarrelVis", barrel, brass)
    _tube(A, B + "/ORing", BARREL_R + .00015, BARREL_R - .0004, -.009, -.0075, A.mat("SealRubber", (.07, .06, .06), .8), 48)
    _hull(A, B + "/CollarCol", _cyl(COLLAR_R, 0.0, COLLAR_T, 32, 0.0008), pm=pm); _hull(A, B + "/CollarVis", _cyl(COLLAR_R, 0.0, COLLAR_T, 48, 0.0008), brass)
    sp = _cyl(SPINDLE_R, COLLAR_T, SPINDLE_TOP, 20, 0, 0.0012)
    _hull(A, B + "/SpindleCol", sp, pm=pg); _hull(A, B + "/SpindleVis", sp, steel)
    for k in range(20):                                                 # the splines (visual)
        a = 2 * math.pi * (k + 0.5) / 20
        A.box(B + f"/Spline{k:02d}", (4.42e-3 * math.cos(a), 4.42e-3 * math.sin(a), SPINDLE_TOP - 0.0075), (0.0004, 0.0004, 0.012), A.mat("SplineDark", (.30, .25, .12), .6, .5), .00005)
    N = PARTS["nut"]
    _inertia(S._rigid(A, N, (tx, ty, LAND_Z + 0.0001 + COLLAR_T + 0.0002), h["nut_yaw_deg"], NUT_MASS), 6e-6, 1e-5, NUT_H / 2)
    for k in range(6):
        pts = _nut_hex(NUT_AF, 0.0, NUT_H, k, NUT_HOLE)
        _hull(A, N + f"/Col{k}", pts, pm=pn); _hull(A, N + f"/Vis{k}", pts, brass)
    _captive_turn(A, HG_ART + "/NutTurn", B, N, COLLAR_T + 0.0002, h["nut_yaw_deg"], h["friction_torque_Nm"], h["loosen_sign"], 2.0)


def add_handle(A, spec):
    """The cross handle (root link) with its captive slotted screw at the bottom of the well."""
    tx, ty = spec["tap"]["axis_xy"]; h = spec["handle"]; sc = spec["screw"]
    _art_root(A, HD_ART)
    chrome = A.mat("TapChrome", (.80, .82, .84), .14, 1.0); dark = A.mat("WellDark", (.16, .16, .17), .5, .6)
    pm = A.pmat("handle_chrome", .15, .12, "min")
    H = PARTS["handle"]; z1 = SOCKET_D; z2 = z1 + WEB_T; z3 = CAP_Z
    _inertia(S._rigid(A, H, (tx, ty, HOME_Z + 0.0002), h["yaw_deg"], HANDLE_MASS), 1.0e-4, 6e-5, 0.024)
    _ring(A, H + "/ColLead", SOCKET_R, HUB_R, 0.0, 0.002, pm, 12, r_in_bot=SOCKET_R + 0.002)
    _ring(A, H + "/ColSocket", SOCKET_R, HUB_R, 0.002, z1, pm, 12)
    _ring(A, H + "/ColWeb", 0.0022, HUB_R, z1, z2, pm, 12)
    _ring(A, H + "/ColWell", WELL_R, HUB_R, z2, z3, pm, 16)
    _ring(A, H + "/ColRecess", CAPSEAT_R, HUB_R, z3, HANDLE_H, pm, 24, r_in_top=CAPSEAT_R + 0.0005)
    for nm, ri, za, zb in (("Socket", SOCKET_R, 0.0, z1), ("Web", 0.0022, z1, z2)):
        _tube(A, H + "/" + nm, HUB_R, ri, za, zb, chrome, 64)
    _tube(A, H + "/WellIn", WELL_R + 0.0002, WELL_R, z2, z3, dark, 40)
    _tube(A, H + "/Well", HUB_R, WELL_R + 0.0002, z2, z3, chrome, 64)
    _tube(A, H + "/Recess", HUB_R, CAPSEAT_R, z3, HANDLE_H, chrome, 64)
    zc, hz = (ARM_Z0 + ARM_Z1) / 2, ARM_Z1 - ARM_Z0; r0 = HUB_R - 0.002; L = ARM_L - r0
    for k in range(4):
        c, s = [(1, 0), (0, 1), (-1, 0), (0, -1)][k]; r = (ARM_L + r0) / 2
        size = (L, ARM_W, hz) if k % 2 == 0 else (ARM_W, L, hz)
        A.box(H + f"/Arm{k}", (r * c, r * s, zc), size, chrome, .0022)
        _hull(A, H + f"/ColArm{k}", _box_pts(*[[v + g * d / 2 for v, d in zip((r * c, r * s, zc), size)] for g in (-1, 1)]), pm=pm)
    # the screw: a cheese head with a slot along its local y; two half heads and a floor under the slot
    N = PARTS["screw"]; steel = A.mat("ScrewSteel", (.62, .63, .65), .3, .95); ps = A.pmat("screw_steel", .35, .30)
    sp = S._rigid(A, N, (tx, ty, HOME_Z + 0.0002 + SCREW_Z), sc["slot_yaw_deg"], SCREW_MASS)
    UsdPhysics.MassAPI(sp).CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6, 5e-6, 5e-6))
    w = SLOT_W / 2
    for side in (-1, 1):
        def half(x0):
            y0 = math.sqrt(HEAD_R ** 2 - x0 ** 2)
            return [[side * x0, -y0], [side * x0, y0]] + [[side * HEAD_R * math.cos(a), HEAD_R * math.sin(a)] for a in np.linspace(-1.3, 1.3, 11) if HEAD_R * math.cos(a) > x0]
        _hull(A, N + f"/ColHalf{'P' if side > 0 else 'M'}", [[x, y, z] for x, y in half(w) for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in half(w + SLOT_CH)], pm=ps)
    _hull(A, N + "/ColFloor", _cyl(HEAD_R, -HEAD_H, -SLOT_D, 24), pm=ps)
    A.prism(N + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
    A.box(N + "/VisSlot", (0, 0, 0.00005), (SLOT_W, 2 * HEAD_R - 0.0002, 0.0002), A.mat("SlotDark", (.02, .02, .02), .7), .00005)
    _captive_turn(A, HD_ART + "/ScrewTurn", H, N, SCREW_Z, sc["slot_yaw_deg"] - h["yaw_deg"], sc["friction_torque_Nm"], 1, 0.02)


def add_cap(A, spec):
    """The coloured cap: a 2 mm disc on three feet (a 2.5 mm gap under it), one notch at its rim."""
    tx, ty = spec["tap"]["axis_xy"]; c = spec["cap"]; P = PARTS["cap"]
    blue = A.mat("CapBlueChrome", (.10, .30, .72), .19, .85); white = A.mat("CapWhite", (.93, .93, .93), .5)
    pm = A.pmat("cap_plastic", .35, .30)
    _inertia(S._rigid(A, P, (tx, ty, c["home_z"] + 0.0003), c["notch_yaw_deg"], CAP_MASS), 1.0e-6, 1.6e-6, 0.003)
    z0, z1 = CAP_FEET, CAP_FEET + CAP_T; w = NOTCH_W / 2
    arc = lambda a0, a1, n: [[CAP_R * math.cos(a), CAP_R * math.sin(a)] for a in np.linspace(a0, a1, n)]   # noqa: E731
    ax, ay = math.acos(NOTCH_X / CAP_R), math.asin(w / CAP_R)
    polys = {"Main": arc(ax, 2 * math.pi - ax, 25), "Up": arc(ay, ax, 8) + [[NOTCH_X, w]], "Dn": arc(-ax, -ay, 8) + [[NOTCH_X, -w]]}
    for nm, poly in polys.items():
        pts = [[x, y, z] for x, y in poly for z in (z0, z1)]
        _hull(A, P + "/Col" + nm, pts, pm=pm, offset=0.0002); _hull(A, P + "/" + nm, pts, blue)
    for k, a in enumerate((75.0, 180.0, 285.0)):
        x, y = 0.0088 * math.cos(math.radians(a)), 0.0088 * math.sin(math.radians(a))
        pts = _box_pts((x - 0.0012, y - 0.0012, 0.0), (x + 0.0012, y + 0.0012, z0 + 0.0002))
        _hull(A, P + f"/ColFoot{k}", pts, pm=pm, offset=0.0002); _hull(A, P + f"/Foot{k}", pts, blue)
    A.box(P + "/Scratch", (0, -.0048, z1 + .00004), (.007, .00035, .00008), A.mat("ExposedNickel", (.73, .71, .64), .48, .65), .00002)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(P + "/Scratch")).MakeInvisible()
    A.box(P + "/MarkA", (-0.0030, 0.0, z1), (0.0012, 0.0075, 0.0002), white, .00005)      # a white H: neither hot nor cold is told
    A.box(P + "/MarkB", (-0.0012, 0.0, z1), (0.0030, 0.0012, 0.0002), white, .00005)


def add_washer(A, name, xyz, yaw, r_in, t, look, pmat, mu):
    P = PARTS[name]; prim = S._rigid(A, P, xyz, yaw, WASHER_MASS)
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateEnableSpeculativeCCDAttr(True)
    _inertia(prim, 5e-7, 9e-7, t / 2)
    _ring(A, P + "/Col", r_in, WASHER_RO, 0.0, t, A.pmat(pmat, mu, mu - .05, "min" if mu < .5 else None), 20, 0.0002)
    _tube(A, P + "/Vis", WASHER_RO, r_in, 0.0, t, look, 64)


def _open_box(A, P, xy, inner, wall, h, floor, look, pm):
    IX, IY = inner; W = wall; A.xform(P, (*xy, BT))
    for nm, c, sz in (("Floor", (0, 0, floor / 2), (IX + 2 * W, IY + 2 * W, floor)),
                      ("WallXm", (-(IX + W) / 2, 0, h / 2), (W, IY + 2 * W, h)), ("WallXp", ((IX + W) / 2, 0, h / 2), (W, IY + 2 * W, h)),
                      ("WallYm", (0, -(IY + W) / 2, h / 2), (IX, W, h)), ("WallYp", (0, (IY + W) / 2, h / 2), (IX, W, h))):
        A.box(P + "/" + nm, c, sz, look, .001); A.collider_box(P + "/Col" + nm, c, sz, pm, .0005)


def add_beside(A, spec):
    """The parts dish, the scrap bin and the holder (a tube on a plate) with the new washer: all static."""
    pm = A.pmat("dish_pp", .5, .45)
    _open_box(A, ROOT + "/Dish", spec["dish"]["center_xy"], DISH_IN, DISH_W, DISH_H, DISH_FLOOR, A.mat("DishTeal", (.10, .42, .45), .45), pm)
    _open_box(A, ROOT + "/Bin", spec["bin"]["center_xy"], BIN_IN, 0.004, BIN_H + BIN_FLOOR, BIN_FLOOR, A.mat("BinGrey", (.28, .29, .31), .6), pm)
    P = ROOT + "/Holder"; A.xform(P, (*spec["holder"]["center_xy"], BT)); look = A.mat("HolderWhite", (.88, .88, .85), .5)
    A.box(P + "/Plate", (0, 0, 0.003), (0.070, 0.070, 0.006), look, .002); A.collider_box(P + "/PlateCol", (0, 0, 0.003), (0.070, 0.070, 0.006), pm, .0005)
    _ring(A, P + "/TubeCol", SEAT_RI, HOLDER_R, 0.006, HOLDER_H, pm); _tube(A, P + "/Tube", HOLDER_R, SEAT_RI, 0.006, HOLDER_H, look)


# ----------------------------------------------------------------------------------------------- the declared world joints
def _world_joint(stage, kind, path, part, pos, quat, brk=None, brk_t=None):
    k = kind.Define(stage, path)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); k.CreateLocalRot0Attr(quat)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    if brk is not None:
        k.CreateBreakForceAttr(float(brk)); k.CreateBreakTorqueAttr(float(brk_t))
    k.CreateExcludeFromArticulationAttr(True); k.CreateCollisionEnabledAttr(True); k.CreateJointEnabledAttr(True)
    return k


def _washer_stick(stage, xy):
    # The seat takes compression. The stop permits free lateral motion and tilt.
    k = _world_joint(stage, UsdPhysics.Joint, M + "WasherStick", "old_washer", (*xy, SEAT_Z), _q(0))
    limit = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "transZ")
    limit.CreateLowAttr(-.010); limit.CreateHighAttr(.0002)


SNAP_TRAVEL = .0002  # axial play of the snap lip


def _cap_snap(stage, path, force_N):
    """Hold the disc square in the handle with axial compliance and a travel stop."""
    joint = UsdPhysics.Joint.Define(stage, path)
    joint.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["handle"])])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(PARTS["cap"])])
    joint.CreateLocalPos0Attr(Gf.Vec3f(0, 0, CAP_Z))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0))
    joint.CreateExcludeFromArticulationAttr(True)
    joint.CreateCollisionEnabledAttr(True)
    for axis in ("rotX", "rotY"):
        limit = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), axis)
        limit.CreateLowAttr(1.0); limit.CreateHighAttr(-1.0)
    stop = UsdPhysics.LimitAPI.Apply(joint.GetPrim(), "transZ")
    stop.CreateLowAttr(-.010); stop.CreateHighAttr(SNAP_TRAVEL)
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "transZ")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(2 * force_N / SNAP_TRAVEL)
    drive.CreateDampingAttr(12.0)
    drive.CreateTargetPositionAttr(0.0)
    drive.CreateMaxForceAttr(force_N)


def _spline_fit(stage, path, pos, quat, force_N):
    """The handle's fit on the spindle: the splines lock it against turning; along the spindle (the hidden force) and across it
    (it rocks stiffly) Coulomb friction, i.e. saturated velocity-0 drives. No such drive about the spindle: the screw's friction
    acts within the articulation, and a drive that forgets where it was let the handle turn along with its screw."""
    k = _world_joint(stage, UsdPhysics.Joint, path, "handle", pos, quat)
    for axis, damp, cap in (("transZ", 1.0e5, force_N), ("rotX", 1.0e2, 0.3), ("rotY", 1.0e2, 0.3)):
        d = UsdPhysics.DriveAPI.Apply(k.GetPrim(), axis)
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(damp); d.CreateTargetVelocityAttr(0.0)
        d.CreateMaxForceAttr(float(cap))
    la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "rotZ"); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)     # low > high: locked


def post_build(H, spec):
    st = H["stage"]; tx, ty = spec["tap"]["axis_xy"]; h = spec["handle"]; w = spec["old_washer"]
    _world_joint(st, UsdPhysics.FixedJoint, M + "Thread_0", "headgear", (tx, ty, LAND_Z + 0.0001), _q(0.0), 1e6, 1e6)
    _world_joint(st, UsdPhysics.FixedJoint, M + "HandleClamp_0", "handle", (tx, ty, HOME_Z + 0.0002), _q(h["yaw_deg"]), 1e6, 1e6)
    _spline_fit(st, M + "SplineFit_0", (tx, ty, HOME_Z + 0.0002), _q(h["yaw_deg"]), h["pull_off_N"])
    _cap_snap(st, M + "CapSnap_0", spec["cap"]["snap_out_N"])
    _washer_stick(st, w["center_xy"])
    return {"joints": [M + n for n in ("Thread_0", "HandleClamp_0", "SplineFit_0", "CapSnap_0", "WasherStick", "ORingGuide")]}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("BathA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1500., 5200.), ("BathB", (0.9, 0.3, 2.9), (1.2, 0.3), 1300., 5200.),
                                 ("KeyFront", (1.4, -1.1, 2.0), (1.0, 0.8), 620., 5400.), ("TaskLamp", (0.50, -0.02, 1.55), (0.30, 0.20), 300., 5000.)],
                             (0.48, 0.05, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if p.startswith(SEAL + "/"): return "o_ring"
    if ROOT + "/Tap/SeatCol" in p: return "seat"
    for key, nm in (("/Tap/", "tap_body"), ("/Dish/", "dish"), ("/Bin/", "scrap_bin"), ("/Holder/", "washer_holder"), ("/Bench/", "counter")):
        if ROOT + key in p: return nm
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


# The stock and printed left/right fingers share a display name in the trace. Use
# the collider paths from the same PhysX report to preserve their separate net pushes.
def _sample_tool_loads(env):
    tick = env.world.current_time_step_index
    st = _state(env)
    if st.get("contact_tick") == tick:
        return
    last_tick = st.get("contact_tick")
    st["contact_tick"] = tick
    headers, data, friction = env.sim_if.get_full_contact_report()
    cache = st.setdefault("colliders", {})
    cap_impulses = st.setdefault("cap_impulses", {})
    axial = {"cap": 0.0, "old_washer": 0.0}
    for h in headers:
        if not h.num_contact_data:
            continue
        pair = []
        for collider in (h.collider0, h.collider1):
            if collider not in cache:
                path = str(PhysicsSchemaTools.intToSdfPath(collider))
                jaw = next((j for j in ("leftfinger", "rightfinger") if "/panda_" + j + "/" in path), "")
                cache[collider] = (env.name_of(path), jaw)
            pair.append(cache[collider])
        (a, _), (b, _) = pair
        start = h.contact_data_offset
        contacts = range(start, start + h.num_contact_data)
        if a in axial:
            part, (name, jaw), sign = a, pair[1], 1
        elif b in axial:
            part, (name, jaw), sign = b, pair[0], -1
        else:
            continue
        if not name.startswith(("tool:", "robot:")):
            continue
        normal = np.zeros(3)
        for i in contacts:
            v = data[i].impulse
            normal += (v[0], v[1], v[2])
        normal *= sign
        axial[part] += normal[2]
        # PhysX reports friction separately from the normal impulse. Some
        # shape pairs have no reported friction anchors.
        first = h.friction_anchors_offset
        end = first + h.num_friction_anchors_data
        if end <= len(friction):
            axial[part] += sign * sum(friction[i].impulse[2] for i in range(first, end))
        if part == "cap":
            material = env.printed.get(name.removeprefix("tool:"), {}).get("material", "hard")
            net = cap_impulses.setdefault((material == "TPU95A", name, jaw), np.zeros(3))
            net += normal
    # World Z is the tap axis. Neither the support reaction nor transverse
    # loads contribute to the tool's upward pull.
    # The pull must overcome the disc's weight. Average two physics steps
    # to suppress a single solver spike when the tool unloads.
    pull = axial["cap"] / PHYS_DT
    prior = st.get("cap_pull", 0.) if last_tick == tick - 1 else 0.
    st["cap_pull"] = pull
    resistance = env.spec["cap"]["snap_out_N"] + 9.81 * CAP_MASS
    if st["snap"] and pull > resistance and (prior + pull) * .5 > resistance:
        _switch(env, "snap", None, "the cap has snapped out")
    if st["stick"] and axial["old_washer"] > PHYS_DT * env.spec["old_washer"]["stick_N"]:
        _switch(env, "stick", None, "the worn washer has lifted free")


def on_contact_wants(n0, n1):
    return (n0 in ("cap", "old_washer") or n1 in ("cap", "old_washer")) and any(
        n.startswith(("tool:", "robot:")) for n in (n0, n1))


def _cap_iterations(env, n):
    if getattr(env, "_cap_iters", CAP_ITERS) != n:
        PhysxSchema.PhysxRigidBodyAPI(env.stage.GetPrimAtPath(PARTS["cap"])).GetSolverPositionIterationCountAttr().Set(n); env._cap_iters = n


def on_contact(env, n0, n1, points, friction=()):
    """The push of the robot down on the cap's top face (normal impulses there), summed between two trace rows."""
    _sample_tool_loads(env)
    if "cap" not in (n0, n1):
        return
    env._cap_touched = 0; _cap_iterations(env, CAP_ITERS_PRESSED)
    s = env.part_state("cap")
    top = float(s["pos"][2]) + CAP_FEET + CAP_T
    env._cap_push = getattr(env, "_cap_push", 0.0) + sum(abs(float(i[2])) for p, i in points if float(p[2]) > top - 0.0010)   # its rim, if the handle leans


def on_axis(env, part, z0):
    """A part against its place on the tap's axis: how far up (m), off the axis (m) and tilted (deg) it is."""
    s = env.part_state(part); p = s["pos"]; R = _R(s["quat_wxyz"]); tx, ty = env.spec["tap"]["axis_xy"]
    return float(p[2]) - z0, math.hypot(p[0] - tx, p[1] - ty), math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def cap_in_recess(env):
    """The cap against its place in the handle's recess: up (m), off the middle (m), tilted (deg), all in the handle's frame."""
    h, c = env.part_state("handle"), env.part_state("cap"); Rh = _R(h["quat_wxyz"])
    d = Rh.T @ (np.array(c["pos"], float) - np.array(h["pos"], float)); R = Rh.T @ _R(c["quat_wxyz"])
    return float(d[2]) - CAP_Z, math.hypot(d[0], d[1]), math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _state(env):
    st = getattr(env, "_tap", None)
    if st is None:
        st = env._tap = {"turn": {"nut": 0.0, "screw": 0.0}, "prev": {}, "n": 1, "changes": [], "thread": M + "Thread_0", "hg_lifted": False, "caught_at": None, "hu": 0.0, "rest_rows": 0, "hg_yaw": 0.0, "hg_back": 0.0,
                         "clamp": M + "HandleClamp_0", "clamp_off": False, "screw_in": False, "fit": M + "SplineFit_0", "snap": M + "CapSnap_0",
                         "stick": M + "WasherStick", "cap_out": False, "push_rows": 0}
    return st


def _turned(env, link, root):
    """A captive fastener's turn in its part since the start (deg, counter-clockwise +), unwrapped from the two links' poses."""
    st = _state(env); a = _yaw(_R(env.part_state(root)["quat_wxyz"]).T @ _R(env.part_state(link)["quat_wxyz"]))
    p = st["prev"].get(link, a); st["turn"][link] += (a - p + 180.0) % 360.0 - 180.0; st["prev"][link] = a
    return st["turn"][link]


def _switch(env, key, path, what):
    """Disable st[key]'s joint (path None) or note the new one at path."""
    st = _state(env); old = st[key]
    if path is None:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(old)).GetJointEnabledAttr().Set(False)
    st[key] = path; st["changes"].append({"joint": path or old, "change": what, "t": round(float(env.world.current_time), 4)})
    env.event("mechanism", joint=(path or old).split("/")[-1], label=what)


def _new_joint_at(env, part):
    st = _state(env); s = env.part_state(part); st["n"] += 1
    return st["n"], s["pos"], Gf.Quatf(*map(float, s["quat_wxyz"]))


def _seal(env, st, up, off, yaw):
    """Unwrap actual barrel rotation. The lip advances under load by at most
    1 mm per 4 degrees, losing unused rotation as it unloads. The spring can
    compress before it rolls, so the wrist feels increasing resistance."""
    spec = env.spec["seal"]
    entry = spec["travel_m"]
    previous_up, previous_yaw = st.get("seal_pose", (up, yaw))
    st["seal_pose"] = up, yaw
    turn = abs((yaw - previous_yaw + 180) % 360 - 180)
    if "seal_drive" not in st:
        joint = UsdPhysics.PrismaticJoint(env.stage.GetPrimAtPath(SEAL_JOINT))
        st["seal_drive"] = UsdPhysics.DriveAPI(joint.GetPrim(), "linear").GetTargetPositionAttr()
        st["seal_stop"] = joint.GetLowerLimitAttr()
        st["seal_rest"] = SEAL_PARK
        st["seal_history"] = [0.0, 0.0]
    rest = st["seal_rest"]
    # A refit starts after the barrel has actually left the bore. The original
    # thread may still re-catch on a reversed socket stroke before extraction.
    if not st["thread"] and (up > BARREL_L or off > BORE_R):
        st["seal_refit"] = True
    active = st.get("seal_refit") and not st.get("seal_cut")
    net = env.contact_tick.get("headgear|o_ring", {}).get("net", (0., 0., 0.))
    force = float(np.linalg.norm(net)) / ROW_STEPS
    if active:
        if rest == SEAL_PARK or up > entry or off > BORE_R:
            rest = entry
        # The central opening clears the entire washer bore. Rotation in air
        # cannot buy travel for a later push.
        slide = (spec["sliding_N"] + .05 * 9.81) / SEAL_K
        if force > 0 and off < BORE_R:
            rest = min(entry, max(rest, up))
            rest -= min(turn / 4000, max(0., rest - up - slide))
    load = 0.0
    if active and rest != SEAL_PARK and turn < 4000 * max(.000001, previous_up - up):
        load = force
    history = st["seal_history"]
    if not st.get("seal_cut") and sorted([*history, load])[1] > 20:
        st["seal_cut"] = True
        env.event("damage", label="the cartridge O-ring was cut")
    history[:] = [history[-1], load]
    if st.get("seal_cut") or st["thread"] or (up < .00035 and rest != SEAL_PARK and rest <= up + .0008):
        st["seal_refit"] = False
        rest = SEAL_PARK
    if rest != st["seal_rest"]:
        st["seal_drive"].Set(rest)
        st["seal_stop"].Set(max(SEAL_PARK - .0005, rest - spec["straight_N"] / SEAL_K))
        st["seal_rest"] = rest
    return load, force


def extra_state(env):
    """30 Hz: the turns, heights and holds verify.py reads; it switches the declared joints and logs an event for each."""
    st = _state(env); sp = env.spec; stage = env.stage
    nut = sp["headgear"]["loosen_sign"] * _turned(env, "nut", "headgear"); screw = _turned(env, "screw", "handle")
    hu, ho, ht = on_axis(env, "headgear", LAND_Z); du, do, dt = on_axis(env, "handle", HOME_Z); cu, co, ct = cap_in_recess(env)
    # the headgear's thread; loose, the whole headgear turns with a tool on its nut: hg_back = how far it has been turned back
    yaw = sp["headgear"]["loosen_sign"] * _yaw(_R(env.part_state("headgear")["quat_wxyz"]))
    st["hg_back"] = max(0.0, st["hg_back"] - ((yaw - st["hg_yaw"] + 180.0) % 360.0 - 180.0)); st["hg_yaw"] = yaw
    if st["thread"]:
        if nut >= (LOOSE_DEG if st["caught_at"] is None else max(LOOSE_DEG, st["caught_at"] + 45.0)):
            _switch(env, "thread", None, "the nut is two turns loose: the headgear is free"); st["hg_lifted"] = False; st["hg_back"] = 0.0
    else:
        st["hg_lifted"] = st["hg_lifted"] or hu > 0.005 or st["hg_back"] > 45.0
        still = abs(hu - st["hu"]) < 0.00002; st["hu"] = hu             # it must have come to rest there, for 0.3 s
        st["rest_rows"] = st["rest_rows"] + 1 if st["hg_lifted"] and still and abs(hu) < 0.0004 and ho < 0.0010 and ht < 0.6 else 0
        if st["rest_rows"] >= 10:
            n, p, q = _new_joint_at(env, "headgear"); path = f"{M}Thread_{n}"
            _world_joint(stage, UsdPhysics.FixedJoint, path, "headgear", p, q, 1e6, 1e6); st["caught_at"] = nut
            _switch(env, "thread", path, "the headgear stands on its landing: its thread has caught")
    seal_load, seal_force = _seal(env, st, hu, ho, yaw)
    cap_forces = [0.0, 0.0]
    for (soft, _, _jaw), impulse in st.get("cap_impulses", {}).items():
        cap_forces[soft] += float(np.linalg.norm(impulse)) / (ROW_STEPS * PHYS_DT)
    if "cap_impulses" in st:
        st["cap_impulses"].clear()
    for soft, limit in ((False, 15.0), (True, 60.0)):
        history = st.setdefault(("chrome_history", soft), [0., 0.])
        load = cap_forces[soft]
        if not st.get("scratched") and sorted([*history, load])[1] > limit:
            st["scratched"] = True
            UsdGeom.Imageable(stage.GetPrimAtPath(PARTS["cap"] + "/Scratch")).MakeVisible()
            env.event("damage", label="the cap chrome was scratched")
        history[:] = [history[-1], load]
    # the handle: its screw's clamp and its fit on the splines
    on = -0.0010 < du <= FIT_LEN + 0.0005 and do <= 0.0030             # on the splines, however it leans in its play
    home = abs(du) < 0.0006 and do < 0.0020 and dt < 3.0
    st["screw_in"] = on and (st["screw_in"] or screw >= LOOSE_DEG / 2)  # turned in before the handle is on, it grips nothing
    if st["clamp"]:
        if screw >= LOOSE_DEG:
            _switch(env, "clamp", None, "the handle's screw is out of the spindle"); st["clamp_off"] = True
    elif home and st["thread"] and st["screw_in"] and screw <= TIGHT_DEG:
        n, p, q = _new_joint_at(env, "handle"); path = f"{M}HandleClamp_{n}"
        _world_joint(stage, UsdPhysics.FixedJoint, path, "handle", p, q, 1e6, 1e6)
        _switch(env, "clamp", path, "the handle's screw is at its seat")
    if st["fit"] and not on:
        _switch(env, "fit", None, "the handle is off its splines")
    elif not st["fit"] and -0.0006 < du < FIT_LEN and do < 0.0020 and dt < 4.0 and st["thread"]:
        n, p, q = _new_joint_at(env, "handle"); path = f"{M}SplineFit_{n}"
        _spline_fit(stage, path, p, q, sp["handle"]["press_on_N"]); _switch(env, "fit", path, "the handle is on its splines")
    # the cap's snap
    push = getattr(env, "_cap_push", 0.0) / (ROW_STEPS * PHYS_DT); env._cap_push = 0.0
    env._cap_touched = getattr(env, "_cap_touched", 0) + 1             # rows since the robot last touched it
    if env._cap_touched > 15: _cap_iterations(env, CAP_ITERS)
    out = cu > 0.0010 or co > 0.002
    st["cap_out"] = st["cap_out"] or out
    if not st["snap"]:
        flush = abs(cu) < 0.0005 and co < 0.0020 and ct < 3.0 and st["clamp"]      # down on the recess's floor
        st["push_rows"] = st["push_rows"] + 1 if flush and push >= sp["cap"]["snap_in_N"] else 0
        if st["push_rows"] >= 3:
            st["n"] += 1; path = M + "CapSnap_" + str(st["n"])
            _cap_snap(stage, path, sp["cap"]["snap_out_N"]); _switch(env, "snap", path, "the cap has snapped in")
    r = lambda v, k=3: round(float(v), k)   # noqa: E731
    return {"seal_contact_N": seal_force, "seal_straight_push_N": seal_load, "seal_cut": bool(st.get("seal_cut")),
            "cap_hard_N": cap_forces[0], "cap_soft_N": cap_forces[1], "nut_loose_deg": r(nut, 2), "thread_holds": bool(st["thread"]), "screw_loose_deg": r(screw, 2), "clamp_holds": bool(st["clamp"]), "clamp_was_off": st["clamp_off"],
            "fit_holds": bool(st["fit"]), "snap_holds": bool(st["snap"]), "cap_was_out": st["cap_out"], "cap_push_N": r(push, 2),
            "headgear_up_mm": r(1000 * hu), "headgear_off_mm": r(1000 * ho), "headgear_tilt_deg": r(ht), "handle_up_mm": r(1000 * du), "handle_off_mm": r(1000 * do),
            "handle_tilt_deg": r(dt), "cap_up_mm": r(1000 * cu), "cap_off_mm": r(1000 * co), "cap_tilt_deg": r(ct),
            "wrist_N": r(np.linalg.norm(env.wrist_wrench()[0])), "cap_iterations": getattr(env, "_cap_iters", CAP_ITERS)}


def hud(env):
    st = getattr(env, "_tap", None)
    return "" if st is None else f"Measured: headgear nut {env.spec['headgear']['loosen_sign'] * st['turn']['nut']:.0f} deg loose; handle screw {st['turn']['screw']:.0f} deg loose"


def privileged_observation(env):
    sp = env.spec; st = _state(env); objs = {}
    for k in PARTS:
        s = env.part_state(k)
        objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(_yaw(_R(s["quat_wxyz"])), 3)}
    objs["cap"].update(diameter_m=2 * CAP_R, height_m=CAP_FEET + CAP_T, plate_m=CAP_T, gap_under_m=CAP_FEET, notch_from_m=NOTCH_X, notch_width_m=NOTCH_W,
                       note="pos = the middle of its feet's undersides; a disc plate_m thick stands on three feet gap_under_m tall; the notch runs from "
                            "notch_from_m out to its rim along yaw_deg; how hard it snaps is not reported")
    objs["handle"].update(height_m=HANDLE_H, hub_diameter_m=2 * HUB_R, arm_reach_m=ARM_L, arm_width_m=ARM_W, arm_z_m=[ARM_Z0, ARM_Z1], well_diameter_m=2 * WELL_R,
                          cap_recess_floor_m=round(CAP_Z, 5), mass_kg=HANDLE_MASS, note="pos = the middle of its underside; arms at yaw_deg + 0, 90, 180, 270; how hard it sits on the splines is not reported")
    objs["screw"].update(head_diameter_m=2 * HEAD_R, slot_width_m=SLOT_W, slot_depth_m=SLOT_D, turned_deg=round(st["turn"]["screw"], 2),
                         note="pos = the middle of its head's top; its slot runs along yaw_deg + 90; turned_deg = its turn in the handle since the start, counter-clockwise +")
    objs["headgear"].update(barrel_diameter_m=2 * BARREL_R, barrel_length_m=BARREL_L, collar_diameter_m=2 * COLLAR_R, spindle_diameter_m=2 * SPINDLE_R,
                            spindle_top_m=SPINDLE_TOP, mass_kg=HG_MASS + NUT_MASS, note="pos = the axis at its collar's underside")
    objs["nut"].update(af_m=NUT_AF, height_m=NUT_H, turned_deg=round(st["turn"]["nut"], 2),
                       note="pos = the middle of its underside; two flats stand perpendicular to yaw_deg; turned_deg = its turn on the headgear since the start, "
                            "counter-clockwise +; which way it loosens and how hard it turns are not reported")
    for k, ri, t in (("old_washer", OLD_RI, OLD_T), ("new_washer", NEW_RI, NEW_T)):
        objs[k].update(outer_diameter_m=2 * WASHER_RO, hole_diameter_m=2 * ri, thickness_m=t, note="pos = the middle of its underside")
    fx = {"tap": {**sp["tap"], "seat_ring_diameters_m": [2 * SEAT_RI, 2 * SEAT_RO], "bore_diameter_m": 2 * BORE_R, "collar_inner_diameter_m": 2 * RECESS_R,
                  "body_diameter_m": 2 * BODY_R, "passage_depth_m": PASSAGE, "handle_home_z": sp["handle"]["home_z"], "cap_home_z": sp["cap"]["home_z"],
                  "note": "rim_z = the top of the collar round the nut; landing_z = the bore's mouth, where the headgear's collar lands; seat_z = the edge of the "
                          "raised seat ring; inside the ring the passage is passage_depth_m deep"},
          "dish": sp["dish"], "scrap_bin": sp["bin"], "washer_holder": sp["holder"], "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "No pose writes to parts."}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The bathroom's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "tap_side": ((0.72, -0.22, BT + 0.20), (0.50, 0.05, BT + 0.09), 32.0),
        "tap_top": ((0.53, 0.02, BT + 0.52), (0.50, 0.05, BT + 0.09), 34.0),          # from above, into the well and the bore
        "dish": ((0.62, -0.46, BT + 0.40), (0.47, -0.215, BT), 28.0),
        "bin_and_washer": ((0.68, 0.52, BT + 0.38), (0.44, 0.30, BT), 26.0),
    }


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
                                  "(once per design, 60 s charged to the episode clock, at most 6 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]
