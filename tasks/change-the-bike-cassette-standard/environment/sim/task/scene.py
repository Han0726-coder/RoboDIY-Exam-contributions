"""Scene module of the RoboDIY Exam task change-the-bike-cassette.

Change the two smallest sprockets of a bicycle's rear hub: axle cap off, lock ring off, worn smallest sprocket off, spacer
off, worn second sprocket off; then the new second sprocket, the spacer and the new smallest sprocket on, pressed flat, the
lock ring screwed back to its seat and the cap pushed home.

A hobby room. On the workbench the hub is clamped upright, its splined body pointing up. Heights in mm above the seat (the
shoulder the second sprocket lies on, 60 mm above the bench): second sprocket 0-3 (52 across), spacer 3-4.5 (36 across),
smallest sprocket 4.5-7.5 (42 across), lock ring 7.5-11 (31 across, six notches on its inside, 18 across between them), the
splined body to 7.1, the axle (10 across) to 41, the axle cap (20 across) 36-46. The splined body has one wide groove, where
the wide tooth of a sprocket's bore goes, and two narrower ones a quarter turn either side of it, which stay empty.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a part can
touch is a real PhysX collider; the sprockets' teeth are visual (their colliders end in a circle at the tooth tips); the room
around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * lock ring: a floating articulation: a thread link without colliders (the root) and the ring on a revolute joint with a
    Coulomb friction torque (hidden), a stop at the seat and no way past it. A fixed joint world -> thread link stands for the
    engaged thread: the hook disables it when the ring has been loosened 540 deg, and makes it again when the ring, lifted off
    in between, lies at its seat height again, either face up. The ring does not climb as it turns;
  * tight fits (each sprocket on the splines, either face up, the cap on the axle): a D6 joint world -> part, all axes free, with a
    velocity-0 drive along the axle capped at the hidden force, small ones against turning and rocking; it exists only while the
    part is within a millimetre or so of its seat (the cap: 4 mm), either way. The cap cannot tilt more than 2 deg in it;
  * the old grease under the spacer: a breakable D6 joint world -> spacer that resists only lifting (hidden force).
Measured, not simulated: the robot's force on a sprocket's teeth (outside its root circle) and on the spacer.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "change-the-bike-cassette"
TITLE = "Bicycle hub: lock ring, worn sprockets and spacer"
GOAL = ("Change the two worn sprockets of the bicycle hub: take the axle cap, the lock ring, both sprockets and the spacer off, fit "
        "the new sprockets with the spacer between them, and put the lock ring and the cap back.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 97000
FOOTER = ("Tool change and 3D print = assumed black-box service · lock ring thread, tight fits, grease = declared joints (forces "
          "hidden) · load on teeth and spacer measured")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: cap fit, lock ring torque, how hard each sprocket and the spacer sit."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.72, 1.48), (0.44, 0.02, 0.86), 34.0)
PIP_OFF = (0.12, -0.15, 0.12)
PIP_FOCAL = 45.0
RING_ART = ROOT + "/Mech/LockRing"
PARTS = {"cap": ROOT + "/Cap", "lock_ring": RING_ART + "/Ring", "ring_thread": RING_ART + "/Thread",
         "old_small": ROOT + "/OldSmall", "spacer": ROOT + "/Spacer", "old_second": ROOT + "/OldSecond",
         "new_second": ROOT + "/NewSecond", "new_small": ROOT + "/NewSmall"}
SPROCKETS = ("old_small", "old_second", "new_second", "new_small")
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
TURN_J, THREAD_J, GREASE_J, FIT_J = RING_ART + "/Turn", ROOT + "/Mech/RingThread", ROOT + "/Mech/SpacerGrease", ROOT + "/Mech/Fit"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True
IK_SMOOTH = True
PHYS_DT = 1.0 / 240.0

# ---- the hub (heights above the seat)
SEAT_Z = BT + 0.060
HUB_R, CORE_R, HUB_TOP, HUB_BOT = 0.0135, 0.0094, 0.0071, -0.0045   # spline tips, groove bottoms, top, bottom of the grooves
GROOVE_W, SIDE_W, HUB_CH = 0.0090, 0.0065, 0.0008                   # the wide groove, the two empty ones, the splines' lead-in
SHOULDER_R = 0.0154
AXLE_R, AXLE_TOP = 0.0050, 0.0410
# ---- the sprockets (their frame: z = 0 at the underside, x towards the wide tooth)
SPR_T, BORE_R, KEY_W, KEY_R = 0.0030, 0.0139, 0.0080, 0.0106
SMALL = {"tip": 0.0210, "root": 0.0185, "teeth": 13, "hub": 0.0162, "mass": 0.10, "inertia": (1.7e-5, 1.7e-5, 3.2e-5)}
SECOND = {"tip": 0.0260, "root": 0.0240, "teeth": 16, "hub": 0.0154, "mass": 0.14, "inertia": (3.1e-5, 3.1e-5, 6.1e-5)}
RIM_R, SPOKE_W = 0.0233, 0.0080               # the second sprocket's four windows end here; the spokes between them
# ---- spacer, lock ring, axle cap
SPACER_RI, SPACER_RO, SPACER_T, SPACER_MASS = 0.0142, 0.0180, 0.0015, 0.020
RING_RI, RING_RN, RING_RO, RING_H, NOTCH_W, RING_MASS = 0.0090, 0.0115, 0.0155, 0.0035, 0.0050, 0.050
CAP_R, CAP_H, CAP_BORE, CAP_NECK, CAP_FLAT, CAP_MASS = 0.0100, 0.0100, 0.00525, 0.0062, 0.0080, 0.050
CAP_SLOT = (0.0025, 0.0050)                   # the slot round the cap: from, to (at the neck; it opens towards the outside)
Z_SECOND, Z_SPACER, Z_SMALL, Z_RING, Z_CAP = 0.0, 0.0030, 0.0045, 0.0075, 0.0360
FIT_LEN, CAP_FIT_LEN = 0.0015, 0.0040         # a tight fit acts within this height of the seat
CAP_FIT_TILT = 2.0                            # deg; the axle in the cap's bore: a cap pressed off its middle must not jam crooked
THREAD_LAT, THREAD_UP, THREAD_UP_FALLING = 0.0012, 0.00033, 0.00025       # the thread takes a ring this near its place; the last: one still coming down
THREAD_SLACK_DEG = 20.0                       # turned back this far from where the thread took it, the ring is off again
LOOSE_DEG, LIMIT_DEG = 540.0, 1080.0
TOOTH_LIMIT_N, SPACER_LIMIT_N = 40.0, 15.0
MAX_CONTACT_N = 150.0                         # the most one contact point on a part carries (a solver bound against spikes)
# ---- beside the hub
MAT = (0.150, 0.230, 0.002)
POST_R, POST_H, PEG_R, PEG_H = 0.0152, 0.012, 0.0132, 0.0030        # the spacer's post on the mat
TRAY, STUB_RI, STUB_RO, STUB_H = (0.080, 0.150, 0.008), 0.0144, 0.0170, 0.010
BIN_IN, BIN_WALL, BIN_H, BIN_FLOOR = (0.130, 0.110), 0.004, 0.036, 0.004


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    hx, hy, hub_deg = 0.48 + j(0.015), 0.08 + j(0.020), j(60.0)
    notch = float(rng.uniform(0.0, 60.0))
    tx, ty = 0.36 + j(0.012), -0.21 + j(0.012)
    yaw2, yaw1 = j(60.0), j(60.0)
    mx, my = 0.57 + j(0.010), -0.20 + j(0.010)
    bx, by = 0.42 + j(0.012), 0.32 + j(0.012)
    cap_off, cap_on = float(rng.uniform(28.0, 40.0)), float(rng.uniform(10.0, 18.0))              # hidden from here on
    torque = float(rng.uniform(0.8, 1.4))
    off1, off2 = float(rng.uniform(24.0, 34.0)), float(rng.uniform(24.0, 34.0))
    on2, on1 = float(rng.uniform(25.0, 35.0)), float(rng.uniform(25.0, 35.0))
    grease = float(rng.uniform(3.5, 5.0))
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(SEAT_Z + Z_CAP + CAP_H + 0.03, 5),
        "hub": {"center_xy": r5([hx, hy]), "seat_z": SEAT_Z, "yaw_deg": round(hub_deg, 3), "top_z": round(SEAT_Z + HUB_TOP, 5),
                "axle_top_z": round(SEAT_Z + AXLE_TOP, 5), "axle_r": AXLE_R, "spline_r": HUB_R},
        "heights": {"second": Z_SECOND, "spacer": Z_SPACER, "small": Z_SMALL, "lock_ring": Z_RING, "cap": Z_CAP},
        "sizes": {"sprocket_t": SPR_T, "small_tip_r": SMALL["tip"], "small_root_r": SMALL["root"], "second_tip_r": SECOND["tip"],
                  "second_root_r": SECOND["root"], "spacer_t": SPACER_T, "lock_ring_h": RING_H, "cap_h": CAP_H},
        "lock_ring": {"notch_deg": round(notch, 3), "friction_torque_Nm": round(torque, 4), "loose_deg": LOOSE_DEG},
        "fits": {"cap": {"off_N": round(cap_off, 3), "on_N": round(cap_on, 3)}, "old_small": {"off_N": round(off1, 3), "on_N": round(off1, 3)},
                 "old_second": {"off_N": round(off2, 3), "on_N": round(off2, 3)}, "new_second": {"off_N": round(on2, 3), "on_N": round(on2, 3)},
                 "new_small": {"off_N": round(on1, 3), "on_N": round(on1, 3)}},
        "spacer": {"grease_N": round(grease, 3)},
        "limits": {"teeth_N": TOOTH_LIMIT_N, "spacer_N": SPACER_LIMIT_N},
        "tray": {"center_xy": r5([tx, ty]), "stub_top_z": round(BT + TRAY[2] + STUB_H, 5), "second_xy": r5([tx, ty - 0.034]), "small_xy": r5([tx, ty + 0.034]),
                 "second_yaw_deg": round(yaw2, 3), "small_yaw_deg": round(yaw1, 3)},
        "mat": {"center_xy": r5([mx, my]), "size": list(MAT), "top_z": round(BT + MAT[2], 5), "post_xy": r5([mx, my + 0.075]), "post_top_z": round(BT + MAT[2] + POST_H, 5)},
        "bin": {"center_xy": r5([bx, by]), "inner": list(BIN_IN), "floor_z": round(BT + BIN_FLOOR, 5), "rim_z": round(BT + BIN_H, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["fits.cap (pull off, push on)", "lock_ring.friction_torque_Nm", "fits.old_small.off_N", "fits.old_second.off_N",
                   "fits.new_second.on_N", "fits.new_small.on_N", "spacer.grease_N"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("RoomFloor", (.50, .38, .26), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    UsdGeom.Scope.Define(A.stage, ROOT + "/Mech")
    add_hub(A, spec)
    add_beside(A, spec)
    h = spec["hub"]; x, y = h["center_xy"]; yw = h["yaw_deg"]; t = spec["tray"]
    add_sprocket(A, "old_second", SECOND, (x, y, SEAT_Z + Z_SECOND + 0.00002), yw, True)
    add_spacer(A, (x, y, SEAT_Z + Z_SPACER + 0.00004), yw)
    add_sprocket(A, "old_small", SMALL, (x, y, SEAT_Z + Z_SMALL + 0.00006), yw, True)
    add_lock_ring(A, spec)
    add_cap(A, (x, y, SEAT_Z + Z_CAP), yw)
    add_sprocket(A, "new_second", SECOND, (*t["second_xy"], t["stub_top_z"] + 0.0001), t["second_yaw_deg"], False)
    add_sprocket(A, "new_small", SMALL, (*t["small_xy"], t["stub_top_z"] + 0.0001), t["small_yaw_deg"], False)
    return info


# ----------------------------------------------------------------------------------------------------------- the room
def _wheel(A, path, c, r, mat_tire, mat_rim, n=48):
    """A bicycle wheel in the plane x = const (visual): tyre, rim and spokes."""
    for nm_, r0, r1, w, m in (("Tyre", r - 0.030, r, 0.034, mat_tire), ("Rim", r - 0.048, r - 0.030, 0.022, mat_rim), ("Hub", 0.0, 0.028, 0.06, mat_rim)):
        pts, faces = [], []
        for k in range(n):
            a = 2 * math.pi * k / n
            for rr in (r0, r1):
                for s in (-1, 1):
                    pts.append([c[0] + s * w / 2, c[1] + rr * math.cos(a), c[2] + rr * math.sin(a)])
        for k in range(n):
            p, q = 4 * k, 4 * ((k + 1) % n)
            faces += [[p, q, q + 1, p + 1], [p + 3, q + 3, q + 2, p + 2], [p + 2, q + 2, q, p], [p + 1, q + 1, q + 3, p + 3]]
        A.mesh(path + "/" + nm_, pts, faces, m, double=True)
    for k in range(16):
        a = 2 * math.pi * k / 16
        A.curve(path + f"/Spoke{k:02d}", [tuple(c), (c[0], c[1] + (r - 0.045) * math.cos(a), c[2] + (r - 0.045) * math.sin(a))], 0.003, mat_rim)


def add_backdrop(A, spec):
    """Visual-only hobby room: board floor, painted walls, a pegboard with tools, a window, shelves with boxes and a bicycle without
    its rear wheel against the wall."""
    P = "/World/Room"
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("RoomFloor", (.50, .38, .26), .5), .001, 2.0)
    for k in range(12):
        A.box(P + f"/Seam{k:02d}", (0.2, -3.2 + 0.58 * k, 0.0002), (7.0, 0.004, 0.0004), A.mat("FloorSeam", (.33, .24, .16), .6), .0001)
    wall = S.textured(A, "RoomWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.95, .97, .92))
    A.box(P + "/BackWall", (-1.50, 0.0, 1.4), (0.12, 7.0, 2.8), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.2, 2.3, 1.4), (7.0, 0.12, 2.8), wall, .002, 3.0)
    peg = S.textured(A, "Pegboard", S.GENERATED + "/pegboard.png", rough=0.8)
    A.box(P + "/Pegboard", (-1.43, 0.15, 1.55), (0.012, 1.40, 0.90), peg, .002, 0.508)
    steel = A.mat("RoomToolSteel", (.60, .62, .65), .3, .9); red = A.mat("RoomRed", (.70, .10, .07), .45); black = A.mat("RoomBlack", (.04, .04, .045), .6)
    for k in range(7):                                                     # spanners and drivers on the pegboard
        L = 0.16 + 0.03 * (k % 4)
        A.box(P + f"/Tool{k}", (-1.415, -0.36 + 0.17 * k, 1.72 - L / 2), (0.010, 0.022, L), steel if k % 2 else red, .003)
        A.prism(P + f"/ToolHead{k}", (-1.415, -0.36 + 0.17 * k, 1.72), 0.024, 0.012, steel, 18, axis="X")
    A.box(P + "/Window", (0.30, 2.235, 1.55), (1.20, 0.01, 0.95), A.mat("WindowDay", (.75, .85, .95), .2, 0, emissive=(1.7, 1.9, 2.2)), .002)
    A.box(P + "/WindowFrame", (0.30, 2.232, 1.55), (1.30, 0.008, 1.05), A.mat("WindowFrame", (.95, .95, .93), .5), .002)
    wood = A.mat("ShelfPine", (.70, .54, .34), .6)
    for k in range(3):
        A.box(P + f"/Shelf{k}", (-1.28, 1.55, 0.55 + 0.45 * k), (0.30, 0.95, 0.025), wood, .003)
        for m in range(3):
            A.box(P + f"/Box{k}{m}", (-1.28, 1.24 + 0.30 * m, 0.55 + 0.45 * k + 0.095), (0.24, 0.22, 0.16), A.mat(f"Box{(k + m) % 3}", [(.62, .47, .30), (.20, .36, .55), (.30, .45, .30)][(k + m) % 3], .8), .004)
    frame = A.mat("BikeFrameBlue", (.05, .25, .50), .3, .4); x = -1.18              # the bicycle, along the wall
    _wheel(A, P + "/FrontWheel", (x, -1.85, 0.34), 0.34, black, steel)
    for nm_, a, b in (("Down", (-1.62, 0.78), (-1.12, 0.34)), ("Top", (-1.60, 0.88), (-1.02, 0.86)), ("Seat", (-1.12, 0.34), (-0.98, 0.98)), ("Chain", (-1.12, 0.34), (-0.70, 0.34)),
                      ("Stay", (-1.02, 0.86), (-0.70, 0.34)), ("Fork", (-1.60, 0.92), (-1.85, 0.34)), ("Stem", (-1.60, 0.92), (-1.55, 1.05))):
        A.curve(P + "/Bike" + nm_, [(x, a[0], a[1]), (x, b[0], b[1])], 0.034 if nm_ in ("Down", "Top", "Seat") else 0.022, frame)
    A.box(P + "/Saddle", (x, -0.95, 1.01), (0.13, 0.26, 0.05), black, .02)
    A.curve(P + "/Bars", [(x - 0.22, -1.52, 1.05), (x + 0.22, -1.52, 1.05)], 0.026, black)
    A.box(P + "/BikeStandLeg", (x, -0.70, 0.17), (0.05, 0.05, 0.34), black, .004)
    lamp = A.mat("RoomLamp", (.95, .95, .95), .3, 0, emissive=(9., 8.7, 8.))
    A.prism(P + "/CeilingLamp", (0.10, 0.0, 2.70), 0.22, 0.05, lamp, 32)
    return {"props": []}


def add_bench(A, spec):
    """A wooden workbench (x -0.34..0.80, y -0.50..0.72; the tool station stands beyond its -y end), the robot on a riser plate."""
    P = ROOT + "/Bench"; x0, x1, y0, y1 = -0.34, 0.80, -0.50, 0.72
    beech = A.mat("BenchBeech", (.66, .50, .32), .55); leg = A.mat("BenchLeg", (.52, .38, .24), .6)
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), beech, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_wood", .5, .45))
    for i in range(5):
        A.box(P + f"/Seam{i}", (cx, y0 + D * (i + 1) / 6, BT + 0.00005), (W - 0.01, 0.0012, 0.0002), leg, .00005)
    for i, (x, y) in enumerate(((x0 + .04, y0 + .04), (x1 - .04, y0 + .04), (x0 + .04, y1 - .04), (x1 - .04, y1 - .04))):
        A.box(P + f"/Leg{i}", (x, y, (BT - 0.04) / 2), (0.07, 0.07, BT - 0.04), leg, .003)
    A.box(P + "/Shelf", (cx, cy, 0.20), (W - 0.06, D - 0.06, 0.025), leg, .002)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)


# ----------------------------------------------------------------------------------------------------------- helpers
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True):
    """Visual tube mesh about the local z axis; ro, ri: numbers or functions of the angle (radians)."""
    f = lambda r, a: r(a) if callable(r) else r   # noqa: E731
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([f(r, a) * math.cos(a), f(r, a) * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        faces += [[i0 + q, i0 + k, i1 + k, i1 + q], [o1 + k, o1 + q, i1 + q, i1 + k], [o0 + q, o0 + k, i0 + k, i0 + q]]
    return A.mesh(path, pts, faces, mat)


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    h = A.hull(path, np.asarray(pts, float), look if pm is None else None)
    if pm is not None:
        A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
    return h


def _both(A, path, pts, look, pm):
    _hull(A, path, pts, look); _hull(A, path + "Col", pts, pm=pm)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _cyl(r, z0, z1, n=32, ch=0.0):
    """Points of an n-gon cylinder, its top edge chamfered by ch."""
    ring = lambda rr, z: [[rr * math.cos(2 * math.pi * k / n), rr * math.sin(2 * math.pi * k / n), z] for k in range(n)]   # noqa: E731
    return ring(r, z0) + ring(r, z1) if not ch else ring(r, z0) + ring(r, z1 - ch) + ring(r - ch, z1)


def _sectors(A, path, r_in, r_out, z0, z1, n, pm, a0=0.0, offset=0.0003):
    """Collider sectors of a full ring, the middle of the first at a0 (deg): flat inside faces r_in from the axis, round outside."""
    da = 2 * math.pi / n; ri = r_in / math.cos(da / 2)
    for k in range(n):
        b = math.radians(a0) + da * (k - 0.5)
        poly = [(ri * math.cos(t), ri * math.sin(t)) for t in (b, b + da)] + [(r_out * math.cos(b + da * i / 6), r_out * math.sin(b + da * i / 6)) for i in range(7)]
        _hull(A, path + f"{k:02d}", [[x, y, z] for x, y in poly for z in (z0, z1)], pm=pm, offset=offset)


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _body(A, name, xyz, yaw, mass, inertia, com_z):
    prim = S.rigid(A, PARTS[name], xyz, yaw, mass)
    m = UsdPhysics.MassAPI(prim); m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia)); m.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, com_z))
    PhysxSchema.PhysxRigidBodyAPI(prim).CreateMaxContactImpulseAttr(MAX_CONTACT_N * PHYS_DT)
    return PARTS[name]


# ----------------------------------------------------------------------------------------------------------- the hub
def _spline_pieces(r, dw, ds):
    """The splined body between its three grooves: three convex pieces (xy polygons), all walls moved in by dw / ds."""
    w, s = GROOVE_W / 2 + dw, SIDE_W / 2 + ds
    arc = lambda a, b: [(r * math.cos(a + (b - a) * i / 10), r * math.sin(a + (b - a) * i / 10)) for i in range(11)]   # noqa: E731
    a0, a1 = math.asin(w / r), math.acos(s / r)
    quarter = arc(a0, a1) + [(s, w)]
    return {"Left": arc(math.pi - a1, math.pi + a1), "FrontP": quarter, "FrontM": [(x, -y) for x, y in quarter]}


def add_hub(A, spec):
    """The hub (static): a bench clamp, the hub shell, the larger sprockets that stay on, the shoulder, the splined body, the axle."""
    h = spec["hub"]; H = ROOT + "/Hub"; hs = SEAT_Z - BT
    iron = A.mat("ClampRed", (.55, .09, .07), .45, .3); shell = A.mat("HubShell", (.13, .13, .14), .35, .7); steel = A.mat("AxleSteel", (.66, .67, .69), .25, .95)
    alu = A.mat("SplineAlu", (.60, .62, .64), .35, .85); cog = A.mat("CogGrey", (.42, .43, .45), .35, .9); dark = A.mat("BoltBlack", (.05, .05, .055), .4, .7)
    pm = A.pmat("hub_steel", .3, .25); ps = A.pmat("spline_oiled", .10, .08, "min")
    A.xform(H, (*h["center_xy"], BT), h["yaw_deg"])
    A.box(H + "/Clamp", (0, 0, 0.011), (0.130, 0.090, 0.022), iron, .003); A.collider_box(H + "/ClampCol", (0, 0, 0.011), (0.130, 0.090, 0.022), pm, .0005)
    for k, (u, v) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        A.prism(H + f"/Bolt{k}", (u * 0.054, v * 0.034, 0.025), 0.006, 0.006, dark, 6)
    zc = hs - 0.0015
    for nm_, r, z0, z1, m in (("Shell", 0.020, 0.022, hs + HUB_BOT, shell), ("Flange", 0.034, 0.030, 0.034, shell)):
        _both(A, H + "/" + nm_, _cyl(r, z0, z1, 40), m, pm)
    for k, (r, n) in enumerate(((0.0305, 19), (0.0350, 22), (0.0400, 25))):              # the sprockets that stay, 1.5 mm apart
        z1 = zc - 0.0045 * k; z0 = z1 - 0.003
        _tube(A, H + f"/Cog{k}", lambda a, r=r, n=n: _tooth(a, r - 0.0025, r, n), 0.018, z0, z1, cog, n=n * 12)
        _hull(A, H + f"/CogCol{k}", _cyl(r, z0, z1, 36), pm=pm) if k else _sectors(A, H + "/CogCol0_", SHOULDER_R - 0.001, r, z0, z1, 12, pm)
    _sectors(A, H + "/ShoulderCol", HUB_R + 0.0002, SHOULDER_R, hs + HUB_BOT, hs, 12, pm)
    _tube(A, H + "/Shoulder", SHOULDER_R, HUB_R + 0.0002, hs + HUB_BOT, hs, alu, 48)
    lo, hi = _spline_pieces(HUB_R, 0.0, 0.0), _spline_pieces(HUB_R - HUB_CH, 0.0006, 0.0005)
    for k in lo:
        pts = [[x, y, z] for x, y in lo[k] for z in (hs + HUB_BOT, hs + HUB_TOP - HUB_CH)] + [[x, y, hs + HUB_TOP] for x, y in hi[k]]
        _both(A, H + "/Spline" + k, pts, alu, ps)
    _both(A, H + "/Core", _cyl(CORE_R, hs + HUB_BOT, hs + HUB_TOP, 32, 0.0005), alu, ps)
    A.box(H + "/GrooveMark", (0.0072, 0, hs + HUB_TOP + 0.0001), (0.0040, 0.0016, 0.0002), A.mat("PaintWhite", (.93, .93, .90), .6), .00005)
    _both(A, H + "/Axle", _cyl(AXLE_R, hs + HUB_TOP - 0.001, hs + AXLE_TOP, 24, 0.0008), steel, ps)


# ----------------------------------------------------------------------------------------------------------- the parts
def _tooth(a, root, tip, n):
    """Outer radius of a sprocket with n teeth at the angle a (rad)."""
    u = (a * n / (2 * math.pi)) % 1.0; d = abs(u - 0.5) * 2.0                      # 0 at the tooth's middle, 1 between two teeth
    return tip if d < 0.22 else root if d > 0.72 else tip - (tip - root) * (d - 0.22) / 0.50


def add_sprocket(A, name, g, xyz, yaw, worn):
    """A sprocket: hub ring and toothed rim (the second one has four windows between them), one wide tooth in the bore at +x. Worn:
    dark, its bore rough with rust, its teeth greasy; new: bright, oiled all over."""
    P = _body(A, name, xyz, yaw, g["mass"], g["inertia"], SPR_T / 2)
    look = A.mat("CogWorn", (.17, .12, .09), .6, .6) if worn else A.mat("CogNew", (.80, .81, .83), .18, .95)
    pb = A.pmat("bore_rusty", .60, .55, "min") if worn else A.pmat("bore_oiled", .12, .10, "min"); pt = A.pmat("teeth_oiled", .12, .10, "min")
    second = g is SECOND; r1 = RIM_R if second else g["hub"]
    _sectors(A, P + "/ColHub", BORE_R, g["hub"], 0.0, SPR_T, 12, pb)
    _sectors(A, P + "/ColRim", r1, g["tip"], 0.0, SPR_T, 12, pt)
    _both(A, P + "/WideTooth", box_pts((KEY_R, -KEY_W / 2, 0.0), (BORE_R + 0.0005, KEY_W / 2, SPR_T)), look, pb)
    outline = lambda a: _tooth(a, g["root"], g["tip"], g["teeth"])   # noqa: E731
    if not second:
        _tube(A, P + "/Body", outline, BORE_R, 0.0, SPR_T, look, n=g["teeth"] * 14); return
    _tube(A, P + "/Hub", g["hub"], BORE_R, 0.0, SPR_T, look); _tube(A, P + "/Rim", outline, RIM_R, 0.0, SPR_T, look, n=g["teeth"] * 14)
    for k in range(4):
        a = math.radians(45 + 90 * k); c, s = math.cos(a), math.sin(a)
        pts = [[c * u - s * v, s * u + c * v, z] for u in (g["hub"] - 0.0006, RIM_R + 0.0003) for v in (-SPOKE_W / 2, SPOKE_W / 2) for z in (0.0, SPR_T)]
        _both(A, P + f"/Spoke{k}", pts, look, pt)


def add_spacer(A, xyz, yaw):
    P = _body(A, "spacer", xyz, yaw, SPACER_MASS, (2.7e-6, 2.7e-6, 5.3e-6), SPACER_T / 2)
    _sectors(A, P + "/Col", SPACER_RI, SPACER_RO, 0.0, SPACER_T, 12, A.pmat("spacer_greasy", .12, .10, "min"), offset=0.0002)
    _tube(A, P + "/Body", SPACER_RO, SPACER_RI, 0.0, SPACER_T, A.mat("SpacerAlu", (.75, .62, .20), .3, .8), 60)


def add_cap(A, xyz, yaw):
    """The axle cap: a lower collar and a neck round the axle, a slot round it, and the head, its underside flat near the neck and
    bevelled up towards the rim."""
    P = _body(A, "cap", xyz, yaw, CAP_MASS, (4e-6, 4e-6, 4e-6), CAP_H / 2)
    pm = A.pmat("cap_glossy", .12, .10, "min"); look = A.mat("CapBlackGloss", (.03, .03, .035), .12); s0, s1 = CAP_SLOT; b = CAP_R - CAP_FLAT
    # one smooth bore from end to end: with a seam in it, between collar and neck, the axle's edge caught there and the cap jammed crooked
    _sectors(A, P + "/ColNeck", CAP_BORE, CAP_NECK, 0.0, s1, 8, pm); _sectors(A, P + "/ColCollar", CAP_NECK - 0.0003, CAP_R, 0.0, s0, 8, pm)
    ring = lambda r, z: [[r * math.cos(2 * math.pi * k / 32), r * math.sin(2 * math.pi * k / 32), z] for k in range(32)]   # noqa: E731
    _both(A, P + "/Head", ring(CAP_FLAT, s1) + ring(CAP_R, s1 + b) + ring(CAP_R, CAP_H - 0.0006) + ring(CAP_R - 0.0006, CAP_H), look, pm)
    _tube(A, P + "/Collar", CAP_R, CAP_BORE, 0.0, s0, look); _tube(A, P + "/Neck", CAP_NECK, CAP_BORE, s0, s1, look)


def add_lock_ring(A, spec):
    """The lock ring on its thread link (see the module's docstring): six lands between six notches, an outer ring."""
    st = A.stage; n = spec["lock_ring"]; xyz = (*spec["hub"]["center_xy"], SEAT_Z + Z_RING + 0.00008)
    art = UsdGeom.Xform.Define(st, RING_ART).GetPrim(); UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    _body(A, "ring_thread", xyz, 0.0, 0.030, (5e-6, 5e-6, 5e-6), RING_H / 2)
    P = _body(A, "lock_ring", xyz, n["notch_deg"], RING_MASS, (5e-6, 5e-6, 9.3e-6), RING_H / 2)
    look = A.mat("LockRingSteel", (.52, .54, .57), .3, .95); pm = A.pmat("ring_oiled", .20, .18, "min")
    _sectors(A, P + "/Col", RING_RN, RING_RO, 0.0, RING_H, 12, pm)
    _tube(A, P + "/Outer", RING_RO, RING_RN, 0.0, RING_H, look, 60)
    half = math.pi / 6 - math.asin(NOTCH_W / 2 / RING_RI)                          # notches at 0, 60, ... deg, lands between them
    for k in range(6):
        a = math.radians(30 + 60 * k); d = NOTCH_W / 2
        ra, rb = RING_RI, RING_RN + 0.0003
        poly = [(ra / math.cos(half) * math.cos(t), ra / math.cos(half) * math.sin(t)) for t in (-half, half)]
        t1 = math.pi / 6 - math.asin(d / rb); poly += [(rb * math.cos(t1 * u), rb * math.sin(t1 * u)) for u in (1.0, 0.5, 0.0, -0.5, -1.0)]
        c, s = math.cos(a), math.sin(a)
        _both(A, P + f"/Land{k}", [[c * x - s * y, s * x + c * y, z] for x, y in poly for z in (0.0, RING_H)], look, pm)
    j = UsdPhysics.RevoluteJoint.Define(st, TURN_J)
    j.CreateBody0Rel().SetTargets([Sdf.Path(PARTS["ring_thread"])]); j.CreateBody1Rel().SetTargets([Sdf.Path(P)])
    j.CreateAxisAttr("Z"); j.CreateCollisionEnabledAttr(False)
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot0Attr().Set(_q(n["notch_deg"]))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(n["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    j.CreateLowerLimitAttr(-0.3); j.CreateUpperLimitAttr(LIMIT_DEG + 0.3)          # right-hand thread; tight at 0, the other face up at 1080


def add_beside(A, spec):
    """All static: the tray with two stubs (the new sprockets), the mat with the spacer's post, the scrap bin."""
    t = spec["tray"]; T = ROOT + "/Tray"; pm = A.pmat("tray_pp", .5, .4); green = A.mat("TrayGreen", (.12, .36, .24), .5)
    A.xform(T, (0, 0, BT), 0.0); c = (*t["center_xy"], TRAY[2] / 2)
    A.box(T + "/Base", c, TRAY, green, .002); A.collider_box(T + "/BaseCol", c, TRAY, pm, .0005)
    for nm_ in ("second", "small"):
        Q = T + "/Stub_" + nm_; A.xform(Q, (*t[nm_ + "_xy"], TRAY[2]), 0.0)
        _sectors(A, Q + "/Col", STUB_RI, STUB_RO, 0.0, STUB_H, 12, pm); _tube(A, Q + "/Body", STUB_RO, STUB_RI, 0.0, STUB_H, green)
    m = spec["mat"]; M = ROOT + "/Mat"; pr = A.pmat("mat_rubber", .7, .6); A.xform(M, (*m["center_xy"], BT), 0.0)
    A.box(M + "/Rubber", (0, 0, MAT[2] / 2), MAT, A.mat("MatGrey", (.33, .34, .35), .85), .0005)
    A.collider_box(M + "/RubberCol", (0, 0, MAT[2] / 2), MAT, pr, .0005)
    Q = M + "/Post"; A.xform(Q, (0, m["post_xy"][1] - m["center_xy"][1], MAT[2]), 0.0); wood = A.mat("PostBeech", (.78, .62, .40), .6)
    _both(A, Q + "/Block", _cyl(POST_R, 0.0, POST_H), wood, pm); _both(A, Q + "/Peg", _cyl(PEG_R, POST_H - 0.001, POST_H + PEG_H, 32, 0.0012), wood, pm)
    b = spec["bin"]; B = ROOT + "/Bin"; red = A.mat("ScrapBinBlue", (.10, .26, .50), .5); (IX, IY), W = BIN_IN, BIN_WALL
    A.xform(B, (*b["center_xy"], BT), 0.0)
    for nm_, c, sz in (("Floor", (0, 0, BIN_FLOOR / 2), (IX + 2 * W, IY + 2 * W, BIN_FLOOR)),
                       ("WallXm", (-(IX + W) / 2, 0, BIN_H / 2), (W, IY + 2 * W, BIN_H)), ("WallXp", ((IX + W) / 2, 0, BIN_H / 2), (W, IY + 2 * W, BIN_H)),
                       ("WallYm", (0, -(IY + W) / 2, BIN_H / 2), (IX, W, BIN_H)), ("WallYp", (0, (IY + W) / 2, BIN_H / 2), (IX, W, BIN_H))):
        A.box(B + "/" + nm_, c, sz, red, .001); A.collider_box(B + "/Col" + nm_, c, sz, pm, .0005)


# ----------------------------------------------------------------------------------------------------------- the declared joints
def _world_joint(stage, kind, path, part, pos, quat, brk=None, own=Gf.Quatf(1.0, 0.0, 0.0, 0.0)):
    """A joint world -> part at the pose pos, quat (Gf.Quatf); own: the joint's frame in the part."""
    k = kind.Define(stage, path)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); k.CreateLocalRot0Attr(quat)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(own)
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    if brk is not None:
        k.CreateBreakForceAttr(float(brk)); k.CreateBreakTorqueAttr(1e4)
    k.CreateExcludeFromArticulationAttr(part == "ring_thread"); k.CreateCollisionEnabledAttr(True); k.CreateJointEnabledAttr(True)
    return k


def _tight_fit(stage, path, part, pos, quat, force_N, tilt=0.0):
    """A tight fit as Coulomb friction (strip-the-pulley-shaft's press fit): a D6 joint, every axis free, with saturated velocity-0
    drives along the axle (the hidden force), about it and across it. The cap's: upright (quat: a yaw only) and with a tilt of at most
    CAP_FIT_TILT, or as it came on (tilt, deg); its frame lies on its side, x along the axle, because PhysX bounds a tilt (a cone) only about the joint's x axis."""
    if part == "cap":
        side = Gf.Quatf(math.sqrt(0.5), 0.0, -math.sqrt(0.5), 0.0)                 # x up
        k = _world_joint(stage, UsdPhysics.Joint, path, part, pos, quat * side, own=side); along, about, across, rock = "transX", "rotX", ("rotY", "rotZ"), 0.3
        most = max(CAP_FIT_TILT, float(tilt))
        for axis in across:
            la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), axis); la.CreateLowAttr(-most); la.CreateHighAttr(most)
    else:
        k = _world_joint(stage, UsdPhysics.Joint, path, part, pos, quat); along, about, across, rock = "transZ", "rotZ", ("rotX", "rotY"), 0.15      # N m
    for axis, damp, cap in ((along, 1.0e7, force_N), (about, 1.0e2, 0.3), (across[0], 1.0e2, rock), (across[1], 1.0e2, rock)):
        d = UsdPhysics.DriveAPI.Apply(k.GetPrim(), axis)
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(damp); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(cap))


SEATS = {"cap": Z_CAP, "old_small": Z_SMALL, "old_second": Z_SECOND, "new_second": Z_SECOND, "new_small": Z_SMALL}


def post_build(H, spec):
    st = H["stage"]; h = spec["hub"]; xy = h["center_xy"]; q = _q(h["yaw_deg"])
    _world_joint(st, UsdPhysics.FixedJoint, THREAD_J + "_0", "ring_thread", (*xy, SEAT_Z + Z_RING + 0.00008), Gf.Quatf(1, 0, 0, 0))
    k = _world_joint(st, UsdPhysics.Joint, GREASE_J, "spacer", (*xy, SEAT_Z + Z_SPACER), q, spec["spacer"]["grease_N"])
    la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "transZ"); la.CreateLowAttr(-0.001); la.CreateHighAttr(0.0002)
    for name in ("cap", "old_small", "old_second"):
        _tight_fit(st, f"{FIT_J}_{name}_0", name, (*xy, SEAT_Z + SEATS[name]), q, spec["fits"][name]["off_N"])
    return {"joints": "Mech"}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.0, 1.0), 900., 4600.), ("KeyFront", (1.8, -1.1, 2.0), (1.2, 0.9), 520., 5400.),
                                 ("WindowLight", (0.3, 1.9, 1.8), (1.2, 0.9), 420., 6300.), ("BenchLamp", (0.55, -0.05, 1.50), (0.30, 0.20), 260., 4800.)],
                             (0.4, 0.0, 0.9), dome=(HDRI, 380., 60.))


# ----------------------------------------------------------------------------------------------------------- runtime hooks
def name_of(p):
    for key, nm in (("/Hub/", "hub"), ("/Tray/", "tray"), ("/Mat/", "mat"), ("/Bin/", "bin"), ("/Bench/", "bench")):
        if ROOT + key in p: return nm
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def on_contact_wants(n0, n1):
    if "hub" in (n0, n1):
        return n0 in SEATS or n1 in SEATS
    return any(n == "spacer" or n in SPROCKETS for n in (n0, n1)) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """The robot's force on a sprocket's teeth (contact points outside its root circle) and on the spacer: the sizes of the contact
    impulses, summed between two trace rows. A part on the hub: does it enter its tight fit (every physics step: a dropped part
    would be through it between two rows)."""
    if "hub" in (n0, n1):
        enter_fit(env, n0 if n1 == "hub" else n1); return
    name = n0 if n0 in PARTS else n1; acc = env.__dict__.setdefault("_load", {"teeth": 0.0, "spacer": 0.0})
    size = lambda i: math.sqrt(float(i[0]) ** 2 + float(i[1]) ** 2 + float(i[2]) ** 2)   # noqa: E731
    if name == "spacer":
        acc["spacer"] += sum(size(i) for _, i in points); return
    s = env.part_state(name); p = np.asarray(s["pos"], float); n = _R(s["quat_wxyz"])[:, 2]
    root = (SMALL if name.endswith("small") else SECOND)["root"]
    for pos, imp in points:
        d = np.asarray(pos, float) - p
        if np.linalg.norm(d - (d @ n) * n) > root:
            acc["teeth"] += size(imp)


TWO_FACED = {"lock_ring": RING_H, **{k: SPR_T for k in SPROCKETS}}          # the same both ways up: their thickness


def upside_down(env, name):
    return name in TWO_FACED and float(_R(env.part_state(name)["quat_wxyz"])[2, 2]) < 0.0


def on_hub(env, name):
    """A part on the hub: its underside (the face that is down) above the seat (m), its distance from the axle's axis (m), its tilt (deg),
    its yaw from the hub's."""
    s = env.part_state(name); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"]); h = env.spec["hub"]; nz = float(R[2, 2])
    if name in TWO_FACED and nz < 0.0:
        p = p + R[:, 2] * TWO_FACED[name]; nz = -nz
    return (float(p[2]) - SEAT_Z, math.hypot(p[0] - h["center_xy"][0], p[1] - h["center_xy"][1]),
            math.degrees(math.acos(max(-1.0, min(1.0, nz)))), (_yaw(R) - h["yaw_deg"] + 180.0) % 360.0 - 180.0)


def _state(env):
    st = getattr(env, "_bk", None)
    if st is None:
        st = env._bk = {"turn": 0.0, "prev": env.spec["lock_ring"]["notch_deg"], "thread": THREAD_J + "_0", "free_at": LOOSE_DEG, "lifted": False, "up": 0.0, "n": 1, "changes": [], "seen": {},
                        "fit": {k: (f"{FIT_J}_{k}_0" if k in ("cap", "old_small", "old_second") else None) for k in SEATS}}
    return st


def _change(env, path, what, kind, **kw):
    env._bk["changes"].append({"joint": path, "change": what, "t": round(float(env.world.current_time), 4)}); env.event(kind, **kw)


def ring_deg(env):
    """How far the lock ring is unscrewed (deg from its seat, counter-clockwise from above +), unwrapped from the two links' poses. Off its
    thread at 540 it is half way between the joint's two stops: with the other face up it is screwed in towards the other one."""
    st = _state(env); a = _yaw(_R(env.part_state("ring_thread")["quat_wxyz"]).T @ _R(env.part_state("lock_ring")["quat_wxyz"]))
    st["turn"] += (a - st["prev"] + 180.0) % 360.0 - 180.0; st["prev"] = a
    return LIMIT_DEG - st["turn"] if upside_down(env, "lock_ring") else st["turn"]


def ring_on_thread(env):
    """The fixed joint world -> thread link where the ring lies: flat, at most a hair inside the verifier's 1.2 mm."""
    s = env.part_state("ring_thread"); p = np.asarray(s["pos"], float); c = np.asarray(env.spec["hub"]["center_xy"], float); R = _R(s["quat_wxyz"])
    d = p[:2] - c; p[:2] = c + d * min(1.0, 0.0011 / max(float(np.hypot(*d)), 1e-9)); q = _q(_yaw(R))
    if R[2, 2] < 0.0:
        q = q * Gf.Quatf(0.0, 1.0, 0.0, 0.0)                                       # the other face up: half a turn about its x axis
    path = f"{THREAD_J}_{env._bk['n']}"; env._bk["n"] += 1
    _world_joint(env.stage, UsdPhysics.FixedJoint, path, "ring_thread", p, q)
    return path


def enter_fit(env, name):
    """Make the tight fit of a part that has come within its reach, or will have in the next physics step."""
    st = _state(env); k = int(env.world.current_time_step_index); seen = st["seen"].get(name, (-9, 0.0)); L = CAP_FIT_LEN if name == "cap" else FIT_LEN
    if st["fit"][name] or seen[0] == k:
        return
    up, lat, tilt, dy = on_hub(env, name); up -= SEATS[name]; fall = max(0.0, seen[1] - up) if seen[0] == k - 1 else 0.0; st["seen"][name] = (k, up)
    if -0.001 < up < L + fall and lat < 0.0012 and (tilt < 12.0 if name == "cap" else tilt < 3.0 and abs(dy) < 10.0):
        path = f"{FIT_J}_{name}_{st['n']}"; st["n"] += 1; s = env.part_state(name)
        q = _q(_yaw(_R(s["quat_wxyz"]))) if name == "cap" else Gf.Quatf(*map(float, s["quat_wxyz"]))
        _tight_fit(env.stage, path, name, s["pos"], q, env.spec["fits"][name]["on_N"], tilt)
        st["fit"][name] = path; _change(env, path, "created (on its fit)", "fit_entered", part=name, up_mm=round(1000 * up, 2), label=name + " is on its tight fit")


def extra_state(env):
    """30 Hz: ring_deg, ring_threaded, which tight fits act, the impulses on teeth and spacer (see on_contact). It makes the declared
    joints' changes and logs an event for each."""
    st = _state(env); d = ring_deg(env); off = lambda p: UsdPhysics.Joint(env.stage.GetPrimAtPath(p)).GetJointEnabledAttr().Set(False)   # noqa: E731
    up, lat, tilt, _ = on_hub(env, "lock_ring")
    if st["thread"] and d >= st["free_at"]:
        off(st["thread"]); _change(env, st["thread"], "disabled (ring unscrewed)", "ring_free", turned_deg=round(d, 1), label="the lock ring is off its thread")
        st["thread"], st["lifted"] = None, False
    elif st["thread"] and d < LOOSE_DEG - THREAD_SLACK_DEG:                        # turned in: from now on it comes off at 540 again
        st["free_at"] = LOOSE_DEG
    elif not st["thread"]:
        st["lifted"] = st["lifted"] or up > Z_RING + 0.003; h = abs(up - Z_RING)
        if st["lifted"] and (h < THREAD_UP_FALLING or h < THREAD_UP and abs(up - st["up"]) < 0.00002) and lat < THREAD_LAT and tilt < 1.5:
            st["thread"], st["free_at"] = ring_on_thread(env), max(LOOSE_DEG, d + THREAD_SLACK_DEG)
            _change(env, st["thread"], "created (ring back on its thread)", "ring_threaded", up_mm=round(1000 * up, 2), turned_deg=round(d, 1), label="the lock ring is on its thread")
    st["up"] = up
    for name, z in SEATS.items():
        up, lat, tilt, dy = on_hub(env, name); up -= z; fit = st["fit"][name]; L = CAP_FIT_LEN if name == "cap" else FIT_LEN
        if fit and (up > L + 0.0003 or lat > 0.002):
            off(fit); st["fit"][name] = None; _change(env, fit, "disabled (off its fit)", "fit_left", part=name, label=name + " is off its tight fit")
        elif not fit:
            enter_fit(env, name)
    load = env.__dict__.setdefault("_load", {"teeth": 0.0, "spacer": 0.0}); out = dict(load); load.update(teeth=0.0, spacer=0.0)
    return {"ring_deg": round(d, 2), "ring_threaded": bool(st["thread"]), "fits": [k for k, v in st["fit"].items() if v],
            "teeth_impulse_Ns": round(out["teeth"], 5), "spacer_impulse_Ns": round(out["spacer"], 5)}


def hud(env):
    try:
        return f"Measured: lock ring {ring_deg(env):.0f} deg from its seat ({LOOSE_DEG:.0f} frees it)"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = _state(env); objs = {}
    for k in PARTS:
        if k == "ring_thread":
            continue
        s = env.part_state(k)
        objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(_yaw(_R(s["quat_wxyz"])), 3)}
    objs["cap"].update(diameter_m=2 * CAP_R, height_m=CAP_H, slot_z_m=list(CAP_SLOT), neck_diameter_m=2 * CAP_NECK, flat_diameter_m=2 * CAP_FLAT,
                       note="pos = the middle of its underside; the slot round it is slot_z_m above pos at the neck; above the slot the head's underside is flat out to "
                            "flat_diameter_m, then bevelled up to the rim; how hard it sits is not reported")
    objs["lock_ring"].update(outer_diameter_m=2 * RING_RO, inner_diameter_m=2 * RING_RI, notch_diameter_m=2 * RING_RN, notch_width_m=NOTCH_W, notches=6, height_m=RING_H,
                             turned_deg=round(ring_deg(env), 2), note="pos = the middle of its underside; a notch at yaw_deg and every 60 deg; turned_deg = its turn from the "
                             "seat, counter-clockwise +; at 540 it is off its thread; its friction torque is not reported")
    for k in SPROCKETS:
        g = SMALL if k.endswith("small") else SECOND
        objs[k].update(tip_diameter_m=2 * g["tip"], root_diameter_m=2 * g["root"], thickness_m=SPR_T, bore_diameter_m=2 * BORE_R, wide_tooth_width_m=KEY_W, mass_kg=g["mass"],
                       note="pos = the middle of its underside; the wide tooth of its bore points along yaw_deg; how hard it sits on the splines is not reported")
        if g is SECOND:
            objs[k].update(windows={"count": 4, "at_deg_from_yaw": [0, 90, 180, 270], "inner_radius_m": g["hub"], "outer_radius_m": RIM_R, "spoke_width_m": SPOKE_W})
    objs["spacer"].update(outer_diameter_m=2 * SPACER_RO, inner_diameter_m=2 * SPACER_RI, thickness_m=SPACER_T, mass_kg=SPACER_MASS,
                          note="pos = the middle of its underside; how hard the grease holds it is not reported")
    h = sp["hub"]
    fx = {"hub": {"center_xy": h["center_xy"], "seat_z": h["seat_z"], "yaw_deg": h["yaw_deg"], "splines_top_z": h["top_z"], "axle_top_z": h["axle_top_z"],
                  "spline_diameter_m": 2 * HUB_R, "groove_bottom_diameter_m": 2 * CORE_R, "axle_diameter_m": 2 * AXLE_R, "wide_groove_width_m": GROOVE_W, "side_groove_width_m": SIDE_W,
                  "seat_heights_m": sp["heights"], "note": "the wide groove points along yaw_deg; the two narrower, empty grooves 90 deg either side of it; seat_heights_m: "
                  "where the underside of each part belongs, above seat_z"},
          "tray": {**sp["tray"], "stub_diameter_m": 2 * STUB_RO}, "mat": {**sp["mat"], "post_diameter_m": 2 * POST_R, "post_peg_height_m": PEG_H}, "scrap_bin": sp["bin"],
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "No pose writes to parts."}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The room's fixed cameras (640 x 480, RGB + depth) on the bench's lamp arms; they do not follow the seed. The wrist camera on the
    hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "hub_top": ((0.54, -0.04, BT + 0.44), (0.48, 0.08, SEAT_Z), 36.0),
        "hub_side": ((0.76, 0.02, BT + 0.13), (0.48, 0.08, SEAT_Z + 0.012), 34.0),
        "new_parts": ((0.44, -0.12, BT + 0.42), (0.36, -0.21, BT), 34.0),
        "mat": ((0.66, -0.10, BT + 0.42), (0.57, -0.20, BT), 28.0),
        "scrap_bin": ((0.62, 0.36, BT + 0.42), (0.42, 0.32, BT), 28.0),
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
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]
