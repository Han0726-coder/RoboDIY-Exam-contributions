"""Scene module of the RoboDIY Exam task strip-the-pulley-shaft.

Strip a vertical drive shaft and refit it: guard cap (its captive nut at the bottom of a deep well) off, circlip off, the
press-fitted pulley off, its drive key out; then the new key in and the new pulley on, pressed home.

A maintenance bay. On the fitter's bench a shaft stands upright in a bolted stand. From the top (mm above the seat, the
floor of the stand's round socket, which is 30 mm above the bench): the M8 stud (to 51), a guard cap 48 across and 47
tall with a 13 mm captive nut at the bottom of a well 24 across and 36 deep, the shaft's journal (20 across, to 36.3), a
circlip on the hub's top face (30), a flat-belt pulley (64 across, its rim 17-30, its hub boss 41 across going down into
the socket), and a drive key (4 x 8 x 13) standing in a pocket of the socket's floor, 4.5 proud, in a slot of the
boss. Everything comes off upwards. A parts tray, a grey mat, a key rack (the new key) and the new pulley are beside it.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool or a part can
touch is a real PhysX collider; the bay around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * guard cap and captive nut: a floating articulation (the cap the root link, the nut on a revolute joint with a Coulomb
    friction torque, hidden, and limits that let it turn only the loosening way, hidden). A fixed joint world -> cap
    stands for the thread: the hook disables it when the nut has turned two full turns the loosening way;
  * circlip: a floating articulation (the band the root, each lug on a spring slide of hidden stiffness); the groove is a
    fixed joint world -> band, lowered to 0.3 N once both lugs have been spread 0.7 mm;
  * press fit of a pulley on the journal: a D6 joint world -> pulley, all axes free, with a velocity-0 drive along the
    shaft capped at the hidden force, and small ones against turning and rocking: it exists only while the pulley is within 10 mm of
    its seat, for either pulley, either way;
  * the old key's seat: a breakable D6 joint world -> key that resists only lifting (hidden force).
The downward load that a tool puts on the new pulley outside its hub is measured (hub_out_impulse_Ns), not simulated.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "strip-the-pulley-shaft"
TITLE = "Pulley shaft strip-down: nut, circlip, pulley, key"
GOAL = ("Strip the drive shaft (guard cap, circlip, pulley, key) and fit the new key and the new pulley, pressed down to "
        "its seat.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 93000
FOOTER = ("Tool change and 3D print = assumed black-box service · nut, circlip, press fits, key seat = declared joints "
          "(forces and thread hand hidden) · load outside the hub measured")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: thread hand, nut torque, circlip spring, press fits, key seat."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.35, -0.80, 1.50), (0.46, 0.00, 0.86), 34.0)
PIP_OFF = (0.13, -0.17, 0.12)
PIP_FOCAL = 45.0
CAP_ART, RING_ART = ROOT + "/Mech/CapNut", ROOT + "/Mech/Circlip"
PARTS = {"cap": CAP_ART + "/Cap", "nut": CAP_ART + "/Nut",
         "ring": RING_ART + "/Ring", "lug_l": RING_ART + "/LugL", "lug_r": RING_ART + "/LugR",
         "old_pulley": ROOT + "/OldPulley", "old_key": ROOT + "/OldKey",
         "new_pulley": ROOT + "/NewPulley", "new_key": ROOT + "/NewKey"}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/"]
NUT_J, THREAD_J = CAP_ART + "/NutTurn", ROOT + "/Mech/CapThread"
SLIDE_L, SLIDE_R, GROOVE_J = RING_ART + "/SlideL", RING_ART + "/SlideR", ROOT + "/Mech/RingGroove"
KEYSEAT_J, FIT_J = ROOT + "/Mech/KeySeat", ROOT + "/Mech/PressFit"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
FRICTION_ANCHORS = True
IK_SMOOTH = True
PHYS_DT = 1.0 / 240.0

# ---- the stand and the shaft (heights above the seat = the socket's floor)
SEAT_Z = BT + 0.030
BASE = (0.130, 0.130, 0.012)
POST = 0.028                                  # the stand's square post: half its side
SOCK_RI, SOCK_RO, SOCK_H = 0.0220, 0.0280, 0.007          # the wall round the socket
JOURNAL_R, STUD_R = 0.0100, 0.0040
POCKET = (0.0087, 0.0046, 0.0085)             # the key's pocket: radial, tangential, deep
POCKET_CH = 0.0010                            # its mouth's chamfer
KEY_R = 0.0165                                # the key's middle from the shaft's axis
KEY = (0.0080, 0.0040, 0.0130)                # the key: radial, tangential, tall
KEY_MASS = 0.030                              # (a real one: 3 g; heavier is steadier in the solver)
# ---- the pulley (its frame: z = 0 at the boss's underside, x towards its key slot)
PUL_R, BORE_R, BOSS_R = 0.0320, 0.0105, 0.0205
RIM_Z0, PUL_H = 0.017, 0.030
SLOT_W, SLOT_D = 0.0058, 0.0060
PUL_MASS = 0.42
MAX_CONTACT_N = 60.0                          # the most one contact point on a pulley carries (a solver bound)
HUB_R = 0.018                                 # a tool may press on the new pulley inside this radius only
FIT_LEN = 0.010                               # the press fit acts within this height of the seat
# ---- the circlip (circlip-off-the-shaft's)
RING_T = 0.0012
RING_RI, RING_RI_COL, RING_RO = 0.0100, 0.0108, 0.0126
BAND_A = 28.0
SHAFT_UP = 0.005                              # the journal's end above the ring's top
LUG_C, LUG_SZ, HOLE = (0.0130, 0.0030), (0.0050, 0.0050), 0.0020
TRAVEL, PRELOAD, FREE_AT = 0.0015, 0.0005, 0.0007
RING_MASS, LUG_MASS = 0.050, 0.020
LOOSE_BREAK_N = 0.3
JOURNAL_TOP = PUL_H + 0.00005 + RING_T + SHAFT_UP
# ---- the guard cap and its captive nut (heights above the cap's underside, which stands on the pulley's top face)
CAP_R, CAP_H = 0.0240, 0.047
CAV_R, CAV_H, WEB_T, WEB_HOLE = 0.0190, 0.008, 0.003, 0.0055
WELL_R = 0.0120
WASHER_T, NUT_AF, NUT_H, NUT_HOLE = 0.0016, 0.013, 0.0065, 0.0046
NUT_R = NUT_AF / math.sqrt(3.0)
NUT_Z = CAV_H + WEB_T + WASHER_T + 0.0002
CAP_MASS, NUT_MASS = 0.20, 0.010
LOOSE_DEG, LIMIT_DEG = 720.0, 1080.0
STUD_TOP = PUL_H + NUT_Z + NUT_H + 0.0015
# ---- beside the stand
TRAY_IN, TRAY_WALL, TRAY_H, TRAY_FLOOR = (0.120, 0.090), 0.004, 0.020, 0.003
MAT = (0.180, 0.260, 0.002)
RACK = (0.050, 0.040, 0.0105)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    sx, sy = 0.50 + j(0.015), 0.06 + j(0.020)
    key_deg = float(rng.uniform(-90.0, 90.0))                          # where the key stands round the shaft
    lug_dir = float(rng.uniform(-90.0, 90.0))
    nut_rest = float(rng.uniform(0.0, 60.0))
    nx, ny, nyaw = 0.40 + j(0.015), 0.33 + j(0.020), float(rng.uniform(-90.0, 90.0))
    kx, ky, kyaw = 0.31 + j(0.012), 0.13 + j(0.015), j(30.0)
    tx, ty = 0.36 + j(0.012), -0.24 + j(0.012)
    mx, my = 0.60 + j(0.010), -0.25 + j(0.010)
    sign = 1 if rng.random() < 0.5 else -1                             # hidden from here on
    torque = float(rng.uniform(0.15, 0.35))
    spread_n = float(rng.uniform(18.0, 30.0))
    pull_off, press_on = float(rng.uniform(50.0, 75.0)), float(rng.uniform(50.0, 80.0))
    key_n = float(rng.uniform(2.0, 4.0))
    dx, dy = _rot(key_deg, KEY_R, 0.0)
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(SEAT_Z + PUL_H + CAP_H + 0.04, 5),
        "shaft": {"center_xy": r5([sx, sy]), "seat_z": SEAT_Z, "journal_r": JOURNAL_R, "journal_top_z": round(SEAT_Z + JOURNAL_TOP, 5),
                  "stud_r": STUD_R, "stud_top_z": round(SEAT_Z + STUD_TOP, 5), "key_deg": round(key_deg, 3)},
        "pocket": {"center_xy": r5([sx + dx, sy + dy]), "yaw_deg": round(key_deg, 3), "size": list(POCKET), "floor_z": round(SEAT_Z - POCKET[2], 5)},
        "cap": {"r": CAP_R, "h": CAP_H, "mass": CAP_MASS, "bottom_z": round(SEAT_Z + PUL_H + 0.0001, 5), "well_r": WELL_R},
        "nut": {"af": NUT_AF, "h": NUT_H, "rest_deg": round(nut_rest, 3), "loosen_sign": sign, "friction_torque_Nm": round(torque, 4)},
        "ring": {"center_xy": r5([sx, sy]), "bottom_z": round(SEAT_Z + PUL_H + 0.00005, 6), "lug_dir_deg": round(lug_dir, 3),
                 "spread_N": round(spread_n, 3), "stiffness_N_per_m": round(spread_n / (FREE_AT + PRELOAD), 1)},
        "pulley": {"r": PUL_R, "h": PUL_H, "rim_z0": RIM_Z0, "bore_r": BORE_R, "mass": PUL_MASS, "hub_r": HUB_R,
                   "pull_off_N": round(pull_off, 3), "press_on_N": round(press_on, 3)},
        "new_pulley": {"center_xy": r5([nx, ny]), "yaw_deg": round(nyaw, 3)},
        "key": {"size": list(KEY), "mass": KEY_MASS, "seat_N": round(key_n, 3)},
        "rack": {"center_xy": r5([kx, ky]), "yaw_deg": round(kyaw, 3), "floor_z": round(BT + RACK[2] - POCKET[2], 5), "top_z": round(BT + RACK[2], 5)},
        "tray": {"center_xy": r5([tx, ty]), "inner": list(TRAY_IN), "floor_z": round(BT + TRAY_FLOOR, 5), "rim_z": round(BT + TRAY_H, 5)},
        "mat": {"center_xy": r5([mx, my]), "size": list(MAT), "top_z": round(BT + MAT[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["nut.loosen_sign", "nut.friction_torque_Nm", "ring.spread_N / ring.stiffness_N_per_m", "pulley.pull_off_N",
                   "pulley.press_on_N", "key.seat_N"],
    }


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    UsdGeom.Scope.Define(A.stage, ROOT + "/Mech")
    add_stand(A, spec)
    add_beside(A, spec)
    add_cap(A, spec)
    add_circlip(A, spec)
    sx, sy = spec["shaft"]["center_xy"]; kd = spec["shaft"]["key_deg"]; px, py = spec["pocket"]["center_xy"]; n = spec["new_pulley"]; r = spec["rack"]
    add_pulley(A, "old_pulley", (sx, sy, SEAT_Z + 0.0001), kd, worn=True)
    add_pulley(A, "new_pulley", (n["center_xy"][0], n["center_xy"][1], BT + 0.0002), n["yaw_deg"], worn=False)
    add_key(A, "old_key", (px, py, spec["pocket"]["floor_z"] + 0.0001), kd, worn=True)
    add_key(A, "new_key", (r["center_xy"][0], r["center_xy"][1], r["floor_z"] + 0.0001), r["yaw_deg"], worn=False)
    return info


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
    P = "/World/Bay"; info = {"props": []}
    conc = S.TEX + "/concrete_floor_worn_001/concrete_floor_worn_001"
    floor = S.textured(A, "BayConcrete", conc + "_Diffuse_2k.jpg", conc + "_Rough_2k.jpg", conc + "_nor_gl_2k.jpg", uv=(6, 6), tint=(.92, .92, .9))
    A.box(P + "/Floor", (0.3, 0.0, -0.006), (8.0, 8.0, 0.012), floor, .001, 1.0)
    yellow = A.mat("AisleYellow", (.85, .62, .05), .6)
    for y in (-1.25, 1.45):
        A.box(P + f"/Aisle{y:+.2f}".replace(".", "p").replace("+", "P").replace("-", "M"), (0.6, y, 0.0005), (5.0, 0.08, 0.001), yellow, .0003)
    wall = S.textured(A, "BayWall", S.GENERATED + "/wall_paint.png", rough=0.85, tint=(.92, .95, .98))
    A.box(P + "/BackWall", (-1.86, 0.0, 2.0), (0.12, 8.0, 4.0), wall, .002, 3.0)
    A.box(P + "/SideWall", (0.3, 3.2, 2.0), (8.0, 0.12, 4.0), wall, .002, 3.0)
    A.box(P + "/WallBand", (-1.795, 0.0, 1.10), (0.012, 8.0, 0.10), A.mat("WallBand", (.10, .32, .55), .5), .001)
    for name, asset, xy, yaw in [("ShelvingA", "industrialsteelshelving_a08", (-1.45, -1.30), 90.0),
                                 ("ShelvingB", "industrialsteelshelving_a08", (-1.45, 0.35), 90.0),
                                 ("ShelvingC", "industrialsteelshelving_a08", (-0.20, 2.75), 0.0),
                                 ("ToteA", "tote_b02", (1.20, -1.70), 10.0), ("ToteB", "tote_b02", (1.20, -1.70 + 0.45), -5.0),
                                 ("DrumA", "steeldrum_a03", (1.55, 1.25), 0.0), ("DrumB", "steeldrum_a03", (1.95, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.50..0.72; the tool station stands beyond its -y end): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the robot on a riser plate."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    dark = A.mat("BenchDark", (.06, .06, .07), .6)
    x0, x1, y0, y1 = -0.34, 0.80, -0.50, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    A.box(P + "/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.62, 0.58
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}



# ----------------------------------------------------------------------------------------------------------- helpers
def _tube(A, path, ro, ri, z0, z1, mat, n=48, outer=True, inner=True, ends=True):
    """Visual tube mesh about the local z axis: outer and inner walls and the two annular ends."""
    pts, faces = [], []
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(n):
                a = 2 * math.pi * k / n
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, n, 2 * n, 3 * n
    for k in range(n):
        q = (k + 1) % n
        if outer: faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        if inner: faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        if ends:
            faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
            faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    return A.mesh(path, pts, faces, mat)


def _arc(A, path, ri, ro, z0, z1, a0, a1, mat, n=48):
    """Visual C-shaped band: the annulus ri..ro, z0..z1 from angle a0 to a1 (degrees), with its two end faces."""
    pts, faces = [], []
    m = n + 1
    for r in (ro, ri):
        for z in (z0, z1):
            for k in range(m):
                a = math.radians(a0 + (a1 - a0) * k / n)
                pts.append([r * math.cos(a), r * math.sin(a), z])
    o0, o1, i0, i1 = 0, m, 2 * m, 3 * m
    for k in range(n):
        q = k + 1
        faces.append([o0 + k, o0 + q, o1 + q, o1 + k])
        faces.append([i0 + q, i0 + k, i1 + k, i1 + q])
        faces.append([o1 + k, o1 + q, i1 + q, i1 + k])
        faces.append([o0 + q, o0 + k, i0 + k, i0 + q])
    faces.append([o0, o1, i1, i0])
    faces.append([o0 + n, i0 + n, i1 + n, o1 + n])
    return A.mesh(path, pts, faces, mat)


def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def _sectors(A, path, r_in, r_out, z0, z1, a0, a1, n, pm, offset=0.0003):
    """Collider sectors of the annulus r_in..r_out from angle a0 to a1 (degrees); the inner chords clear r_in."""
    da = (a1 - a0) / n
    ri = r_in / math.cos(math.radians(da) / 2)
    for k in range(n):
        b0, b1 = math.radians(a0 + da * k), math.radians(a0 + da * (k + 1))
        pts = [[r * math.cos(a), r * math.sin(a), z] for a in (b0, b1) for r in (ri, r_out) for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, pm=pm, offset=offset)


def _q(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return Gf.Quatf(float(math.cos(h)), 0.0, 0.0, float(math.sin(h)))


def _lug_boxes(side):
    """A lug's four walls round its square hole, in the lug's frame (its centre, the ring's bottom plane): (name, lo, hi)."""
    rx, ty = LUG_SZ[0] / 2, LUG_SZ[1] / 2; h = HOLE / 2
    return [("In", (-rx, -ty, 0.0), (-h, ty, RING_T)), ("Out", (h, -ty, 0.0), (rx, ty, RING_T)),
            ("Near", (-h, -ty, 0.0), (h, -h, RING_T)), ("Far", (-h, h, 0.0), (h, ty, RING_T))]




# --------------------------------------------------------------------------------------------------- the task parts
def _cyl(r, z0, z1, n=32, ch=0.0):
    """Points of an n-gon cylinder, its top edge chamfered by ch."""
    ring = lambda rr, z: [[rr * math.cos(2 * math.pi * k / n), rr * math.sin(2 * math.pi * k / n), z] for k in range(n)]   # noqa: E731
    return ring(r, z0) + ring(r, z1) if not ch else ring(r, z0) + ring(r, z1 - ch) + ring(r - ch, z1)


def _pocket_block(A, P, half_x, half_y, cx, z0, z1, mat, pm):
    """The top layer z0..z1 of a block |x| <= half_x, |y| <= half_y with the key's pocket at (cx, 0) through it: four bars
    round it, the long edges of the pocket's mouth chamfered."""
    a, b = cx - POCKET[0] / 2, cx + POCKET[0] / 2; w = POCKET[1] / 2
    for nm_, lo, hi in (("In", (-half_x, -half_y, z0), (a, half_y, z1)), ("Out", (b, -half_y, z0), (half_x, half_y, z1))):
        A.make_collider(A.hull(P + "/" + nm_, box_pts(lo, hi), mat), pm, .0003)
    for nm_, lo, hi, sign in (("Yp", (a, w, z0), (b, half_y, z1), -1), ("Ym", (a, -half_y, z0), (b, -w, z1), 1)):
        A.make_collider(A.chamfered_bar(P + "/" + nm_, lo, hi, 1, sign, POCKET_CH, mat=mat), pm, .0003)


def add_stand(A, spec):
    """The bolted stand with the shaft (static): base plate, square post turned with the key's pocket, the socket's wall,
    journal and stud."""
    sh = spec["shaft"]; sx, sy = sh["center_xy"]
    iron = A.mat("StandBlue", (.13, .25, .40), .5, .4); steel = A.mat("ShaftGround", (.72, .73, .75), .22, .95)
    dark = A.mat("BoltBlack", (.05, .05, .055), .4, .7); seat = A.mat("SeatMachined", (.50, .52, .54), .3, .9)
    pm = A.pmat("stand_steel", .3, .25); pj = A.pmat("journal_oiled", .10, .08, "min")
    P = ROOT + "/Stand"; hs = SEAT_Z - BT
    A.xform(P, (sx, sy, BT), 0.0)
    A.box(P + "/Base", (0, 0, BASE[2] / 2), BASE, iron, .002)
    A.collider_box(P + "/BaseCol", (0, 0, BASE[2] / 2), BASE, pm, .0005)
    for k, (u, v) in enumerate(((-1, -1), (1, -1), (-1, 1), (1, 1))):
        A.prism(P + f"/Bolt{k}", (u * 0.053, v * 0.053, BASE[2] + 0.003), 0.006, 0.006, dark, 6)
    Q = P + "/Post"; A.xform(Q, (0, 0, 0), sh["key_deg"])
    zp = hs - POCKET[2]
    A.box(Q + "/Body", (0, 0, (BASE[2] + zp) / 2), (2 * POST, 2 * POST, zp - BASE[2]), iron, .0005)
    A.collider_box(Q + "/BodyCol", (0, 0, (BASE[2] + zp) / 2), (2 * POST, 2 * POST, zp - BASE[2]), pm, .0003)
    _pocket_block(A, Q + "/Top", POST, POST, KEY_R, zp, hs, seat, pm)
    A.box(Q + "/PocketShade", (KEY_R, 0, zp + 0.0002), (POCKET[0] - 0.0004, POCKET[1] - 0.0004, 0.0003), A.mat("PocketDark", (.04, .04, .045), .7), .0001)
    S.ring_colliders(A, Q + "/SocketWall", (0, 0), SOCK_RI, SOCK_RO, hs, hs + SOCK_H, pm, n=36, visual_mat=iron)
    _hull(A, P + "/JournalCol", _cyl(JOURNAL_R, hs, hs + JOURNAL_TOP, 32, 0.0015), pm=pj)
    _hull(A, P + "/Journal", _cyl(JOURNAL_R, hs, hs + JOURNAL_TOP, 48, 0.0015), steel)
    _hull(A, P + "/StudCol", _cyl(STUD_R, hs + JOURNAL_TOP - 0.001, hs + STUD_TOP, 20, 0.001), pm=pj)
    _hull(A, P + "/Stud", _cyl(STUD_R, hs + JOURNAL_TOP - 0.001, hs + STUD_TOP, 24, 0.001), dark)
    A.prism(P + "/Groove", (0, 0, hs + PUL_H + RING_T / 2 + 0.00005), JOURNAL_R + 0.00002, RING_T + 0.0004, dark, 48)


def add_beside(A, spec):
    """The parts tray (a floor and four walls), the grey mat for the big old parts, the key rack: all static."""
    t = spec["tray"]; T = ROOT + "/Tray"; IX, IY = TRAY_IN; W = TRAY_WALL
    blue = A.mat("TrayBlue", (.10, .30, .62), .45); pmt = A.pmat("tray_pp", .5, .4)
    A.xform(T, (*t["center_xy"], BT), 0.0)
    for nm_, c, sz in (("Floor", (0, 0, TRAY_FLOOR / 2), (IX + 2 * W, IY + 2 * W, TRAY_FLOOR)),
                       ("WallXm", (-(IX + W) / 2, 0, TRAY_H / 2), (W, IY + 2 * W, TRAY_H)), ("WallXp", ((IX + W) / 2, 0, TRAY_H / 2), (W, IY + 2 * W, TRAY_H)),
                       ("WallYm", (0, -(IY + W) / 2, TRAY_H / 2), (IX, W, TRAY_H)), ("WallYp", (0, (IY + W) / 2, TRAY_H / 2), (IX, W, TRAY_H))):
        A.box(T + "/" + nm_, c, sz, blue, .001); A.collider_box(T + "/Col" + nm_, c, sz, pmt, .0005)
    m = spec["mat"]; M = ROOT + "/Mat"
    A.xform(M, (*m["center_xy"], BT), 0.0)
    A.box(M + "/Rubber", (0, 0, MAT[2] / 2), MAT, A.mat("MatGrey", (.33, .34, .35), .85), .0005)
    A.collider_box(M + "/RubberCol", (0, 0, MAT[2] / 2), MAT, A.pmat("mat_rubber", .7, .6), .0005)
    r = spec["rack"]; R = ROOT + "/Rack"; zp = RACK[2] - POCKET[2]
    wood = A.mat("RackBrass", (.70, .56, .28), .35, .8); pm = A.pmat("stand_steel", .3, .25)
    A.xform(R, (*r["center_xy"], BT), r["yaw_deg"])
    A.box(R + "/Bottom", (0, 0, zp / 2), (RACK[0], RACK[1], zp), wood, .0003)
    A.collider_box(R + "/BottomCol", (0, 0, zp / 2), (RACK[0], RACK[1], zp), pm, .0003)
    _pocket_block(A, R + "/Top", RACK[0] / 2, RACK[1] / 2, 0.0, zp, RACK[2], wood, pm)


def _wide_sectors(A, path, r_in, r_out, z0, z1, a0, a1, n, pm):
    """Collider sectors as _sectors makes them, but wide, each with a round outside: few seams for a tool to catch on."""
    da = math.radians((a1 - a0) / n); ri = r_in / math.cos(da / 2)
    for k in range(n):
        b = math.radians(a0) + da * k
        poly = [(ri * math.cos(t), ri * math.sin(t)) for t in (b, b + da)] + [(r_out * math.cos(b + da * i / 6), r_out * math.sin(b + da * i / 6)) for i in range(7)]
        _hull(A, path + f"{k:02d}", [[x, y, z] for x, y in poly for z in (z0, z1)], pm=pm)


def add_pulley(A, name, xyz, yaw_deg, worn):
    """A flat-belt pulley: a rim, a hub boss under it, a bore, a slot for the key across the boss's underside at its +x, a
    white line on its top and rim above the slot. Colliders: rings of convex sectors and two fillers beside the slot."""
    P = PARTS[name]
    prim = S._rigid(A, P, xyz, yaw_deg, PUL_MASS)
    mapi = UsdPhysics.MassAPI(prim)
    mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(1.6e-4, 1.6e-4, 2.0e-4)); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0.0205))
    rb = PhysxSchema.PhysxRigidBodyAPI(prim)                          # a tool's edge on a seam between two sectors gives sideways contacts
    rb.CreateMaxDepenetrationVelocityAttr(0.1); rb.CreateMaxContactImpulseAttr(MAX_CONTACT_N * PHYS_DT)     # that fight: bound them
    look = A.mat("PulleyWorn", (.34, .28, .23), .65, .6) if worn else A.mat("PulleyNew", (.74, .75, .77), .25, .95)
    pm = A.pmat("pulley_oiled", .20, .16, "min")
    _wide_sectors(A, P + "/ColRim", BORE_R, PUL_R, RIM_Z0, PUL_H, 0.0, 360.0, 8, pm)
    _wide_sectors(A, P + "/ColBoss", BORE_R, BOSS_R, SLOT_D, RIM_Z0, 0.0, 360.0, 12, pm)
    a0, w = 30.0, SLOT_W / 2
    _wide_sectors(A, P + "/ColFoot", BORE_R, BOSS_R, 0.0, SLOT_D, a0, 360.0 - a0, 10, pm)
    c, s = math.cos(math.radians(a0)), math.sin(math.radians(a0)); ri, ro = BORE_R / math.cos(math.radians(7.5)), BOSS_R
    for nm_, g in (("P", 1.0), ("M", -1.0)):
        poly = [(math.sqrt(ri ** 2 - w ** 2), w), (math.sqrt(ro ** 2 - w ** 2), w), (ro * math.cos(math.radians(19)), ro * math.sin(math.radians(19))),
                (ro * c, ro * s), (ri * c, ri * s)]
        pts = [[x, g * y, z] for x, y in poly for z in (0.0, SLOT_D)]
        _hull(A, P + "/ColSlot" + nm_, pts, pm=pm); _hull(A, P + "/SlotSide" + nm_, pts, look)
    _tube(A, P + "/Rim", PUL_R, BORE_R, RIM_Z0, PUL_H, look, n=72)
    _tube(A, P + "/Boss", BOSS_R, BORE_R, SLOT_D, RIM_Z0, look)
    _arc(A, P + "/Foot", BORE_R, BOSS_R, 0.0, SLOT_D, a0, 360.0 - a0, look)
    _tube(A, P + "/HubFace", HUB_R, HUB_R - 0.0006, PUL_H - 0.0001, PUL_H + 0.0001, A.mat("HubLine", (.10, .10, .11), .5))
    white = A.mat("PaintWhite", (.93, .93, .90), .6)
    A.box(P + "/MarkTop", (0.0255, 0, PUL_H), (0.0120, 0.0020, 0.0002), white, .00005)
    A.box(P + "/MarkRim", (PUL_R, 0, (RIM_Z0 + PUL_H) / 2), (0.0004, 0.0020, PUL_H - RIM_Z0 - 0.001), white, .00005)


def add_key(A, name, xyz, yaw_deg, worn):
    """A drive key: a bar standing upright (its frame: the middle of its underside, x = radial), all ends chamfered."""
    K = PARTS[name]
    prim = S._rigid(A, K, xyz, yaw_deg, KEY_MASS)
    mapi = UsdPhysics.MassAPI(prim); mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-6, 1e-6, 1e-6)); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, KEY[2] / 2))
    hx, hy, h = KEY[0] / 2, KEY[1] / 2, KEY[2]; c = 0.0005
    pts = [[u * (hx - d), v * (hy - d), z] for u in (-1, 1) for v in (-1, 1) for d, z in ((c, 0.0), (0.0, c), (0.0, h - c / 2), (c / 2, h))]
    look = A.mat("KeyWorn", (.30, .22, .16), .6, .7) if worn else A.mat("KeyBright", (.80, .81, .82), .2, .95)
    _hull(A, K + "/Body", pts, look)
    _hull(A, K + "/Col", pts, pm=A.pmat("key_steel", .45, .40, "min"))


def _art_root(A, path, iters=32):
    art = UsdGeom.Xform.Define(A.stage, path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(iters); pa.CreateSolverVelocityIterationCountAttr(4)


def add_cap(A, spec):
    """The guard cap with its captive nut: a floating articulation (the cap the root link). The cap: a skirt round the
    circlip, a web with the stud's hole, a deep well; the nut: six sectors round the stud's hole, on a revolute joint
    (loosen-nut-in-counterbore's friction drive and one-way limits)."""
    st = A.stage; sx, sy = spec["shaft"]["center_xy"]; z0 = spec["cap"]["bottom_z"]; n = spec["nut"]
    _art_root(A, CAP_ART)
    alu = A.mat("CapAlu", (.62, .64, .67), .35, .85); zinc = A.mat("NutZinc", (.80, .74, .50), .3, .9); pm = A.pmat("cap_alu", .40, .35)
    C = PARTS["cap"]; cp = S._rigid(A, C, (sx, sy, z0), 0.0, CAP_MASS)
    mapi = UsdPhysics.MassAPI(cp); mapi.CreateDiagonalInertiaAttr(Gf.Vec3f(9e-5, 9e-5, 8e-5)); mapi.CreateCenterOfMassAttr(Gf.Vec3f(0, 0, 0.024))
    z1, z2 = CAV_H, CAV_H + WEB_T
    for nm_, ri, za, zb in (("Skirt", CAV_R, 0.0, z1), ("Web", WEB_HOLE, z1, z2), ("Well", WELL_R, z2, CAP_H)):
        _sectors(A, C + "/Col" + nm_, ri, CAP_R, za, zb, 0.0, 360.0, 24, pm)
        _tube(A, C + "/" + nm_, CAP_R, ri, za, zb, alu, n=64)
    _tube(A, C + "/Washer", 0.0080, WEB_HOLE, z2, z2 + WASHER_T, zinc)
    N = PARTS["nut"]; np_ = S._rigid(A, N, (sx, sy, z0 + NUT_Z), n["rest_deg"], NUT_MASS)
    UsdPhysics.MassAPI(np_).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 2e-6))
    pn = A.pmat("nut_zinc", .35, .3)
    for k in range(6):
        a, b = math.radians(60 * k), math.radians(60 * (k + 1))
        pts = [[r * math.cos(t), r * math.sin(t), z] for t in (a, b) for r in (NUT_HOLE / math.cos(math.pi / 6), NUT_R) for z in (0.0, NUT_H)]
        _hull(A, N + f"/Col{k}", pts, pm=pn); _hull(A, N + f"/Vis{k}", pts, zinc)
    jt = UsdPhysics.RevoluteJoint.Define(st, NUT_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(C)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(N)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(NUT_Z))); jt.CreateLocalRot0Attr().Set(_q(n["rest_deg"]))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(0.02); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(n["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.5, LIMIT_DEG) if n["loosen_sign"] > 0 else (-LIMIT_DEG, 0.5)
    jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)


def add_circlip(A, spec):
    """The circlip of circlip-off-the-shaft: a floating articulation (band = root link; two lugs on spring slides)."""
    st = A.stage; r = spec["ring"]; cx, cy = r["center_xy"]; yaw = r["lug_dir_deg"]; z0 = r["bottom_z"]
    _art_root(A, RING_ART)
    spring = A.mat("SpringSteelBlue", (.10, .12, .16), .25, .9)
    pm_r = A.pmat("circlip_oily", .15, .12, "min")                     # oily spring steel: friction does not spread it
    RP = PARTS["ring"]
    rp = S._rigid(A, RP, (float(cx), float(cy), float(z0)), yaw, RING_MASS)
    UsdPhysics.MassAPI(rp).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 2e-5))
    _arc(A, RP + "/Band", RING_RI, RING_RO, 0.0, RING_T, BAND_A, 360.0 - BAND_A, spring, 56)
    _sectors(A, RP + "/Col", RING_RI_COL, RING_RO, 0.0, RING_T, BAND_A, 360.0 - BAND_A, 28, pm_r, 0.0002)
    for side, path, jp in ((1, PARTS["lug_l"], SLIDE_L), (-1, PARTS["lug_r"], SLIDE_R)):
        lx, ly = LUG_C[0], side * LUG_C[1]
        wx, wy = _rot(yaw, lx, ly)
        lp = S._rigid(A, path, (float(cx + wx), float(cy + wy), float(z0)), yaw, LUG_MASS)
        UsdPhysics.MassAPI(lp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 4e-6))
        for nm_, lo, hi in _lug_boxes(side):
            c = [(a + b) / 2 for a, b in zip(lo, hi)]; sz = [b - a for a, b in zip(lo, hi)]
            A.box(path + "/" + nm_, tuple(c), tuple(sz), spring, .0001)
            _hull(A, path + "/Col" + nm_, box_pts(lo, hi), pm=pm_r, offset=0.0005)
        sj = UsdPhysics.PrismaticJoint.Define(st, jp)
        sj.CreateBody0Rel().SetTargets([Sdf.Path(RP)]); sj.CreateBody1Rel().SetTargets([Sdf.Path(path)])
        sj.CreateAxisAttr("Y"); sj.CreateCollisionEnabledAttr(False)
        sj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), 0.0)); sj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
        sj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); sj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        sj.CreateLowerLimitAttr(0.0 if side > 0 else -TRAVEL); sj.CreateUpperLimitAttr(TRAVEL if side > 0 else 0.0)
        dv = UsdPhysics.DriveAPI.Apply(sj.GetPrim(), "linear")
        dv.CreateTypeAttr("force"); dv.CreateStiffnessAttr(float(r["stiffness_N_per_m"])); dv.CreateDampingAttr(10.0)
        dv.CreateTargetPositionAttr(float(-side * PRELOAD)); dv.CreateMaxForceAttr(1.0e3)


def _world_joint(stage, kind, path, part, pos, quat, brk=None, brk_t=None, in_art=False):
    """A joint world -> part at the part's pose pos, quat (Gf.Quatf)."""
    k = kind.Define(stage, path)
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[part])])
    k.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos))); k.CreateLocalRot0Attr(quat)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    PhysxSchema.PhysxJointAPI.Apply(k.GetPrim())
    if brk is not None:
        k.CreateBreakForceAttr(float(brk)); k.CreateBreakTorqueAttr(float(brk_t))
    k.CreateExcludeFromArticulationAttr(bool(in_art)); k.CreateJointEnabledAttr(True)
    return k


def _press_fit(stage, path, part, pos, quat, force_N):
    """The press fit as Coulomb friction: a D6 joint, every axis free, with saturated velocity-0 drives along the shaft
    (the hidden force) and about it and across it (it turns and rocks stiffly)."""
    k = _world_joint(stage, UsdPhysics.Joint, path, part, pos, quat); k.CreateCollisionEnabledAttr(True)
    for axis, damp, cap in (("transZ", 1.0e5, force_N), ("rotZ", 1.0e2, 1.5), ("rotX", 1.0e2, 0.3), ("rotY", 1.0e2, 0.3)):
        d = UsdPhysics.DriveAPI.Apply(k.GetPrim(), axis)
        d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(damp); d.CreateTargetVelocityAttr(0.0)
        d.CreateMaxForceAttr(float(cap))


def post_build(H, spec):
    """The declared world joints as the scene starts: the cap's thread, the circlip's groove, the old key's seat and the old
    pulley's press fit (see the module's docstring; extra_state changes them)."""
    st = H["stage"]; sh = spec["shaft"]; sx, sy = sh["center_xy"]; p = spec["pocket"]; r = spec["ring"]
    k = _world_joint(st, UsdPhysics.FixedJoint, THREAD_J, "cap", (sx, sy, spec["cap"]["bottom_z"]), Gf.Quatf(1, 0, 0, 0), 1e6, 1e6, True)
    k.CreateCollisionEnabledAttr(True)
    _world_joint(st, UsdPhysics.FixedJoint, GROOVE_J, "ring", (sx, sy, r["bottom_z"]), _q(r["lug_dir_deg"]), 1e6, 1e6, True).CreateCollisionEnabledAttr(False)
    k = _world_joint(st, UsdPhysics.Joint, KEYSEAT_J, "old_key", (*p["center_xy"], p["floor_z"]), _q(p["yaw_deg"]), spec["key"]["seat_N"], 1e4)
    la = UsdPhysics.LimitAPI.Apply(k.GetPrim(), "transZ"); la.CreateLowAttr(-0.001); la.CreateHighAttr(0.0002); k.CreateCollisionEnabledAttr(True)
    _press_fit(st, FIT_J + "_old_pulley_0", "old_pulley", (sx, sy, SEAT_Z + 0.0001), _q(sh["key_deg"]), spec["pulley"]["pull_off_N"])
    return {"joints": [THREAD_J, GROOVE_J, KEYSEAT_J, FIT_J + "_old_pulley_0"]}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    for key, nm in (("/Stand/", "stand"), ("/Tray/", "tray"), ("/Mat/", "mat"), ("/Rack/", "rack"), ("/Bench/", "bench")):
        if ROOT + key in p: return nm
    return None


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def on_contact_wants(n0, n1):
    return "new_pulley" in (n0, n1) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def on_contact(env, n0, n1, points, friction=()):
    """The load a tool puts down on the new pulley outside its hub: the vertical part of its contact impulses (normal and
    friction) on the pulley's top face (its upper 2 mm) at r > 18 mm, summed between two trace rows."""
    s = env.part_state("new_pulley"); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"])
    for pts in (points, friction):
        for pos, imp in pts:
            d = R.T @ (np.asarray(pos, float) - p)
            if d[2] > PUL_H - 0.002 and math.hypot(d[0], d[1]) > HUB_R:
                env._hub_out = getattr(env, "_hub_out", 0.0) + abs(float(imp[2]))


def nut_deg(env):
    """The nut's turn from its rest in the cap (deg, counter-clockwise +), unwrapped from the two links' poses."""
    st = env._ps; a = _yaw(_R(env.part_state("cap")["quat_wxyz"]).T @ _R(env.part_state("nut")["quat_wxyz"]))
    if st["nut_prev"] is None:
        st["nut_prev"] = env.spec["nut"]["rest_deg"]
    st["nut"] += (a - st["nut_prev"] + 180.0) % 360.0 - 180.0; st["nut_prev"] = a
    return st["nut"]


def ring_spread(env):
    """How far each lug is spread from its rest place (mm)."""
    s = env.part_state("ring"); p = np.asarray(s["pos"], float); y = _R(s["quat_wxyz"])[:, 1]
    return [1000.0 * (g * float(y @ (np.asarray(env.part_state(n)["pos"], float) - p)) - LUG_C[1]) for n, g in (("lug_l", 1), ("lug_r", -1))]


def on_shaft(env, name):
    """A pulley on the shaft: its underside's height above the seat (m), the axis offset there (m), its tilt (deg)."""
    s = env.part_state(name); p = np.asarray(s["pos"], float); R = _R(s["quat_wxyz"]); sh = env.spec["shaft"]
    return float(p[2]) - SEAT_Z, math.hypot(p[0] - sh["center_xy"][0], p[1] - sh["center_xy"][1]), math.degrees(math.acos(max(-1.0, min(1.0, float(R[2, 2])))))


def _state(env):
    st = getattr(env, "_ps", None)
    if st is None:
        st = env._ps = {"nut": 0.0, "nut_prev": None, "cap_free": False, "spread": False, "changes": [], "n": 1,
                        "fit": {"old_pulley": FIT_J + "_old_pulley_0", "new_pulley": None}}
    return st


def _set_enabled(env, path, on):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))


def extra_state(env):
    """30 Hz: nut_loosened_deg (+ = the loosening way), cap_free (latched: the thread let go at 720 deg), lug_spread_mm,
    ring_spread (latched: 0.7 mm each), old_fit / new_fit (the press fit holds that pulley now), hub_out_impulse_Ns (see
    on_contact). It makes the declared mechanisms' changes and logs an event for each."""
    st = _state(env); sp = env.spec; t = round(float(env.world.current_time), 4)
    d = sp["nut"]["loosen_sign"] * nut_deg(env)
    if not st["cap_free"] and d >= LOOSE_DEG:
        st["cap_free"] = True; _set_enabled(env, THREAD_J, False)
        st["changes"].append({"joint": THREAD_J, "change": "disabled (nut two turns loose)", "t": t})
        env.event("cap_free", turned_deg=round(d, 1), label="the nut is off its thread: the guard cap is free")
    spread = ring_spread(env)
    if not st["spread"] and min(spread) >= 1000.0 * FREE_AT:
        st["spread"] = True; j = UsdPhysics.Joint(env.stage.GetPrimAtPath(GROOVE_J))
        j.GetBreakForceAttr().Set(LOOSE_BREAK_N); j.GetBreakTorqueAttr().Set(0.01)
        st["changes"].append({"joint": GROOVE_J, "change": "breakForce -> 0.3 N (lugs spread)", "t": t})
        env.event("ring_spread", spread_mm=[round(v, 2) for v in spread], label="the lugs are spread: the circlip is out of its groove")
    for name, key in (("old_pulley", "pull_off_N"), ("new_pulley", "press_on_N")):
        up, off, tilt = on_shaft(env, name); fit = st["fit"][name]
        if fit and (up > FIT_LEN + 0.0005 or off > 0.002):
            _set_enabled(env, fit, False); st["fit"][name] = None
            st["changes"].append({"joint": fit, "change": "disabled (pulley off the fit)", "t": t})
            env.event("press_fit_left", part=name, up_mm=round(1000 * up, 2), label="the pulley is off its press fit")
        elif not fit and up < FIT_LEN and off < 0.001 and tilt < 3.0:
            path = f"{FIT_J}_{name}_{st['n']}"; st["n"] += 1; s = env.part_state(name); q = s["quat_wxyz"]
            _press_fit(env.stage, path, name, s["pos"], Gf.Quatf(*map(float, q)), sp["pulley"][key])
            st["fit"][name] = path; st["changes"].append({"joint": path, "change": "created (pulley on the fit)", "t": t})
            env.event("press_fit_entered", part=name, up_mm=round(1000 * up, 2), label="the pulley is on its press fit")
    out = getattr(env, "_hub_out", 0.0); env._hub_out = 0.0
    return {"nut_loosened_deg": round(d, 2), "cap_free": st["cap_free"], "lug_spread_mm": [round(v, 3) for v in spread], "ring_spread": st["spread"],
            "old_fit": bool(st["fit"]["old_pulley"]), "new_fit": bool(st["fit"]["new_pulley"]), "hub_out_impulse_Ns": round(out, 5)}


def hud(env):
    try:
        up = 1000.0 * on_shaft(env, "new_pulley")[0]
        return f"Measured: nut {env.spec['nut']['loosen_sign'] * env._ps['nut']:.0f} deg loose (720 frees it); new pulley {up:.1f} mm above the seat"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; st = _state(env); objs = {}
    for k in PARTS:
        s = env.part_state(k)
        objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist(), "yaw_deg": round(_yaw(_R(s["quat_wxyz"])), 3)}
    objs["cap"].update(diameter_m=2 * CAP_R, height_m=CAP_H, well_diameter_m=2 * WELL_R, well_floor_m=CAV_H + WEB_T, mass_kg=CAP_MASS,
                       note="pos = the middle of its underside; the nut is captive at the bottom of its well (well_floor_m above pos)")
    objs["nut"].update(af_m=NUT_AF, h_m=NUT_H, turned_deg=round(st["nut"], 2),
                       note="pos = the middle of its underside; a corner points along yaw_deg; turned_deg = its turn in the cap from rest, "
                            "counter-clockwise +; which way loosens and how hard it turns are not reported")
    s = env.part_state("ring"); R = _R(s["quat_wxyz"])
    holes = [np.round(np.asarray(env.part_state(n)["pos"], float) + R[:, 2] * RING_T, 5).tolist() for n in ("lug_l", "lug_r")]
    objs["ring"].update(lug_holes_xyz=holes, lug_spread_mm=[round(v, 3) for v in ring_spread(env)], thickness_m=RING_T, lug_hole_m=HOLE,
                        outer_diameter_m=2 * RING_RO, note="the circlip; pos = the centre of its underside; its x axis (yaw_deg) points to the gap "
                        "between the lugs; both lugs spread 0.7 mm free it; how hard they spring back is not reported")
    for k in ("old_pulley", "new_pulley"):
        objs[k].update(diameter_m=2 * PUL_R, height_m=PUL_H, rim_underside_m=RIM_Z0, boss_diameter_m=2 * BOSS_R, bore_diameter_m=2 * BORE_R,
                       slot_m=[SLOT_W, SLOT_D], hub_diameter_m=2 * HUB_R, mass_kg=PUL_MASS,
                       note="pos = the middle of its boss's underside; the key slot is at yaw_deg; the press fit's forces are not reported")
    for k in ("old_key", "new_key"):
        objs[k].update(size_m=list(KEY), note="pos = the middle of its underside; it stands upright, its 8 mm side along yaw_deg")
    sh = sp["shaft"]
    fx = {"shaft": {**{k: sh[k] for k in ("center_xy", "seat_z", "journal_top_z", "stud_top_z")}, "journal_diameter_m": 2 * JOURNAL_R, "stud_diameter_m": 2 * STUD_R,
                    "note": "seat_z = the floor of the stand's round socket, where the pulley's boss seats"},
          "stand": {"base_size_m": list(BASE), "socket_inner_diameter_m": 2 * SOCK_RI, "socket_outer_diameter_m": 2 * SOCK_RO, "socket_wall_top_z": round(SEAT_Z + SOCK_H, 5)},
          "key_pocket": {**sp["pocket"], "top_z": SEAT_Z}, "key_rack": {**sp["rack"], "pocket": list(POCKET)},
          "tray": sp["tray"], "mat": sp["mat"], "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "No pose writes to parts."}


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The bay's fixed cameras (640 x 480, RGB + depth), mounted where a maintenance cell would have them; they do not
    follow the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "stand_top": ((0.56, -0.06, BT + 0.42), (0.50, 0.06, SEAT_Z), 30.0),      # from above, into the cap's well and the socket
        "stand_side": ((0.74, 0.30, BT + 0.16), (0.50, 0.06, BT + 0.05), 30.0),
        "tray_and_mat": ((0.50, -0.56, BT + 0.42), (0.48, -0.25, BT), 24.0),
        "new_parts": ((0.60, 0.44, BT + 0.38), (0.36, 0.24, BT), 26.0),           # the new pulley and the key rack
    }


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
