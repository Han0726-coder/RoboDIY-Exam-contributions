"""Scene module of the RoboDIY Exam task load-and-balance-the-centrifuge.

Load a benchtop centrifuge and get it ready to spin: rotor lid off, the sample tube closed and into the rotor opposite its
balance, a tube without a partner out, rotor lid back on, rotor brake released. On one lab bench (top z = 0.80, robot base
on a riser plate at z = 0.812; metres, Z up):
  * the centrifuge (static): a chamber 190 mm across under a flat deck, its big lid standing open behind it. The rotor lid's
    top lies 46 mm below the deck, the mouths of the rotor's bores 70 mm: the hand does not enter the chamber;
  * the rotor: a funnel of eight flat faces, in each a bore that leans inwards by 45 degrees (tubes stand in it with their
    caps towards the axis). In one bore stands the balance tube (blue cap), 90 degrees from it one without a partner (yellow
    cap). Each bore ends on a rubber cushion; how deep it lies in the bore opposite the balance is hidden;
  * the rotor lid: a flat disc with a recess in its middle; in it a small captive wing nut on the rotor's stud;
  * a rack: 4 x 5 snap-cap tubes, all grey and static but one at an inner place (orange cap, its lid only half closed), and
    one free well apart from them;
  * a pinhole in the deck with the button that releases the rotor's brake at its bottom; a mat for the rotor lid.
Everything a part or a tool can touch is a real PhysX collider; the room and the outer skins are visual.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  RotorArt     the rotor on a revolute joint to the world with a friction drive: the brake (6 N m) until the button is pressed,
               then 2 mN m: it turns freely;
  NutArt       the captive wing nut on its washer, on a revolute joint: a friction drive (the hidden torque while the thread holds,
               0.03 N m when it is undone) and a stop at the seat; which way it undoes is hidden. NutHeld (fixed) keeps the
               washer in the rotor lid's recess;
  ThreadN      fixed joint rotor -> lid: the thread. Off when the nut has been undone one full turn; the next one is placed at
               the lid's pose and switched on when the lid sits on the rotor and the undone nut is turned at least 15 deg back on;
  KeeperFlex   D6 rotor -> slotted retaining band: three clip mounts represented by one 2.4 N/mm axial
               spring. Only the outward ear/ledge resultant above 9 N over 0.1 s unhooks the band;
  Seal         D6 rotor -> lid: a velocity-0 drive along the axis capped at the hidden seal; off once 3 mm up;
  CapHinge     revolute orange tube -> its snap lid, 0 to 60 deg;
  CapHalf      D6 tube -> snap lid that locks only the hinge's turn, 10 deg open; off once a tool has pushed the lid down with
               more than the hidden moment for 4 steps (17 ms) running;
  CapShut      the same at 0 deg: on once the lid is down (it has clicked shut);
  Button       D6 world -> button: 3 mm of travel against a hidden spring; 1.6 mm in for 0.2 s releases the brake.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema, PhysicsSchemaTools

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "load-and-balance-the-centrifuge"
TITLE = "Centrifuge run: rotor lid, tilted tubes and balance"
GOAL = ("Get the centrifuge ready to spin: close the orange tube and put it into the rotor opposite the blue one, move the yellow "
        "tube to the rack, screw the rotor lid back on and release the rotor's brake.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 310000
FOOTER = ("Tool change and 3D print = assumed black-box service (print time charged) · wing nut, thread, seal, snap lid, brake and its "
          "button = declared joints (forces and thread hand hidden)")
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Hidden: keeper clocking, thread lead and hand, nut torque, seal, snap, bore depth and brake spring."
BT = 0.80                                     # bench top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.74, -0.86, 1.86), (0.41, 0.03, 0.86), 31.0)
PIP_OFF = (-0.07, -0.13, 0.24)
PIP_FOCAL = 42.0
MECH = ROOT + "/Mech"
ROTOR_ART, NUT_ART = MECH + "/RotorArt", MECH + "/NutArt"
PARTS = {"rotor": ROTOR_ART + "/Rotor", "cover": ROOT + "/Cover", "wingnut": NUT_ART + "/Wingnut", "orange": ROOT + "/Tubes/Orange",
         "snapcap": ROOT + "/Tubes/SnapCap", "yellow": ROOT + "/Tubes/Yellow", "balance": ROOT + "/Tubes/Balance"}
SEALABLE = {k: k == "cover" for k in PARTS}
DECLARED_JOINTS = [MECH + "/"]
TURN_J, NUT_J, THREAD_J, SEAL_J = ROTOR_ART + "/Turn", NUT_ART + "/NutTurn", MECH + "/Thread", MECH + "/Seal"
HELD_J = MECH + "/NutHeld"
HINGE_J, HALF_J, SHUT_J, BUTTON, BUTTON_J = (MECH + "/" + n for n in ("CapHinge", "CapHalf", "CapShut", "ButtonBody", "Button"))
DAMAGE_MARKS = {"sample_wall_buckled": PARTS["orange"] + "/StressCreases",
                "button_carrier_cracked": BUTTON + "/Split"}
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

# ---- the centrifuge's housing (heights above the bench)
HALF, CHAMBER_R, FLOOR_H, DECK_H = 0.112, 0.095, 0.012, 0.145        # half its side, the chamber's radius, floor, deck
CONSOLE_W = 0.038                             # the strip of deck in front of it with the pinhole
LID_X, LID_T, LID_H = 0.140, 0.016, 0.200     # the big lid standing open: its face from the axis, thick, above the deck
HOLE_R, HOLE_BLOCK, HOLE_X = 0.0025, 0.030, 0.131   # the pinhole; its block; its place in front of the axis
BTN_R, BTN_H, TRAVEL, PRESSED, HOLD_S = 0.0020, 0.006, 0.0030, 0.0016, 0.2
# ---- the rotor (its frame: on the axis at the height of the bores' mouths, x towards the bore opposite the balance)
MOUTH_H, MOUTH_R, SEAT_UP = 0.075, 0.040, 0.020      # the mouths' height above the bench, radius; the lid's seat above them
BORE_R, MOUTH_CH, PLATE_T = 0.0083, 0.0015, 0.004    # a bore; its mouth's chamfer; the faces' thickness
FACE_R = (0.022, 0.060)                       # a face runs between these radii
RIM_R, STUD_R, STUD_UP = 0.066, 0.004, 0.016
ROTOR_MASS, BRAKE_NM, FREE_NM = 1.2, 6.0, 0.002
C45 = math.sqrt(0.5)
# ---- the tubes (frame: the middle of the bottom, z to the cap)
BODY_R, TIP_R, TIP_H, NECK_L = 0.0075, 0.0040, 0.009, 0.0540         # NECK_L: bottom to the rim's underside
RIM_T, CAP_R, CAP_T = 0.0025, 0.0085, 0.0035                         # the rim, the cap: the same radius
TUBE_L = NECK_L + RIM_T + CAP_T               # 60 mm in all
TUBE_MASS, CAP_MASS, TUBE_MU = 0.030, 0.006, 0.20
HALF_DEG = 10.0                               # how far the orange tube's lid stands open
PROUD = 0.012                                 # how far a tube stands out of its bore; opposite the balance: hidden
# ---- the rotor lid (frame: the middle of its plate's underside) and its wing nut (frame: the middle of its underside)
COVER_R, COVER_T, REC_R, REC_RO, REC_D = 0.066, 0.004, 0.018, 0.022, 0.020
REC_FLOOR, COVER_HOLE, COVER_MASS = 0.003, 0.0050, 0.25
HUB_R, HUB_H, WING = 0.0062, 0.014, (0.0155, 0.00125, 0.001, 0.0135)  # the hub; the wings: half-length, half-thickness, from, to
NUT_UP = COVER_T - REC_D + 0.0018             # its underside in the lid's frame (on a washer)
NUT_MASS, LOOSE_DEG, LIMIT_DEG, ENGAGE_DEG, CATCH_DEG, SLACK_NM, THREADS = 0.012, 360.0, 540.0, 345.0, 15.0, 0.03, 6
# ---- the rack
COLS, ROWS, PX, PY = 5, 4, 0.0205, 0.0230     # columns along x, rows along y (gaps between caps 3.5 and 6 mm)
BASE_T, PLATE_Z, FREE_DY = 0.006, (0.036, 0.046), 0.036
WELL_R = 0.0083
MAT_R, MAT_T = 0.080, 0.003


# Three lead-ins on the captive insert. A loose nut rides on their crests until it drops.
LEAD_PITCH_DEG, LEAD_WINDOW_DEG, LEAD_DROP = 120.0, 16.0, 0.0018
STRIP_DEG, WALL_N, BUTTON_DAMAGE_N = 14.0, 24.0, 34.0


# Thin wing crowns and a three-ear retaining collar. Angles are in degrees.
CROWN_H = 0.0048
CROWN_N, EAR_N = 21.0, 9.0
EAR_HALF_DEG, SLOT_HALF_DEG, PARK_DEG = 3.0, 9.0, 18.0
EAR_TOP, EAR_PLAY = 0.0024, 0.0011


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    u = lambda a, b: float(rng.uniform(a, b))      # noqa: E731
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    cx, cy = 0.52 + j(0.010), 0.10 + j(0.010)
    turn = 180.0 + j(25.0)                                            # where the bore opposite the balance points
    side = 2 if turn < 185.0 or rng.random() < 0.5 else 6             # the yellow tube's bore (45 deg each, counter-clockwise)
    hy = j(0.080)                                                     # the pinhole along the console
    rx, ry = 0.40 + j(0.010), -0.195 + j(0.008)
    row, col, fcol = int(rng.integers(1, ROWS - 1)), int(rng.integers(1, COLS - 1)), int(rng.integers(1, COLS - 1))
    hinge = u(0.0, 360.0)
    mx, my = 0.36 + j(0.010), 0.330 + j(0.008)
    rest = u(0.0, 180.0)
    sign = 1 if rng.random() < 0.5 else -1                            # hidden from here on
    torque, seal, snap = u(0.6, 1.0), u(6.0, 11.0), u(8.0, 14.0)
    proud = u(0.0100, 0.0135); btn_depth, btn_n = u(0.012, 0.020), u(6.0, 14.0)
    wells = [[rx + (c - (COLS - 1) / 2) * PX, ry + (r - (ROWS - 1) / 2) * PY] for r in range(ROWS) for c in range(COLS)]
    free = [wells[fcol][0], wells[0][1] - FREE_DY]; k = row * COLS + col
    return {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": round(BT + DECK_H + LID_H, 5),
        "centrifuge": {"center_xy": r5([cx, cy]), "deck_z": round(BT + DECK_H, 5), "chamber_r": CHAMBER_R},
        "rotor": {"mouth_z": round(BT + MOUTH_H, 5), "seat_z": round(BT + MOUTH_H + SEAT_UP, 5), "target_deg": round(turn, 3), "yellow_bore": side,
                  "proud_m": [round(proud if i == 0 else PROUD, 5) for i in range(8)]},
        "nut": {"rest_deg": round(rest, 3), "loosen_sign": sign, "friction_torque_Nm": round(torque, 4), "lead_deg": round(u(0, LEAD_PITCH_DEG), 3)},
        "cover": {"seal_N": round(seal, 3), "slot_deg": round(u(28.0, 92.0), 3)},
        "snapcap": {"snap_N": round(snap, 3)},
        "rack": {"center_xy": r5([rx, ry]), "wells_xy": [r5(w) for w in wells], "orange": k, "free_xy": r5(free), "hinge_deg": round(hinge, 3),
                 "base_top_z": round(BT + BASE_T, 5), "plate_top_z": round(BT + PLATE_Z[1], 5)},
        "button": {"hole_xy": r5([cx - HOLE_X, cy + hy]), "depth_m": round(btn_depth, 5), "force_N": round(btn_n, 3)},
        "mat": {"center_xy": r5([mx, my]), "r": MAT_R, "top_z": round(BT + MAT_T, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cover.slot_deg (angular phase of the retaining collar)", "nut.lead_deg (angular position of the lead-ins)", "nut.loosen_sign (which way the wing nut undoes)", "nut.friction_torque_Nm (how hard it turns)", "cover.seal_N (how hard the rotor lid's seal holds)",
                   "snapcap.snap_N (how hard the snap lid must be pressed)", "rotor.proud_m[0] (how deep the cushion lies in the bore opposite the balance)",
                   "button.depth_m, button.force_N (how deep the brake button sits and how hard its spring is)"],
    }


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only molecular-biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles, an
    incubator and a pipette stand on the bench. No task collision."""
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
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    A.box(P + "/Incubator/Body", (-0.18, 0.60, BT + 0.13), (0.28, 0.32, 0.26), A.mat("IncubatorGrey", (.78, .80, .82), .4, .2), .012)
    A.box(P + "/Incubator/Door", (-0.038, 0.60, BT + 0.14), (0.004, 0.24, 0.17), A.mat("IncubatorGlass", (.16, .20, .24), .15), .001)
    A.box(P + "/Pipettes/Base", (0.62, 0.64, BT + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.58 + 0.04 * i, 0.64, BT + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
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
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BT - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BT - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BT - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BT - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)


# --------------------------------------------------------------------------------------------------- geometry helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _cone(prof, n, cx=0.0, cy=0.0):
    """The points of a convex solid of revolution: prof = [(r, z), ...]."""
    return [[cx + x, cy + y, z] for r, z in prof for x, y in _poly(r, n)]


def _hull(A, path, pts, look=None, pm=None, offset=0.0003, frame=None):
    """A convex hull: seen (look), touched (pm) or both; frame = (origin, 3x3 axes) maps the points."""
    P = np.asarray(pts, float)
    if frame is not None:
        P = np.asarray(frame[0], float) + P @ np.asarray(frame[1], float).T
    h = A.hull(path, P, look)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if look is None:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring(A, path, prof, n, look=None, pm=None, offset=0.0003, frame=None, cx=0.0, cy=0.0):
    """n sectors of a shell of revolution, each one convex hull: prof = [(r_in, r_out, z), ...]; the inner chords clear r_in."""
    c = 1.0 / math.cos(math.pi / n)
    for k in range(n):
        a = (2 * math.pi * k / n, 2 * math.pi * (k + 1) / n)
        _hull(A, path + f"{k:02d}", [[cx + r * math.cos(b), cy + r * math.sin(b), z] for ri, ro, z in prof for b in a for r in (ri * c, ro)], look, pm, offset, frame)


def _holed(A, path, outer, prof, n, look=None, pm=None, offset=0.0003, frame=None, cx=0.0, cy=0.0):
    """A plate with a round hole at (cx, cy) in a convex outline (counter-clockwise): n wedges round the hole, each one convex
    hull. prof = [(r_hole, z), ...] (the hole may only widen towards the ends: chamfers)."""
    O = np.asarray(outer, float) - [cx, cy]; c = 1.0 / math.cos(math.pi / n)

    def hit(b):
        d = np.array([math.cos(b), math.sin(b)]); best = 1e9
        for p, q in zip(O, np.roll(O, -1, axis=0)):
            e = q - p; det = d[0] * -e[1] + d[1] * e[0]
            if abs(det) > 1e-12:
                t = (p[0] * -e[1] + p[1] * e[0]) / det; s = (d[0] * p[1] - d[1] * p[0]) / det
                if t > 1e-9 and -1e-9 <= s <= 1 + 1e-9:
                    best = min(best, t)
        return best * d
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        rim = [hit(a0), hit(a1)] + [p for p in O if (math.atan2(p[1], p[0]) - a0) % (2 * math.pi) < a1 - a0]
        z0, z1 = min(z for _, z in prof), max(z for _, z in prof)
        pts = [[cx + r * c * math.cos(b), cy + r * c * math.sin(b), z] for r, z in prof for b in (a0, a1)] + [[cx + p[0], cy + p[1], z] for p in rim for z in (z0, z1)]
        _hull(A, path + f"{k:02d}", pts, look, pm, offset, frame)


def _tube_mesh(A, path, prof, look, n=64):
    """A visual surface of revolution through prof = [(r, z), ...], seen from both sides."""
    pts = [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for r, z in prof for k in range(n)]
    return A.mesh(path, pts, [[m * n + k, m * n + (k + 1) % n, (m + 1) * n + (k + 1) % n, (m + 1) * n + k] for m in range(len(prof) - 1) for k in range(n)], look, double=True)


def _slab(A, path, c, sz, look, pm, bevel=.002):
    A.box(path, c, sz, look, bevel); A.collider_box(path + "Col", c, sz, pm, .0004)


def _box_poly(x0, x1, y0, y1):
    return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]]


def _part(A, name, pos, rot, mass, com, inertia, ang_damp=None):
    """A workpiece: a rigid body at pos, turned rot = (rx, ry, rz) degrees (about x first), with its mass properties."""
    prim = S.rigid(A, PARTS[name], tuple(float(v) for v in pos), 0.0, mass)
    UsdGeom.XformCommonAPI(prim).SetRotate(Gf.Vec3f(*[float(v) for v in rot]))
    m = UsdPhysics.MassAPI(prim); m.CreateCenterOfMassAttr(Gf.Vec3f(*com)); m.CreateDiagonalInertiaAttr(Gf.Vec3f(*inertia))
    if ang_damp is not None:
        PhysxSchema.PhysxRigidBodyAPI(prim).CreateAngularDampingAttr(ang_damp)
    return PARTS[name]


def _art_root(A, path):
    art = UsdGeom.Xform.Define(A.stage, path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    pa.CreateSleepThresholdAttr(0.0); pa.CreateStabilizationThresholdAttr(0.0)      # never asleep: it must feel what is done to its joints


def _friction_hinge(A, path, body0, body1, pos0, yaw0, damping, torque):
    """A revolute joint about z with a velocity-0 drive capped at torque: Coulomb friction."""
    jt = UsdPhysics.RevoluteJoint.Define(A.stage, path)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(body0)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(body1)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos0])); jt.CreateLocalRot0Attr().Set(_q((0, 0, 1), yaw0))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(float(damping)); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(torque)); PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    return jt


def _q(axis, deg):
    h = math.radians(deg) / 2; s = math.sin(h)
    return Gf.Quatf(math.cos(h), axis[0] * s, axis[1] * s, axis[2] * s)


# ------------------------------------------------------------------------------------------------------ the stations
def add_centrifuge(A, spec):
    """The housing (static): floor, chamber wall, console with the pinhole, the big lid standing open; the brake's button."""
    c = spec["centrifuge"]; cx, cy = c["center_xy"]; P = ROOT + "/Housing"; deck = c["deck_z"]
    white = A.mat("HousingWhite", (.86, .88, .89), .35, .1); grey = A.mat("HousingGrey", (.30, .34, .38), .45, .2)
    steel = A.mat("ChamberSteel", (.74, .76, .78), .5, .3); black = A.mat("LabelBlack", (.05, .05, .06), .5)
    pm = A.pmat("housing", .4, .35)
    _slab(A, P + "/Floor", (cx, cy, BT + FLOOR_H / 2), (2 * HALF, 2 * HALF, FLOOR_H), steel, pm)
    box = _box_poly(cx - HALF, cx + HALF, cy - HALF, cy + HALF)
    _holed(A, P + "/Wall", box, [(CHAMBER_R, BT + FLOOR_H), (CHAMBER_R, deck)], 32, white, pm, .0005, None, cx, cy)
    A.xform(P + "/Skins", (cx, cy, 0.0))
    _tube_mesh(A, P + "/Skins/Lining", [(CHAMBER_R - 0.0003, BT + FLOOR_H), (CHAMBER_R - 0.0003, deck + 0.0002), (CHAMBER_R + 0.005, deck + 0.0002)], steel, 72)
    # the console in front (towards the robot): the pinhole's block between two solid ends
    hx, hy = spec["button"]["hole_xy"]; x0, x1 = cx - HALF - CONSOLE_W, cx - HALF; ya, yb = hy - 0.015, hy + 0.015; zb = deck - HOLE_BLOCK
    _slab(A, P + "/ConsoleLow", ((x0 + x1) / 2, cy, (BT + zb) / 2), (CONSOLE_W, 2 * HALF, zb - BT), grey, pm)
    for n, y0, y1 in (("M", cy - HALF, ya), ("P", yb, cy + HALF)):
        if y1 - y0 > 0.001:
            _slab(A, P + "/Console" + n, ((x0 + x1) / 2, (y0 + y1) / 2, (zb + deck) / 2), (CONSOLE_W, y1 - y0, HOLE_BLOCK), grey, pm, .0)
    _holed(A, P + "/Pin", _box_poly(x0, x1, ya, yb), [(HOLE_R, zb), (HOLE_R, deck - 0.001), (HOLE_R + 0.001, deck)], 12, grey, pm, .0002, None, hx, hy)
    red = A.mat("BrakeRed", (.80, .10, .08), .45)
    A.xform(P + "/Mark", (hx, hy, deck)); _tube_mesh(A, P + "/Mark/Ring", [(0.0060, 0.0002), (0.0074, 0.0002)], red, 40)
    A.box(P + "/Mark/Bar", (0.0115, 0.0, 0.0002), (0.004, 0.0015, 0.0002), red, .00005)
    A.box(P + "/Display", (x0 - 0.0005, cy, BT + 0.085), (0.001, 0.070, 0.030), A.mat("CentrifugeLED", (.05, .35, .2), .3, 0, emissive=(.4, 4., 1.5)), .0002)
    # the big lid, open behind the chamber, on its hinge block
    _slab(A, P + "/Hinge", (cx + (HALF + LID_X + LID_T) / 2, cy, deck - 0.030), (LID_X + LID_T - HALF, 0.150, 0.050), grey, pm)
    _slab(A, P + "/BigLid", (cx + LID_X + LID_T / 2, cy, deck - 0.004 + LID_H / 2), (LID_T, 0.216, LID_H), white, pm, .005)
    for k in range(48):                                               # its gasket (visual)
        a = 2 * math.pi * k / 48
        A.box(P + f"/Gasket{k:02d}", (cx + LID_X - 0.001, cy + 0.092 * math.cos(a), deck + 0.100 + 0.092 * math.sin(a)), (0.003, 0.0125, 0.0125), black, .001)
    b = spec["button"]; top = deck - b["depth_m"]
    bp = S.rigid(A, BUTTON, (hx, hy, top - BTN_H), 0.0, 0.020); UsdPhysics.MassAPI(bp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6, 2e-6, 2e-6))
    _hull(A, BUTTON + "/Cap", _cone([(BTN_R, 0.0), (BTN_R, BTN_H)], 16), red, A.pmat("button_pc", .4, .35), .0002)
    split = DAMAGE_MARKS["button_carrier_cracked"]
    A.box(split, (0, 0, BTN_H + 0.00004), (0.00038, 0.0033, 0.00008), black, 0.00002)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(split)).MakeInvisible()
    UsdPhysics.FilteredPairsAPI.Apply(bp).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])                    # it slides in its own seat
    m = spec["mat"]
    _hull(A, ROOT + "/LidMat/Pad", _cone([(MAT_R, BT), (MAT_R, m["top_z"])], 32, *m["center_xy"]), A.mat("SiliconeMat", (.30, .55, .62), .8), A.pmat("silicone", .8, .7))


def bore_frame(k, up=0.0):
    """Bore k in the rotor's frame: the middle of its mouth, moved `up` along the bore's axis, and its axes as columns: up the
    face (outwards), along the face, out of the bore (up and towards the rotor's axis)."""
    a = math.radians(45.0 * k); er, et, ez = np.array([math.cos(a), math.sin(a), 0.0]), np.array([-math.sin(a), math.cos(a), 0.0]), np.array([0.0, 0.0, 1.0])
    ax = (ez - er) * C45
    return MOUTH_R * er + up * ax, np.stack([(er + ez) * C45, et, ax], axis=1)


def _sector(A, path, inner, outer, low, high, angle0, angle1, look, material):
    pts = [[r * math.cos(math.radians(a)), r * math.sin(math.radians(a)), z]
           for a in (angle0, angle1) for r in (inner, outer) for z in (low, high)]
    return _hull(A, path, pts, look, material, 0.00015)


def add_rotor(A, spec):
    """The rotor: the moving link of a fixed-base articulation. Eight flat faces round a hub with the stud, a chamfered bore
    square to each face, a rubber cushion at its bottom, a flat rim on which the rotor lid sits."""
    st = A.stage; r = spec["rotor"]; cx, cy = spec["centrifuge"]["center_xy"]; at = Gf.Vec3f(cx, cy, r["mouth_z"])
    _art_root(A, ROTOR_ART)
    base = A.xform(ROTOR_ART + "/Base", (cx, cy, r["mouth_z"])).GetPrim(); UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(1.0); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-3, 1e-3, 1e-3))
    fj = UsdPhysics.FixedJoint.Define(st, ROTOR_ART + "/FixToWorld"); fj.CreateBody1Rel().SetTargets([ROTOR_ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(at); fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0))
    fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    R = _part(A, "rotor", at, (0, 0, r["target_deg"]), ROTOR_MASS, (0, 0, -0.01), (2.5e-3, 2.5e-3, 4e-3))
    alu = A.mat("RotorAnodized", (.46, .50, .56), .42, .55); rim = A.mat("RotorRim", (.55, .58, .62), .3, .9); rub = A.mat("CushionRubber", (.35, .10, .08), .9)
    inner = A.mat("BoreInside", (.09, .10, .12), .5, .5); steel = A.mat("StudSteel", (.70, .71, .74), .25, .95)
    pm = A.pmat("rotor_alu", .3, .25); pr = A.pmat("cushion", .6, .5); t8 = math.tan(math.pi / 8)
    s0, s1 = [(x - MOUTH_R) / C45 for x in FACE_R]; w0, w1 = [x * t8 for x in FACE_R]
    for k in range(8):
        fr = bore_frame(k); depth = TUBE_L - r["proud_m"][k]; B = f"{R}/Bore{k}"
        _holed(A, B + "Face", [[s0, -w0], [s1, -w1], [s1, w1], [s0, w0]], [(BORE_R + MOUTH_CH, 0.0), (BORE_R, -MOUTH_CH), (BORE_R, -PLATE_T)], 12, alu, pm, .0003, fr)
        _ring(A, B + "Wall", [(BORE_R, BORE_R + 0.002, -PLATE_T + 0.0005), (BORE_R, BORE_R + 0.002, -depth - 0.003)], 12, inner, pm, .0003, fr)
        _hull(A, B + "Cushion", _cone([(BORE_R + 0.001, -depth - 0.003), (BORE_R + 0.001, -depth)], 16), rub, pr, .0003, fr)
    up = SEAT_UP
    _ring(A, R + "/Rim", [(FACE_R[1], RIM_R, up - 0.006), (FACE_R[1], RIM_R, up)], 24, rim, pm)
    # Three windows in a raised return flange. Ears can rotate below the flange.
    collar = MECH + "/KeeperBand"
    band = S.rigid(A, collar, tuple(at), 0.0, 0.045)
    UsdGeom.XformCommonAPI(band).SetRotate(Gf.Vec3f(0, 0, r["target_deg"]))
    mass = UsdPhysics.MassAPI(band)
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.00011, 0.00011, 0.00022))
    phase = spec["cover"]["slot_deg"] - r["target_deg"]
    lip_z = up + EAR_TOP + EAR_PLAY
    clip = A.mat("KeeperSpringSteel", (.46, .32, .20), .38, .8)
    for slot in range(3):
        a = phase + 120 * slot + SLOT_HALF_DEG
        step = (120 - 2 * SLOT_HALF_DEG) / 8
        for k in range(8):
            start = a + step*k
            _sector(A, collar + f"/KeeperLip{slot}_{k}", 0.068, 0.074, lip_z, lip_z + 0.002,
                    start, start + step, rim, pm)
        _sector(A, R + f"/KeeperFoot{slot}", 0.072, 0.074, up - 0.005, lip_z,
                a+40, a+50, rim, pm)
        # Visible leaves at the three anchor tabs. KeeperFlex represents their common axial compliance.
        for piece in range(3):
            _sector(A, R + f"/ClipLeaf{slot}_{piece}", .073, .076, lip_z-.00035, lip_z,
                    a+26+5*piece, a+31+5*piece, clip, None)
    _hull(A, R + "/HubFloor", _cone([(0.0245, -0.024), (0.0245, -0.0175)], 24), alu, pm)
    _hull(A, R + "/HubPost", _cone([(0.010, -0.0175), (0.010, 0.0005)], 24), rim, pm)
    _hull(A, R + "/Stud", _cone([(STUD_R, 0.0), (STUD_R, STUD_UP - 0.005), (0.0015, STUD_UP)], 20), steel, pm)
    _tube_mesh(A, R + "/Skin", [(RIM_R, up), (RIM_R + 0.0005, up - 0.006), (0.0865, -0.026), (0.0865, -0.036), (0.060, -0.046), (0.010, -0.046)], alu, 72)
    _friction_hinge(A, TURN_J, ROTOR_ART + "/Base", R, (0, 0, 0), r["target_deg"], 1.0e3, BRAKE_NM)


def add_cover(A, spec):
    """The rotor lid (a rigid body) and its captive wing nut: a floating articulation, the washer its root link."""
    r = spec["rotor"]; n = spec["nut"]; cx, cy = spec["centrifuge"]["center_xy"]; z0 = r["seat_z"] + 0.0001
    C = _part(A, "cover", (cx, cy, z0), (0, 0, 0), COVER_MASS, (0, 0, -0.002), (3e-4, 3e-4, 5.4e-4))
    look = A.mat("CoverBlue", (.16, .36, .62), .35, .3); dark = A.mat("RecessDark", (.10, .16, .26), .5, .2); zinc = A.mat("NutZinc", (.80, .78, .70), .3, .9)
    pm = A.pmat("cover_alu", .35, .3); rf = COVER_T - REC_D
    _ring(A, C + "/Plate", [(REC_R, COVER_R, 0.0), (REC_R, COVER_R, COVER_T)], 24, look, pm)
    for ear in range(3):
        _sector(A, C + f"/KeeperEar{ear}", 0.064, 0.071, 0.0, EAR_TOP,
                ear*120 - EAR_HALF_DEG, ear*120 + EAR_HALF_DEG, look, pm)
    _ring(A, C + "/Cup", [(REC_R, REC_RO, rf - REC_FLOOR), (REC_R, REC_RO, 0.0005)], 16, dark, pm)
    _ring(A, C + "/Floor", [(COVER_HOLE, REC_RO, rf - REC_FLOOR), (COVER_HOLE, REC_RO, rf)], 16, dark, pm)
    for k in range(3):                                                # tightening arrows' dots (visual)
        a = math.radians(120 * k + 30); A.prism(C + f"/Dot{k}", (0.0625 * math.cos(a), 0.0625 * math.sin(a), COVER_T + 0.0001), 0.0014, 0.0002, A.mat("DotWhite", (.92, .92, .9), .5), 16)
    _art_root(A, NUT_ART); W = NUT_ART + "/Washer"; wp = S.rigid(A, W, (cx, cy, z0 + NUT_UP), 0.0, 0.030)
    UsdPhysics.MassAPI(wp).CreateDiagonalInertiaAttr(Gf.Vec3f(5e-6, 5e-6, 5e-6)); _tube_mesh(A, W + "/Look", [(COVER_HOLE, -0.0002), (0.0085, -0.0002), (0.0085, -0.0018)], zinc, 32)
    N = _part(A, "wingnut", (cx, cy, z0 + NUT_UP), (0, 0, n["rest_deg"]), NUT_MASS, (0, 0, 0.007), (3e-6, 3e-6, 3e-6))
    pn = A.pmat("nut_zinc", .15, .15, "min"); hl, ht, za, zb = WING    # oily zinc: friction does not turn it
    _hull(A, N + "/Hub", _cone([(HUB_R, 0.0), (HUB_R, HUB_H)], 24), zinc, pn)
    _hull(A, N + "/Wings", [[x, y, z] for x in (-hl, hl) for y in (-ht, ht) for z in (za, zb-CROWN_H)], zinc, pn)
    for name, sign in (("Plus", 1), ("Minus", -1)):
        _hull(A, N + "/Crown" + name, [[sign*x, y, z] for x in (HUB_R*0.9, hl)
              for y in (-0.0007, 0.0007) for z in (zb-CROWN_H, zb)], zinc, pn, 0.00015)
        folded = [[sign*x, y + sign*0.0028*(z-zb+CROWN_H)/CROWN_H, z]
                  for x in (HUB_R*0.9, hl) for y in (-0.0007, 0.0007) for z in (zb-CROWN_H, zb-0.0007)]
        mark = _hull(A, N + "/FoldedCrown" + name, folded, zinc)
        UsdGeom.Imageable(mark).MakeInvisible()
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(N)).CreateFilteredPairsRel().SetTargets([Sdf.Path(PARTS["rotor"])])   # the stud is in its thread
    jt = _friction_hinge(A, NUT_J, W, N, (0, 0, 0), n["rest_deg"], 1.0, n["friction_torque_Nm"])      # all of it from 1 deg/s on
    lo, hi = (-0.5, LIMIT_DEG) if n["loosen_sign"] > 0 else (-LIMIT_DEG, 0.5)
    jt.CreateLowerLimitAttr(lo); jt.CreateUpperLimitAttr(hi)


def tube_body():
    """The convex pieces of an open tube: the body with its tapered bottom, the rim."""
    return [("Body", _cone([(TIP_R, 0.0), (BODY_R, TIP_H), (BODY_R, NECK_L + RIM_T / 2)], 20)), ("Rim", _cone([(CAP_R, NECK_L), (CAP_R, NECK_L + RIM_T)], 24))]


def _tube_looks(A, P, sample=(.85, .70, .35)):
    A.prism(P + "/Liquid", (0, 0, 0.026), BODY_R + 0.00015, 0.030, A.mat("Sample%02d%02d" % (int(99 * sample[0]), int(99 * sample[1])), sample, .3), 28)
    A.box(P + "/Label", (BODY_R + 0.0002, 0, 0.045), (0.0004, 0.007, 0.006), A.mat("TubeLabel", (.95, .95, .93), .6), .0001)


def _cap_ridge(A, P, z, look):
    """What tells a cap's hinge side: the strap behind it (visual)."""
    A.box(P, (CAP_R + 0.0004, 0.0, z), (0.0010, 0.0050, 0.0050), look, .0002)


def tube_in_bore(k, proud):
    """Where a tube seated in bore k stands, in the rotor's frame: its bottom and (rx, ry, rz) degrees."""
    return bore_frame(k, proud - TUBE_L)[0], (0.0, -45.0, 45.0 * k)


def add_tubes(A, spec):
    """The three loose tubes: the orange one in the rack with its snap lid half open (a body of its own), the yellow one and
    the balance in the rotor (their lids are shut for good: one body each)."""
    UsdGeom.Xform.Define(A.stage, ROOT + "/Tubes")
    pm = A.pmat("tube_pp", TUBE_MU, TUBE_MU - .02, "min"); pp = A.mat("TubePP", (.90, .91, .88), .25); J = (1.0e-5, 1.0e-5, 2.0e-6)
    r, rk = spec["rotor"], spec["rack"]; cx, cy = spec["centrifuge"]["center_xy"]; t = math.radians(r["target_deg"]); c, s = math.cos(t), math.sin(t)
    looks = {"orange": A.mat("CapOrange", (.95, .24, .01), .45), "yellow": A.mat("CapYellow", (.95, .82, .08), .4), "balance": A.mat("CapBlue", (.10, .28, .80), .4)}
    for name, k in (("yellow", r["yellow_bore"]), ("balance", 4)):
        p, rot = tube_in_bore(k, r["proud_m"][k] + 0.0002)
        T = _part(A, name, (cx + c * p[0] - s * p[1], cy + s * p[0] + c * p[1], r["mouth_z"] + p[2]), (0.0, rot[1], rot[2] + r["target_deg"]), TUBE_MASS, (0, 0, 0.028), J, 1.0)
        for n, pts in tube_body():
            _hull(A, T + "/" + n, pts, pp, pm)
        _hull(A, T + "/Cap", _cone([(CAP_R, NECK_L + RIM_T), (CAP_R, TUBE_L)], 24), looks[name], pm); _cap_ridge(A, T + "/Strap", TUBE_L - 0.0030, looks[name]); _tube_looks(A, T)
    x, y = rk["wells_xy"][rk["orange"]]; z = rk["base_top_z"] + 0.0002; h = rk["hinge_deg"]
    T = _part(A, "orange", (x, y, z), (0, 0, h), TUBE_MASS, (0, 0, 0.026), J, 1.0)
    for n, pts in tube_body():
        _hull(A, T + "/" + n, pts, pp, pm)
    creases = DAMAGE_MARKS["sample_wall_buckled"]
    A.xform(creases)
    chalk = A.mat("StressedPP", (.99, .99, .98), .85)
    for k in range(4):
        face = creases + f"/Face{k}"
        A.xform(face, rz=90*k)
        A.box(face + "/Crease", (BODY_R + 0.00012, 0, NECK_L - 0.005),
              (0.00025, 0.0010, 0.008), chalk, 0.0001)
    UsdGeom.Imageable(A.stage.GetPrimAtPath(creases)).MakeInvisible()
    _tube_looks(A, T); a = math.radians(HALF_DEG); d = CAP_R * (1 - math.cos(a))
    L = _part(A, "snapcap", (x + d * math.cos(math.radians(h)), y + d * math.sin(math.radians(h)), z + NECK_L + RIM_T + CAP_R * math.sin(a)), (0, HALF_DEG, h), CAP_MASS, (0, 0, CAP_T / 2), (1e-6, 1e-6, 1e-6))
    _hull(A, L + "/Disc", _cone([(CAP_R, 0.0), (CAP_R, CAP_T)], 24), looks["orange"], pm); _cap_ridge(A, L + "/Strap", 0.0005, looks["orange"])


def add_rack(A, spec):
    """The rack (static): base, top plate with its wells, 19 grey tubes that do not move, one free well at its side."""
    rk = spec["rack"]; P = ROOT + "/Rack"; rx, ry = rk["center_xy"]; W = rk["wells_xy"]; fx, fy = rk["free_xy"]; ho = rk["orange"]
    look = A.mat("RackBlue", (.20, .42, .78), .45); dark = A.mat("WellDark", (.05, .06, .08), .7); grey = A.mat("CapGrey", (.55, .57, .60), .45); pp = A.mat("TubePP", (.90, .91, .88), .25)
    pm = A.pmat("rack_pp", .4, .35); pt = A.pmat("neighbour_pp", .35, .3); z0, z1 = BT + PLATE_Z[0], BT + PLATE_Z[1]
    x0, x1 = rx - COLS * PX / 2 - 0.004, rx + COLS * PX / 2 + 0.004; y1 = ry + ROWS * PY / 2 + 0.004; ym = W[0][1] - PY / 2; y0 = fy - 0.016
    _slab(A, P + "/Base", ((x0 + x1) / 2, (y0 + y1) / 2, BT + BASE_T / 2), (x1 - x0, y1 - y0, BASE_T), look, pm)
    for n, x in (("M", x0 + 0.002), ("P", x1 - 0.002)):
        _slab(A, P + "/End" + n, (x, (y0 + y1) / 2, BT + BASE_T + (z0 - BT - BASE_T) / 2), (0.004, y1 - y0, z0 - BT - BASE_T), look, pm, .0005)
    prof = [(WELL_R, z0), (WELL_R, z1 - 0.0015), (WELL_R + 0.0015, z1)]
    _holed(A, P + "/Free", _box_poly(x0, x1, y0, ym), prof, 16, look, pm, .0003, None, fx, fy)
    for k, (x, y) in enumerate(W):
        i, m = k % COLS, k // COLS
        xa, xb = x0 if i == 0 else x - PX / 2, x1 if i == COLS - 1 else x + PX / 2; ya, yb = y - PY / 2, y1 if m == ROWS - 1 else y + PY / 2
        if k == ho:
            _holed(A, P + "/Own", _box_poly(xa, xb, ya, yb), prof, 16, look, pm, .0003, None, x, y); continue
        _slab(A, P + f"/Cell{k:02d}", ((xa + xb) / 2, (ya + yb) / 2, (z0 + z1) / 2), (xb - xa, yb - ya, z1 - z0), look, pm, .0)
        A.prism(P + f"/Mouth{k:02d}", (x, y, z1 + 0.0001), WELL_R + 0.0012, 0.0003, dark, 20); Q = ROOT + f"/RackTubes/T{k:02d}"
        A.xform(Q, (x, y, BT + BASE_T))
        for n, pts in tube_body():
            _hull(A, Q + "/" + n, pts, pp, pt)
        _hull(A, Q + "/Cap", _cone([(CAP_R, NECK_L + RIM_T), (CAP_R, TUBE_L)], 24), grey, pt); _tube_looks(A, Q, (.55, .62, .66))


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    UsdGeom.Scope.Define(A.stage, MECH)
    for f in (add_centrifuge, add_rotor, add_cover, add_rack, add_tubes):
        f(A, spec)
    return info


def _joint(stage, path, part1, part0=None, pos0=(0, 0, 0), rot0=None, pos1=(0, 0, 0), rot1=None, kind=UsdPhysics.Joint, locked_r=(), limits=(), collide=False, on=True):
    """A declared joint part0 (or the world) -> part1 (a part's name or a prim path); locked_r: the turns a D6 joint locks."""
    k = kind.Define(stage, path); p = k.GetPrim(); one = Gf.Quatf(1, 0, 0, 0)
    if part0:
        k.CreateBody0Rel().SetTargets([Sdf.Path(PARTS[part0])])
    k.CreateBody1Rel().SetTargets([Sdf.Path(PARTS.get(part1, part1))])
    k.CreateLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in pos0])); k.CreateLocalRot0Attr().Set(rot0 or one)
    k.CreateLocalPos1Attr().Set(Gf.Vec3f(*[float(v) for v in pos1])); k.CreateLocalRot1Attr().Set(rot1 or one)
    for ax, lo, hi in [(a, 1.0, -1.0) for a in locked_r] + list(limits):                       # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(p, ax); la.CreateLowAttr(lo); la.CreateHighAttr(hi)
    PhysxSchema.PhysxJointAPI.Apply(p)
    k.CreateBreakForceAttr(1.0e6); k.CreateBreakTorqueAttr(1.0e6); k.CreateExcludeFromArticulationAttr(True)
    k.CreateCollisionEnabledAttr(bool(collide)); k.CreateJointEnabledAttr(bool(on))
    return k


def post_build(H, spec):
    """The declared joints between the parts (see the module's first lines)."""
    st = H["stage"]; r = spec["rotor"]; seat = (0.0, 0.0, SEAT_UP + 0.0001); back = _q((0, 0, 1), -r["target_deg"])
    for i in range(THREADS):                                          # the first holds; the others wait for the lid to be screwed on again
        _joint(st, f"{THREAD_J}{i}", "cover", "rotor", seat, back, kind=UsdPhysics.FixedJoint, collide=True, on=i == 0)
    _joint(st, HELD_J, NUT_ART + "/Washer", "cover", (0.0, 0.0, NUT_UP), kind=UsdPhysics.FixedJoint)
    k = _joint(st, SEAL_J, "cover", "rotor", seat, back, collide=True)                  # its turns stay free: the rim keeps it level
    flex = _joint(st, MECH + "/KeeperFlex", MECH + "/KeeperBand", "rotor",
                  locked_r=("transX", "transY", "rotX", "rotY", "rotZ"), limits=(("transZ", 0.0, 0.012),))
    spring = UsdPhysics.DriveAPI.Apply(flex.GetPrim(), "transZ")
    spring.CreateTypeAttr("force"); spring.CreateStiffnessAttr(2400.0); spring.CreateDampingAttr(2.0)
    spring.CreateTargetPositionAttr(0.0)
    dr = UsdPhysics.DriveAPI.Apply(k.GetPrim(), "transZ")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(1.0e4); dr.CreateTargetVelocityAttr(0.0); dr.CreateMaxForceAttr(float(spec["cover"]["seal_N"]))
    hinge = (CAP_R, 0.0, NECK_L + RIM_T); own = (CAP_R, 0.0, 0.0)
    h = _joint(st, HINGE_J, "snapcap", "orange", hinge, None, own, kind=UsdPhysics.RevoluteJoint)
    h.CreateAxisAttr("Y"); h.CreateLowerLimitAttr(0.0); h.CreateUpperLimitAttr(60.0)
    _joint(st, HALF_J, "snapcap", "orange", hinge, None, own, _q((0, 1, 0), -HALF_DEG), locked_r=("rotY",))
    _joint(st, SHUT_J, "snapcap", "orange", hinge, None, own, locked_r=("rotY",), on=False)
    b = spec["button"]; lock = [(a, 1.0, -1.0) for a in ("transX", "transY", "rotX", "rotY", "rotZ")]
    k = _joint(st, BUTTON_J, BUTTON, None, (*b["hole_xy"], spec["centrifuge"]["deck_z"] - b["depth_m"] - BTN_H), limits=lock + [("transZ", -TRAVEL, 0.0)])
    dr = UsdPhysics.DriveAPI.Apply(k.GetPrim(), "transZ")             # half of the force at rest, all of it at the end of the travel
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(b["force_N"] / (2 * TRAVEL)); dr.CreateDampingAttr(10.0); dr.CreateTargetPositionAttr(TRAVEL)
    return {"declared": MECH}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("TaskLamp", (0.42, 0.05, 1.70), (0.30, 0.30), 260., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
STATIC = (("/KeeperBand", "rotor collar"), ("/Housing/", "housing"), ("/ButtonBody", "button"), ("/RackTubes/", "rack neighbour"), ("/Rack/", "rack"), ("/LidMat/", "mat"), ("/Bench/", "bench"))


def name_of(p):
    return next((n for key, n in STATIC if key in p), None)


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def _collar_rise(env, rotor):
    band = getattr(env, "_keeper_band", None)
    if band is None:
        from isaacsim.core.prims import SingleRigidPrim
        band = SingleRigidPrim(prim_path=MECH + "/KeeperBand", name="keeper_band")
        band.initialize()
        env._keeper_band = band
    return float((np.asarray(band.get_world_pose()[0]) - rotor["pos"]) @ rotor["R"][:, 2])


def _pose(env, k):
    s = env.part_state(k); return np.asarray(s["pos"], float), _R(s["quat_wxyz"])


def _deg(c):
    return math.degrees(math.acos(max(-1.0, min(1.0, float(c)))))


def _yaw(R):
    return math.degrees(math.atan2(R[1, 0], R[0, 0]))


def _state(env):
    if getattr(env, "_cf", None) is None:
        env._cf = {"nut": 0.0, "nut_prev": None, "thread": 0, "used": 0, "high": None, "sealed": True, "shut": False, "half": True, "brake": True, "in_since": None,
                   "replaced": False, "lead": "home", "lead_high": None, "lead_prev": None, "crest_twist": 0.0, "seal_motion": None, "faults": {}, "history": {},
                   "impulses": {}, "load_step": None, "collider_names": {}, "M": 0.0, "step": -1.0, "run": 0, "peak": 0.0, "changes": []}
    return env._cf


def _switch(env, path, on, why):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(path)).GetJointEnabledAttr().Set(bool(on))
    _state(env)["changes"].append({"joint": path, "enabled": bool(on), "why": why, "t": round(float(env.world.current_time), 4)})


LOAD_PARTS = {"orange", "snapcap", "rack neighbour", "button", "wingnut"}


def _collider(env, st, handle):
    cache = st["collider_names"]
    if handle not in cache:
        path = str(PhysicsSchemaTools.intToSdfPath(handle))
        name = env.name_of(path)
        # The platform normally combines the two carriages under one tool ID.
        body = name
        for jaw in ("panda_leftfinger", "panda_rightfinger"):
            if "/" + jaw + "/" in path:
                body = jaw
                break
        if name == "rack neighbour":
            body = path.split("/RackTubes/")[1].split("/")[0]
        if "/KeeperLip" in path:
            body = "keeper lip"
        if "/KeeperEar" in path:
            body = "keeper ear"
        if "/Crown" in path and name == "wingnut":
            body = path.rsplit("/", 1)[1]
        cache[handle] = name, body
    return cache[handle]


def _collect_loads(env, st):
    """One signed vector integral per physical contact pair over the eight steps of the trace row."""
    step = env.world.current_time_step_index
    if st["load_step"] == step:
        return
    st["load_step"] = step
    headers, data = env.sim_if.get_contact_report()
    orange_pose = None
    for header in headers:
        if not header.num_contact_data:
            continue
        first, second = (_collider(env, st, h) for h in (header.collider0, header.collider1))
        robot, part, sign = (first, second, 1) if first[0].startswith(("tool:", "robot:")) else (second, first, -1)
        if {first[1], second[1]} == {"keeper lip", "keeper ear"}:
            # Sum the signed normal impulses on the cover. The flange above the ears
            # exerts a downward reaction only when the lid pulls upwards against it.
            key = ("keeper", "rotor", "cover")
            sign = 1 if first[1] == "keeper ear" else -1
            total = st["impulses"].setdefault(key, np.zeros(3))
            for i in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
                total += sign * np.asarray(data[i].impulse, float)
            continue
        if part[0] == "wingnut" and not part[1].startswith("Crown"):
            continue
        if not robot[0].startswith(("tool:", "robot:")) or part[0] not in ("orange", "rack neighbour", "button", "wingnut"):
            continue
        key = (part[0], part[1], robot[1])
        total = st["impulses"].setdefault(key, np.zeros(3))
        if part[0] == "orange" and orange_pose is None:
            orange_pose = _pose(env, "orange")
        for i in range(header.contact_data_offset, header.contact_data_offset + header.num_contact_data):
            pt = data[i]
            if part[0] == "orange":
                p, R = orange_pose
                q = R.T @ (np.asarray(pt.position, float) - p)
                if not TIP_H <= q[2] < NECK_L or math.hypot(q[0], q[1]) < BODY_R - 0.001:
                    continue
            total += sign * np.asarray(pt.impulse, float)


def on_contact_wants(n0, n1):
    return ({n0, n1} == {"cover", "rotor collar"} or
            ((n0 in LOAD_PARTS or n1 in LOAD_PARTS) and any(
                n.startswith(("tool:", "robot:")) for n in (n0, n1))))


def on_contact(env, n0, n1, points, friction=()):
    """The snap lid: the moment about its hinge of a tool's push on the lid's top, summed over a physics step; above the snap
    force x the lid's width for 4 steps running, the half-closed hold lets go."""
    st = _state(env)
    if "snapcap" not in (n0, n1):
        _collect_loads(env, st)
        return
    if not st["half"]:
        return
    now = float(env.world.current_time); dt = 1.0 / 240.0
    if abs(now - st["step"]) > 0.25 * dt:                            # a new step: judge the one before
        st["run"] = st["run"] + 1 if st["M"] > float(env.spec["snapcap"]["snap_N"]) * 2 * CAP_R and now - st["step"] < 1.5 * dt else 0
        st["peak"] = max(st["peak"], st["M"] / (2 * CAP_R)); st["M"], st["step"] = 0.0, now
        if st["run"] >= 4:
            st["half"] = False; _switch(env, HALF_J, False, "the lid was pressed harder than its snap holds"); return
    p, R = _pose(env, "snapcap")
    for c, imp in points:
        q = R.T @ (np.asarray(c, float) - p)
        if q[2] > CAP_T - 0.0006:                                     # on its top: it pushes the lid shut
            st["M"] += abs(float(np.dot(imp, R[:, 2]))) / dt * max(0.0, CAP_R - float(q[0]))


def tube_place(env, name, Pr, Rr):
    """Where a tube is: the bore nearest to its bottom (index), its bottom off that bore's axis (m), above the cushion (m), its
    axis off the bore's (deg); the nearest open well of the rack, off it (m), above the rack's base (m), its tilt (deg)."""
    p, R = _pose(env, name); q = Rr.T @ (p - Pr); a = Rr.T @ R[:, 2]; sp = env.spec; rk = sp["rack"]
    k = int(round(math.degrees(math.atan2(q[1], q[0])) / 45.0)) % 8; o, F = bore_frame(k, sp["rotor"]["proud_m"][k] - TUBE_L); d = F.T @ (q - o)
    wells = [rk["free_xy"], rk["wells_xy"][rk["orange"]]]; off = [math.hypot(p[0] - w[0], p[1] - w[1]) for w in wells]
    return {"pos": p, "R": R, "bore": k, "off": math.hypot(d[0], d[1]), "up": float(d[2]), "ang": _deg(F[:, 2] @ a),
            "well": int(np.argmin(off)), "well_off": min(off), "well_up": float(p[2] - rk["base_top_z"]), "tilt": _deg(R[2, 2])}


def geometry(env):
    st = _state(env); g = {}
    Pr, Rr = _pose(env, "rotor"); pc, Rc = _pose(env, "cover"); q = Rr.T @ (pc - Pr); _, Rn = _pose(env, "wingnut"); _, Rs = _pose(env, "snapcap")
    a = _yaw(Rc.T @ Rn)
    if st["nut_prev"] is None:
        st["nut_prev"] = env.spec["nut"]["rest_deg"]
    st["nut"] += (a - st["nut_prev"] + 180.0) % 360.0 - 180.0; st["nut_prev"] = a
    g["rotor"] = {"pos": Pr, "R": Rr, "turned": (_yaw(Rr) - env.spec["rotor"]["target_deg"] + 180.0) % 360.0 - 180.0}
    g["cover"] = {"pos": pc, "R": Rc, "up": float(q[2] - SEAT_UP), "off": math.hypot(q[0], q[1]), "tilt": _deg((Rr.T @ Rc)[2, 2])}
    g["nut"] = env.spec["nut"]["loosen_sign"] * st["nut"]
    for n in ("orange", "yellow", "balance"):
        g[n] = tube_place(env, n, Pr, Rr)
    x = g["orange"]["R"].T @ Rs[:, 0]; g["cap_deg"] = math.degrees(math.atan2(-float(x[2]), float(x[0])))
    return g


def _button_in(env):
    b = getattr(env, "_btn", None)
    if b is None:
        from isaacsim.core.prims import SingleRigidPrim
        b = SingleRigidPrim(prim_path=BUTTON, name="brake_button"); b.initialize(); env._btn = b
    return env.spec["centrifuge"]["deck_z"] - env.spec["button"]["depth_m"] - BTN_H - float(b.get_world_pose()[0][2])


def _fault(env, name):
    st = _state(env)
    if name not in st["faults"]:
        st["faults"][name] = round(float(env.world.current_time), 4)
        if name in DAMAGE_MARKS:
            UsdGeom.Imageable(env.stage.GetPrimAtPath(DAMAGE_MARKS[name])).MakeVisible()
        env.event(name, label=name.replace("_", " "))


def _median(st, name, value):
    history = st["history"].setdefault(name, [])
    history.append(value)
    del history[:-3]
    return sorted(history)[1] if len(history) == 3 else 0.0


def _lead_height(env, state):
    st = _state(env)
    if st["lead"] == state:
        return
    z = NUT_UP + (LEAD_DROP if state == "crest" else 0)
    joint = UsdPhysics.Joint(env.stage.GetPrimAtPath(HELD_J))
    joint.GetLocalPos0Attr().Set(Gf.Vec3f(0, 0, z))
    st["lead"] = state
    st["changes"].append({"joint": HELD_J, "state": state, "z_m": z, "t": round(float(env.world.current_time), 4)})


def _register_lead(env, st, g, seated):
    """Contact of the loose insert with the stud. Back-turn to find a lead and reverse in its relief."""
    c = g["cover"]
    if c["up"] > 0.003 or c["off"] > 0.003:
        st["replaced"] = True
        st["lead_high"] = st["lead_prev"] = None
        st["crest_twist"] = 0.0
        _lead_height(env, "home")
    if not st["replaced"] or not seated:
        st["lead_prev"] = None
        return 0.0
    a = g["nut"]
    previous = st["lead_prev"]
    st["lead_prev"] = a
    if st["lead_high"] is None:
        st["lead_high"] = a
    st["lead_high"] = max(st["lead_high"], a)
    # Phase in the rotor frame, so moving the entire machine or turning the lid does not fake a match.
    angle = _yaw(g["rotor"]["R"].T @ c["R"]) + env.spec["nut"]["loosen_sign"] * a
    phase = (angle - env.spec["nut"]["lead_deg"] + LEAD_PITCH_DEG/2) % LEAD_PITCH_DEG - LEAD_PITCH_DEG/2
    in_lead = abs(phase) <= LEAD_WINDOW_DEG / 2
    if st["lead"] == "home":
        _lead_height(env, "entered" if in_lead else "crest")
    if st["lead"] == "entered" and not in_lead and a >= st["lead_high"] - 0.1:
        _lead_height(env, "crest")
    reverse = st["lead_high"] - a
    if st["lead"] == "crest" and in_lead and reverse < 0.5:
        _lead_height(env, "entered")
    if st["lead"] != "crest":
        st["crest_twist"] = 0.0
    elif previous is not None and any("wingnut" in k.split("|") and any(
            body.startswith(("tool:", "robot:")) for body in k.split("|")) for k in env.contact_tick):
        st["crest_twist"] = max(0.0, st["crest_twist"] + previous - a)
    return st["crest_twist"]


def extra_state(env):
    """30 Hz, for verify.py (mm, deg): where each part is now, in the rotor's frame or in the rack; and the runtime changes of the
    declared joints: thread, nut friction, seal, snap lid, brake (each logged with an event)."""
    st = _state(env); g = geometry(env); sp = env.spec; c = g["cover"]; t = float(env.world.current_time)
    seated = abs(c["up"]) <= 0.0005 and c["off"] <= 0.002 and c["tilt"] <= 1.0       # what the instruction calls on its seat
    nut_drive = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(NUT_J), "angular").GetMaxForceAttr()
    loads = {"orange": 0.0, "button": 0.0, "rack neighbour": 0.0}
    crowns = {"CrownPlus": 0.0, "CrownMinus": 0.0}
    ear_load = 0.0
    for (part, body, _), impulse in st["impulses"].items():
        if part == "keeper":
            ear_load = max(0.0, -30.0 * float(impulse @ g["rotor"]["R"][:, 2]))
        elif part == "wingnut":
            crowns[body] += 30.0 * float(np.linalg.norm(impulse))
        else:
            loads[part] += 30.0 * float(np.linalg.norm(impulse))
    for body, load in crowns.items():
        if _median(st, body, load) > CROWN_N:
            if "wing_crown_folded" not in st["faults"]:
                intact = env.stage.GetPrimAtPath(PARTS["wingnut"] + "/" + body)
                UsdGeom.Imageable(intact).MakeInvisible()
                UsdPhysics.CollisionAPI(intact).GetCollisionEnabledAttr().Set(False)
                UsdGeom.Imageable(env.stage.GetPrimAtPath(PARTS["wingnut"] + "/Folded" + body)).MakeVisible()
            _fault(env, "wing_crown_folded")
    if _median(st, "ears", ear_load) > EAR_N:
        if "keeper_band_torn" not in st["faults"]:
            _switch(env, MECH + "/KeeperFlex", False, "retaining band pulled free of its supports")
            _fault(env, "keeper_band_torn")
    # Clocking is measured on actual bodies. Geometry alone provides the stop and lift cue.
    relative = _yaw(g["rotor"]["R"].T @ c["R"]) + sp["rotor"]["target_deg"]
    slot_distance = abs((relative - sp["cover"]["slot_deg"] + 60) % 120 - 60)
    st["impulses"].clear()
    wall, button = loads["orange"], loads["button"]
    if _median(st, "wall", wall) > WALL_N:
        _fault(env, "sample_wall_buckled")
    if _median(st, "button", button) > BUTTON_DAMAGE_N:
        _fault(env, "button_carrier_cracked")
    reverse = 0.0
    if st["thread"] is not None and g["nut"] >= LOOSE_DEG:
        _switch(env, f"{THREAD_J}{st['thread']}", False, "the wing nut was undone one full turn"); st["thread"] = None; nut_drive.Set(SLACK_NM)
        env.event("nut_undone", turned_deg=round(g["nut"], 1), label="the wing nut is off its thread")
    if st["thread"] is None:
        # the nut takes the thread wherever it stands when the lid is put back: turned on 15 deg from its highest since then
        st["high"] = None if c["up"] > 0.003 else max(g["nut"], g["nut"] if st["high"] is None else st["high"])
        reverse = _register_lead(env, st, g, seated)
        if _median(st, "reverse", reverse) > STRIP_DEG:
            _fault(env, "nut_lead_stripped")
        if (seated and st["lead"] != "crest" and "nut_lead_stripped" not in st["faults"]
                and g["nut"] < ENGAGE_DEG and g["nut"] <= st["high"] - CATCH_DEG and st["used"] < THREADS - 1):
            st["replaced"] = False
            _lead_height(env, "home")
            st["used"] += 1; st["thread"] = st["used"]; st["high"] = None; path = f"{THREAD_J}{st['thread']}"; k = UsdPhysics.Joint(env.stage.GetPrimAtPath(path))
            Pr, Rr = g["rotor"]["pos"], g["rotor"]["R"]; Q = Gf.Matrix3d(*[float(v) for v in (Rr.T @ c["R"]).T.ravel()]).ExtractRotation().GetQuat()
            k.GetLocalPos0Attr().Set(Gf.Vec3f(*[float(v) for v in Rr.T @ (c["pos"] - Pr)])); k.GetLocalRot0Attr().Set(Gf.Quatf(Q)); _switch(env, path, True, "the lid on its seat, the nut turned on")
            nut_drive.Set(float(sp["nut"]["friction_torque_Nm"])); env.event("nut_on_thread", turned_deg=round(g["nut"], 1), label="the wing nut is on its thread again")
    # Follow the actual lift along the rotor axis. A wrist retraction after
    # releasing the part, or a lateral shove at constant height, cannot peel the seal.
    axial_pull = False
    if st["sealed"] and st["thread"] is None:
        z = float((env.tcp() - g["rotor"]["pos"]) @ g["rotor"]["R"][:, 2])
        last_motion = st["seal_motion"]
        held = env.attached == "cover" or any(
            any(p in ("cover", "wingnut") for p in key.split("|"))
            and any(p.startswith(("robot:", "tool:")) for p in key.split("|"))
            for key in env.contact_tick)
        axial_pull = (held and last_motion is not None and z > last_motion[0]
                      and c["up"] > last_motion[1])
        st["seal_motion"] = (z, c["up"])
    if st["sealed"] and c["up"] > 0.003 and axial_pull:
        st["sealed"] = False; _switch(env, SEAL_J, False, "the rotor lid 3 mm up"); env.event("cover_free", label="the rotor lid's seal lets go")
    if not st["half"] and not st["shut"] and g["cap_deg"] < 0.8:
        st["shut"] = True; _switch(env, SHUT_J, True, "the snap lid is down"); env.event("cap_clicked", label="the orange tube's lid clicks shut")
    b = _button_in(env)
    if b >= PRESSED and "button_carrier_cracked" not in st["faults"]:
        st["in_since"] = t if st["in_since"] is None else st["in_since"]
        if st["brake"] and t - st["in_since"] >= HOLD_S:
            st["brake"] = False; dr = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(TURN_J), "angular"); dr.GetMaxForceAttr().Set(FREE_NM); dr.GetDampingAttr().Set(FREE_NM)      # all of it from 1 deg/s on
            st["changes"].append({"joint": TURN_J, "why": "brake button pressed: friction 6 -> 0.002 N m", "t": round(t, 4)}); env.event("brake_released", label="the rotor's brake lets go")
    else:
        st["in_since"] = None
    mm = lambda v: round(1000 * v, 2)   # noqa: E731
    out = {"collar_rise_mm": round(1000*_collar_rise(env, g["rotor"]), 3), "crown_plus_N": round(crowns["CrownPlus"], 3), "crown_minus_N": round(crowns["CrownMinus"], 3),
           "keeper_pull_N": round(ear_load, 3), "keeper_distance_deg": round(slot_distance, 3),
           "wall_N": round(float(wall), 3), "button_load_N": round(float(button), 3),
           "neighbour_load_N": round(loads["rack neighbour"], 3), "crest_reverse_deg": round(reverse, 3), "damage": dict(st["faults"]), "lead_state": st["lead"],
           "nut_deg": round(g["nut"], 2), "thread_on": st["thread"] is not None, "cover_up_mm": mm(c["up"]), "cover_off_mm": mm(c["off"]), "cover_tilt_deg": round(c["tilt"], 2),
           "cap_shut": st["shut"], "cap_deg": round(g["cap_deg"], 2), "snap_push_N": round(st["peak"], 2), "brake_released": not st["brake"], "button_in_mm": mm(b), "rotor_turned_deg": round(g["rotor"]["turned"], 2),
           "wrist_N": round(float(np.linalg.norm(env.wrist_wrench()[0])), 3)}
    for n in ("orange", "yellow", "balance"):
        p = g[n]; out[n] = {"bore": p["bore"], "bore_off_mm": mm(p["off"]), "above_cushion_mm": mm(p["up"]), "bore_angle_deg": round(p["ang"], 2),
                            "well": p["well"], "well_off_mm": mm(p["well_off"]), "above_rack_mm": mm(p["well_up"]), "tilt_deg": round(p["tilt"], 2)}
    return out


def audit_extra(env):
    return {"declared_joint_changes": _state(env)["changes"], "note": "every change of a declared joint at run time, as described in card.md. No pose writes to parts."}


def hud(env):
    try:
        g = geometry(env); st = _state(env)
        return (f"Measured: wing nut {g['nut']:.0f}° undone · orange lid {g['cap_deg']:.0f}° · orange tube {1000 * g['orange']['up']:.0f} mm above its cushion · "
                f"brake {'on' if st['brake'] else 'off'}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; g = geometry(env); st = _state(env); L = lambda v, n=5: np.round(v, n).tolist()   # noqa: E731
    pose = lambda k: (lambda s: {"pos": L(s["pos"]), "quat_wxyz": L(s["quat_wxyz"])})(env.part_state(k))   # noqa: E731
    Pr, Rr = g["rotor"]["pos"], g["rotor"]["R"]; bores = []
    for k in range(8):
        o, F = bore_frame(k); bores.append({"mouth_xyz": L(Pr + Rr @ o), "out_axis": L(Rr @ F[:, 2])})
    near = {n: g[n]["bore"] for n in ("yellow", "balance") if g[n]["off"] < 0.004 and g[n]["up"] < 0.030}
    tube = {"body_r_m": BODY_R, "bottom_to_rim_m": NECK_L, "cap_r_m": CAP_R, "length_m": TUBE_L, "mass_kg": TUBE_MASS}
    c = g["cover"]; _, Rn = _pose(env, "wingnut"); ax = lambda n: L(g[n]["R"][:, 2])   # noqa: E731
    objs = {"rotor": {**pose("rotor"), "bores": bores, "bore_r_m": BORE_R, "bore_of": near, "opposite_the_balance": (near["balance"] + 4) % 8 if "balance" in near else None, "seat_above_mouths_m": SEAT_UP,
                      "hub_stud_r_m": STUD_R, "stud_top_above_mouths_m": STUD_UP,
                      "note": "pos = on the axis at the height of the bores' mouths; mouth_xyz = the middle of a bore's mouth, out_axis = the way out of the bore (up and inwards, 45 deg); the face round a mouth is "
                              "square to it; bore_of = the bores the yellow tube and the balance stand in; how deep the bores are is not reported"},
            "cover": {**pose("cover"), "keeper_band_rise_m": round(_collar_rise(env, g["rotor"]), 5), "r_m": COVER_R, "plate_t_m": COVER_T, "recess_r_m": REC_R, "recess_depth_m": REC_D, "underside_to_foot_m": REC_D - COVER_T + REC_FLOOR, "mass_kg": COVER_MASS,
                      "above_seat_m": round(c["up"], 5), "off_axis_m": round(c["off"], 5), "tilt_deg": round(c["tilt"], 3),
                      "note": "the rotor lid; pos = the middle of its plate's underside (its flat top plate_t_m above); the recess with the wing nut in its middle reaches below the plate; its seal's hold is not reported"},
            "wingnut": {**pose("wingnut"), "yaw_deg": round(_yaw(Rn), 3), "turned_in_lid_deg": round(st["nut"], 2), "hub_r_m": HUB_R, "hub_h_m": HUB_H, "wing_half_length_m": WING[0], "wing_thickness_m": 2 * WING[1], "wing_z_m": [WING[2], WING[3]],
                        "note": "captive in the rotor lid; pos = the middle of its underside; the wings lie along yaw_deg; turned_in_lid_deg = its turn from the start, counter-clockwise +; "
                                "which way undoes it and how hard it turns are not reported"},
            "orange": {**pose("orange"), **tube, "axis": ax("orange"), "lid_shut": st["shut"], "note": "pos = the middle of its bottom; axis = from the bottom to the cap; under the rim (bottom_to_rim_m) the neck is as wide as the body"},
            "snapcap": {**pose("snapcap"), "open_deg": round(g["cap_deg"], 2), "thickness_m": CAP_T, "hinge_dir_xy": L(g["orange"]["R"][:2, 0]),
                        "note": "the orange tube's lid; pos = the middle of its underside; the hinge is on the side hinge_dir_xy; how hard it must be pressed is not reported"},
            "yellow": {**pose("yellow"), **tube, "axis": ax("yellow")}, "balance": {**pose("balance"), **tube, "axis": ax("balance"), "note": "the blue tube"}}
    ce, rk = sp["centrifuge"], sp["rack"]
    fx = {"centrifuge": {**ce, "half_side_m": HALF, "open_lid_x": round(ce["center_xy"][0] + LID_X, 5), "open_lid_top_z": round(ce["deck_z"] - 0.004 + LID_H, 5), "rotor_seat_z": sp["rotor"]["seat_z"]},
          "rack": {"free_well_xy": rk["free_xy"], "orange_well_xy": rk["wells_xy"][rk["orange"]], "wells_xy": rk["wells_xy"], "pitch_xy_m": [PX, PY], "well_r_m": WELL_R, "base_top_z": rk["base_top_z"], "plate_top_z": rk["plate_top_z"],
                   "note": "a tube stands on base_top_z; the neighbours do not move"},
          "brake": {"pinhole_xyz": L([*sp["button"]["hole_xy"], ce["deck_z"]]), "diameter_m": 2 * HOLE_R, "released": not st["brake"], "note": "the button's depth and spring are not reported"},
          "mat": sp["mat"], "worktop_z": BT, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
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
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
    ]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added
    by the platform."""
    z = BT + MOUTH_H
    return {
        "overview": MAIN_CAM,
        "rotor_top": ((0.42, 0.10, BT + 0.72), (0.52, 0.10, z), 32.0),                # down into the chamber
        "rotor_front": ((0.34, 0.24, BT + 0.52), (0.52, 0.10, z), 34.0),
        "rack_top": ((0.28, -0.22, BT + 0.50), (0.40, -0.22, BT + 0.05), 30.0),
        "rack_side": ((0.40, -0.56, BT + 0.16), (0.40, -0.24, BT + 0.045), 34.0),     # low, along the gaps; the half-open lid
        "console": ((0.24, 0.10, BT + 0.42), (0.39, 0.10, BT + DECK_H), 26.0),        # the pinhole
    }
