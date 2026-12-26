"""Scene module of the RoboDIY Exam task picture-onto-the-nail.

Hang the framed picture on the nail in the wall by its hanging wire.

A home office. The robot's desk stands against the wall (its face 20 mm behind the desk's back edge). A framed
picture (300 x 220 x 18 mm, 0.3 kg) leans back 15 deg on a stand on the desk, its glass front to the robot; across its
back, 45 mm below its top edge, runs a taut hanging wire, 5 mm off the back. A nail sticks out of the wall 14 mm
(rising 10 deg, a 6 mm head), how high is not reported (300-360 mm above the desk). Hung, the wire rests on the nail between
its head and the wall, so the frame's back must come within about 15 mm of the wall: the stock fingers can lift the
frame by its top edge (pinching its 18 mm thickness), but the hand is 200 mm long along the jaws and stops on the wall
with the frame's back ~90 mm from it, and the jaws cannot close across the 300 mm width.

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788. Everything the frame and the
tools can touch is a real PhysX collider (desk top, the wall, the nail: its shank and its head; the stand: its base,
its lip and its back; the frame: its body, the wire and the wire's two posts, one rigid body); the room around is
visual only. The stand and the nail are static. No declared mechanism.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "picture-onto-the-nail"
TITLE = "Picture onto the nail"
GOAL = "Hang the framed picture on the nail in the wall by its hanging wire."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 63000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · no declared mechanism: the wire rests on the nail"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Not reported: how high the nail is."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.10, -1.05, 1.45), (0.50, 0.02, 1.02), 26.0)
PIP_OFF = (-0.20, -0.20, 0.10)
PIP_FOCAL = 30.0
PARTS = {"frame": ROOT + "/Frame"}
SEALABLE = {"frame": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 0.66               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
WALL_X = 0.68                                 # the wall's face
FW, FH, FT = 0.300, 0.220, 0.018              # the frame: width (its y), height (its z), thickness (its x)
FRAME_MASS = 0.3
WIRE_DOWN, WIRE_OFF, WIRE_R, WIRE_HALF = 0.045, 0.005, 0.00125, 0.085   # the wire: below the top, behind the back, radius, half span
POST_Y = 0.088                                # the wire's posts (D-rings), either side
TILT = 15.0                                   # the frame leans back this far on its stand
NAIL_OUT, NAIL_R, NAIL_RISE = 0.014, 0.0015, 10.0   # the nail: out of the wall, shank radius, rising (deg)
HEAD_R, HEAD_T = 0.003, 0.0012
NAIL_UP = (0.300, 0.360)                      # its height above the desk (hidden)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def frame_R(tilt_deg=TILT):
    """The frame's start orientation: its x (out of the glass) toward the robot and up, z (up its height) toward the wall
    and up, y across: leaning back tilt_deg."""
    t = math.radians(tilt_deg)
    x = np.array([-math.cos(t), 0.0, math.sin(t)]); z = np.array([math.sin(t), 0.0, math.cos(t)]); y = np.cross(z, x)
    return np.column_stack([x, y, z])


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    sx, sy = 0.50 + j(0.015), -0.12 + j(0.020)                 # the stand (the frame's bottom edge's middle)
    ny = 0.08 + j(0.030)                                       # the nail
    up = float(rng.uniform(*NAIL_UP))                          # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    R = frame_R()
    bottom = np.array([sx, sy, BT + 0.012])                    # the frame's bottom-back edge rests here (on the base)
    c = bottom + R @ np.array([FT / 2, 0.0, FH / 2])            # its centre
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + 0.50,
        "desk": {"top_z": BT, "x": [DESK_X0, DESK_X1], "y": [DESK_Y0, DESK_Y1], "thickness": DESK_T},
        "wall": {"face_x": WALL_X},
        "stand": {"bottom_xy": r5([sx, sy])},
        "frame": {"center": r5(c), "size": [FW, FH, FT], "mass": FRAME_MASS, "tilt_deg": TILT,
                  "wire": {"down": WIRE_DOWN, "off": WIRE_OFF, "half_span": WIRE_HALF}},
        "nail": {"wall_xy": r5([WALL_X, ny]), "z": round(BT + up, 5), "up_m": round(up, 5), "out": NAIL_OUT,
                 "rise_deg": NAIL_RISE, "head_r": HEAD_R},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["nail.z / nail.up_m (how high the nail is)"],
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
    picture hangs on it), and the desk's things: a monitor, a keyboard, a mug (visual)."""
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
    M = ROOT + "/DeskThings"; blk = A.mat("MonitorBlack", (.03, .03, .035), .45)
    A.box(M + "/MonitorFoot", (0.50, 0.55, BT + 0.006), (0.18, 0.22, 0.012), blk, .004)
    A.box(M + "/MonitorNeck", (0.52, 0.55, BT + 0.14), (0.03, 0.05, 0.26), blk, .004)
    A.box(M + "/Monitor", (0.50, 0.55, BT + 0.33), (0.03, 0.40, 0.30), blk, .006)
    A.box(M + "/Screen", (0.484, 0.55, BT + 0.33), (0.001, 0.37, 0.27), A.mat("ScreenBlue", (.05, .08, .14), .3, 0, emissive=(.10, .18, .35)), .0005)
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
def box_pts(lo, hi):
    return [[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _hull(A, path, pts, look=None, pm=None, offset=0.0005):
    """A convex hull: a collider (invisible) when pm is given, else a visual."""
    if pm is not None:
        h = A.hull(path, np.asarray(pts, float), None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible()
        return h
    return A.hull(path, np.asarray(pts, float), look)


def frame_pieces():
    """The frame's pieces in its own frame (origin at its centre; x out of the glass, y across, z up): the body (one box:
    its front face flat across, the glass), the wire (a 16-sided bar along y), the two posts. (name, points, kind)."""
    hx, hy, hz = FT / 2, FW / 2, FH / 2
    body = box_pts([-hx, -hy, -hz], [hx, hy, hz])
    wz = hz - WIRE_DOWN; wx = -hx - WIRE_OFF
    wire = [[wx + WIRE_R * math.cos(2 * math.pi * k / 16), y, wz + WIRE_R * math.sin(2 * math.pi * k / 16)]
            for k in range(16) for y in (-WIRE_HALF, WIRE_HALF)]
    posts = [box_pts([-hx - WIRE_OFF - 0.0015, s * POST_Y - 0.003, wz - 0.004], [-hx, s * POST_Y + 0.003, wz + 0.004]) for s in (-1, 1)]
    return [("Body", body), ("Wire", wire), ("PostA", posts[0]), ("PostB", posts[1])]


def _mat_q(M):
    t = M[0, 0] + M[1, 1] + M[2, 2]
    if t > 0:
        r = math.sqrt(1 + t) * 2; return [0.25 * r, (M[2, 1] - M[1, 2]) / r, (M[0, 2] - M[2, 0]) / r, (M[1, 0] - M[0, 1]) / r]
    i = int(np.argmax([M[0, 0], M[1, 1], M[2, 2]]))
    if i == 0:
        r = math.sqrt(1 + M[0, 0] - M[1, 1] - M[2, 2]) * 2; return [(M[2, 1] - M[1, 2]) / r, 0.25 * r, (M[0, 1] + M[1, 0]) / r, (M[0, 2] + M[2, 0]) / r]
    if i == 1:
        r = math.sqrt(1 + M[1, 1] - M[0, 0] - M[2, 2]) * 2; return [(M[0, 2] - M[2, 0]) / r, (M[0, 1] + M[1, 0]) / r, 0.25 * r, (M[1, 2] + M[2, 1]) / r]
    r = math.sqrt(1 + M[2, 2] - M[0, 0] - M[1, 1]) * 2; return [(M[1, 0] - M[0, 1]) / r, (M[0, 2] + M[2, 0]) / r, (M[1, 2] + M[2, 1]) / r, 0.25 * r]


def _R(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def add_task(A, spec):
    # ---- the stand: static; a base plate, a lip in front of the frame's bottom, a back board behind its lower half
    sx, sy = spec["stand"]["bottom_xy"]; R0 = frame_R()
    wood = A.mat("StandWood", (.45, .30, .18), .6); pm_w = A.pmat("stand_wood", .5, .45)
    PS = ROOT + "/Stand"
    base = box_pts([sx - 0.09, sy - 0.17, BT], [sx + 0.07, sy + 0.17, BT + 0.012])
    _hull(A, PS + "/BaseCol", base, pm=pm_w, offset=0.0003); _hull(A, PS + "/Base", base, wood)
    lip = box_pts([sx - 0.012 - FT * math.cos(math.radians(TILT)) - 0.006, sy - 0.15, BT + 0.012],
                  [sx - FT * math.cos(math.radians(TILT)) - 0.006, sy + 0.15, BT + 0.030])
    _hull(A, PS + "/LipCol", lip, pm=pm_w, offset=0.0003); _hull(A, PS + "/Lip", lip, wood)
    bb = []                                                             # the back board: behind the frame's lower 110 mm
    for zz in (0.0, 0.110):
        for xx in (0.0, 0.012):
            for yy in (-0.12, 0.12):
                p = np.array([sx, sy, BT + 0.012]) + R0 @ np.array([-xx - 0.0005, yy, zz]) + np.array([0.0, 0.0, 0.0])
                bb.append(list(p))
    _hull(A, PS + "/BackCol", bb, pm=pm_w, offset=0.0003); _hull(A, PS + "/Back", bb, wood)
    # ---- the nail: static, out of the wall
    n = spec["nail"]; nx, ny = n["wall_xy"]; nz = n["z"]
    a = math.radians(NAIL_RISE); u = np.array([-math.cos(a), 0.0, math.sin(a)])
    steel = A.mat("NailSteel", (.55, .56, .58), .3, .9); pm_n = A.pmat("nail_steel", .3, .25)
    v1 = np.array([0.0, 1.0, 0.0]); v2 = np.cross(u, v1)
    root = np.array([nx + 0.004, ny, nz]); tip = np.array([nx, ny, nz]) + u * NAIL_OUT
    shank = [list(p + NAIL_R * (math.cos(2 * math.pi * k / 12) * v1 + math.sin(2 * math.pi * k / 12) * v2)) for p in (root, tip) for k in range(12)]
    head = [list(p + HEAD_R * (math.cos(2 * math.pi * k / 16) * v1 + math.sin(2 * math.pi * k / 16) * v2)) for p in (tip - u * HEAD_T, tip) for k in range(16)]
    PN = ROOT + "/Nail"
    _hull(A, PN + "/ShankCol", shank, pm=pm_n, offset=0.0003); _hull(A, PN + "/Shank", shank, steel)
    _hull(A, PN + "/HeadCol", head, pm=pm_n, offset=0.0003); _hull(A, PN + "/Head", head, steel)
    # ---- the frame: a free rigid body; its body frame starts world-aligned at its centre, the lean is in its pieces
    f = spec["frame"]; c = np.array(f["center"])
    PF = PARTS["frame"]
    fp = S._rigid(A, PF, (float(c[0]), float(c[1]), float(c[2])), 0.0, FRAME_MASS)
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(fp)                       # never asleep: a suction joint made at run time
    rb.CreateSleepThresholdAttr(0.0); rb.CreateStabilizationThresholdAttr(0.0)   # must move it at once
    I = np.diag([FRAME_MASS / 12 * (FW ** 2 + FH ** 2), FRAME_MASS / 12 * (FH ** 2 + FT ** 2), FRAME_MASS / 12 * (FW ** 2 + FT ** 2)])
    Iw = R0 @ I @ R0.T
    UsdPhysics.MassAPI(fp).CreateDiagonalInertiaAttr(Gf.Vec3f(float(Iw[0, 0]), float(Iw[1, 1]), float(Iw[2, 2])))
    pm_f = A.pmat("frame_wood", .45, .4); pm_wire = A.pmat("wire_steel", .3, .25)
    moulding = A.mat("FrameMoulding", (.22, .14, .08), .4); glass = A.mat("FrameGlass", (.85, .90, .92), .05, opacity=0.25)
    wire_m = A.mat("WireSteel", (.70, .71, .72), .3, .9)
    for name, pts, in [(nm_, p) for nm_, p in frame_pieces()]:
        w = (np.asarray(pts, float) @ R0.T).tolist()
        _hull(A, PF + "/Col" + name, w, pm=(pm_wire if name == "Wire" else pm_f))
        if name != "Body":
            _hull(A, PF + "/" + name, w, wire_m)
    hx, hy, hz = FT / 2, FW / 2, FH / 2; m = 0.025
    vis = [("Top", [-hx, -hy, hz - m], [hx, hy, hz]), ("Bottom", [-hx, -hy, -hz], [hx, hy, -hz + m]),
           ("Left", [-hx, -hy, -hz + m], [hx, -hy + m, hz - m]), ("Right", [-hx, hy - m, -hz + m], [hx, hy, hz - m]),
           ("Backing", [-hx, -hy + m, -hz + m], [hx - 0.004, hy - m, hz - m])]
    for name, lo, hi in vis:
        _hull(A, PF + "/" + name, (np.asarray(box_pts(lo, hi), float) @ R0.T).tolist(), moulding)
    _hull(A, PF + "/Glass", (np.asarray(box_pts([hx - 0.004, -hy + m, -hz + m], [hx, hy - m, hz - m]), float) @ R0.T).tolist(), glass)
    cols = [(.20, .42, .62), (.86, .76, .45), (.35, .55, .30), (.92, .90, .85)]                    # the picture: a landscape
    bands = [(-hz + m, -0.02, 2), (-0.02, 0.01, 1), (0.01, 0.05, 0), (0.05, hz - m, 3)]
    for k, (z0, z1, ci) in enumerate(bands):
        pts = box_pts([hx - 0.0045, -hy + m + 0.002, z0], [hx - 0.0040, hy - m - 0.002, z1])
        _hull(A, PF + f"/Picture{k}", (np.asarray(pts, float) @ R0.T).tolist(), A.mat(f"PictureBand{k}", cols[ci], .7))
    return {"stand": PS, "nail": PN, "frame": PF}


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
    if "/Nail" in p: return "nail"
    if "/Wall/" in p: return "wall"
    if "/Stand" in p: return "stand"
    if "/Desk/" in p: return "desk"
    return None


def frame_frame(env):
    """The frame's own frame now (origin at its centre; x out of the glass, y across, z up its height)."""
    s = env.part_state("frame")
    return np.asarray(s["pos"], float), _R(s["quat_wxyz"]) @ frame_R()


def geom(env):
    sp = env.spec; p, R = frame_frame(env)
    wire = p + R @ np.array([-FT / 2 - WIRE_OFF, 0.0, FH / 2 - WIRE_DOWN])
    n = sp["nail"]
    across = R[:, 1]
    roll = math.degrees(math.asin(max(-1.0, min(1.0, float(across[2])))))          # the width's slope: level = 0
    back_top = p + R @ np.array([-FT / 2, 0.0, FH / 2])
    return {"center": p, "wire": wire, "roll_deg": roll, "wire_y_off_mm": 1000.0 * (float(wire[1]) - n["wall_xy"][1]),
            "wire_above_nail_mm": 1000.0 * (float(wire[2]) - n["z"]), "back_wall_mm": 1000.0 * (WALL_X - float(back_top[0])),
            "up_mm": 1000.0 * (float(p[2]) - sp["frame"]["center"][2])}


def extra_state(env):
    """30 Hz: frame_up_mm (its centre above where it started), wire_above_nail_mm (the wire's middle above the nail's
    root), wire_y_off_mm (along the wall from the nail), back_wall_mm (its back's top from the wall's face), roll_deg (its
    width's slope)."""
    g = geom(env)
    return {"frame_up_mm": round(g["up_mm"], 2), "wire_above_nail_mm": round(g["wire_above_nail_mm"], 2),
            "wire_y_off_mm": round(g["wire_y_off_mm"], 2), "back_wall_mm": round(g["back_wall_mm"], 2),
            "roll_deg": round(g["roll_deg"], 2)}


def audit_extra(env):
    return {"note": "no declared mechanism: the frame is a free rigid body (its wire and the wire's posts part of it); the nail "
                    "and the stand are static. No pose writes to parts."}


def hud(env):
    try:
        g = geom(env)
        return f"Measured: frame {g['up_mm']:.0f} mm up · its back {g['back_wall_mm']:.0f} mm from the wall"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; p, R = frame_frame(env); g = geom(env)
    objs = {"frame": {"pos": np.round(p, 5).tolist(), "quat_wxyz": np.round(_mat_q(R), 5).tolist(),
                      "size_m": [FW, FH, FT], "mass_kg": FRAME_MASS,
                      "wire_mid_xyz": np.round(g["wire"], 5).tolist(), "wire_radius_m": WIRE_R, "wire_half_span_m": WIRE_HALF,
                      "note": "pos = the frame's centre; its x axis points out of the glass (the front, flat across: a suction "
                              "cup seals on it), its y axis across its width, its z axis up its height; the hanging wire runs "
                              "along y 45 mm below its top edge, 5 mm behind its back"}}
    fx = {"wall": {"face_x": WALL_X, "note": "the wall behind the desk (its face is a plane x = face_x)"},
          "nail": {"wall_xy": sp["nail"]["wall_xy"], "out_m": NAIL_OUT, "rise_deg": NAIL_RISE, "shank_r_m": NAIL_R,
                   "head_r_m": HEAD_R, "note": "how high the nail is is not reported"},
          "stand": {"bottom_xy": sp["stand"]["bottom_xy"], "note": "static; the frame leans back 15 deg on it"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def pip_focus(env):
    if env.focus is not None:
        return env.focus
    return env.tcp()


def CAMERAS(spec):
    """The room's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    return {
        "overview": MAIN_CAM,
        "wall_side": ((0.40, -0.55, BT + 0.38), (0.66, 0.08, BT + 0.33), 26.0),   # along the wall: the nail and the frame's back
        "stand": ((0.15, -0.35, BT + 0.30), (0.50, -0.12, BT + 0.11), 28.0),
    }
