"""Scene module of the RoboDIY Exam task unlock-and-open-cash-box.

Unlock the cash box with its key, which is already in the lock, so that its spring-loaded lid opens.

A home office. On the robot's wooden desk stands a steel cash box (260 x 320 x 90 mm, 3.0 kg, on rubber feet), its
hinged lid closed and locked. Along the box's front top edge runs a 36 mm ledge in front of the lid; the lock is in
it: its key sits in a round recess 23 mm across and 10 mm deep, only its flat bow (2.5 x 20 mm) standing 6 mm up from
the recess floor, in sight. The stock fingers (18 x 15 mm at the tip; closed 18 x 30 mm) cannot take hold of it: the
pair stops on the ledge, a single upright finger on the bow's top edge. Which way the key turns to unlock, and how hard, are
hidden. The lid is spring-loaded: unlocked, it opens by itself all the way back.

Coordinates: metres, Z up; desk top z = 0.78, robot base on a riser plate at z = 0.788. Everything a part can touch is a
real PhysX collider (desk top, box, ledge, recess, key bow, lid); the room around is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/):
  * the box is the root link of a floating-base articulation /World/Cell/Mech/BoxArt; its child is the key: a revolute
    joint about the vertical through the recess centre with a Coulomb friction torque (saturated velocity-0 drive,
    max torque = the scene's hidden 0.15-0.35 N.m) and limits that let it turn only the unlocking way, 92 deg (which
    way is hidden).
  * the hinge: a revolute joint box -> lid at the box's back top edge (0 .. 110 deg), outside the articulation, with the
    lid's spring (a damped angular drive toward 105 deg, 0.04 N.m/deg, at most 1.2 N.m:
    it lifts the lid's weight slowly, over about 15 s).
  * the latch: a fixed joint box -> lid (outside the articulation). When the key has turned 85 deg the unlocking way,
    the latch is switched off (one declared joint state change, listed in audit.json): the lid is free on its hinge.
The box (3.0 kg, rubber feet mu 0.8; an articulation root) and the lid (0.5 kg, a free body) stand loose on the desk.
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "unlock-and-open-cash-box"
TITLE = "Unlock and open the cash box"
GOAL = "Unlock the cash box with its key, which is already in the lock, so that its spring-loaded lid opens."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 25000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · key = declared joint (friction torque, one-way); at 85 deg the declared latch lets go"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: which way the key unlocks and how hard it turns."
BT = 0.78                                     # desk top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.40, -1.20, 1.62), (0.47, 0.02, 0.86), 22.0)
PIP_OFF = (-0.16, -0.24, 0.14)
PIP_FOCAL = 34.0
ART = ROOT + "/Mech/BoxArt"
PARTS = {"box": ART + "/Box", "lid": ROOT + "/Lid"}
SEALABLE = {"box": False, "lid": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
KEY = ART + "/Key"
KEY_J = ART + "/KeyTurn"
HINGE_J = ROOT + "/Mech/LidHinge"
LATCH_J = ROOT + "/Mech/LidLatch"
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
FAST_CONTACTS = True

DESK_X0, DESK_X1 = -0.40, 0.85               # desk top: x and y
DESK_Y0, DESK_Y1 = -0.45, 0.75
DESK_T = 0.030
BOX = (0.260, 0.320, 0.075)                  # the box body (without the lid): depth (x), width (y), height (z)
WALL_T, FLOOR_T = 0.006, 0.006
LEDGE_D, LEDGE_T = 0.036, 0.015              # the lock ledge along the box's front top edge: depth (x), thickness
LID = (0.222, 0.322, 0.015)                  # the lid (behind the ledge, 2 mm from it): depth, width, thickness
LID_X = 0.130 - 0.222 / 2                     # the lid's centre along the box's x (its back edge on the hinge line)
LOCK_LOCAL = (-0.130 + LEDGE_D / 2, 0.0)     # the lock's centre in the box frame (in the ledge)
RECESS_R, RECESS_D = 0.0115, 0.010           # the key's recess in the ledge: radius, depth
BOW = (0.0025, 0.020, 0.006)                 # the key's bow above the recess floor: thickness (x), width (y), height
UNLOCK_DEG, KEY_LIMIT_DEG = 85.0, 92.0
HINGE_MAX_DEG, SPRING_TARGET_DEG, SPRING_K, SPRING_D = 110.0, 105.0, 0.04, 0.12
SPRING_MAX_NM = 1.2
BOX_MASS, LID_MASS, KEY_MASS, I_KEY = 3.0, 0.5, 0.02, 2e-5


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    bx, by = 0.46 + j(0.015), 0.02 + j(0.030)
    yaw = j(10.0)
    key0 = j(15.0)                            # the key's bow at rest: its long axis turned this far from the lid's y
    hand = 1 if rng.random() < 0.5 else -1    # hidden: +1 = the key unlocks counter-clockwise seen from above
    torque = float(rng.uniform(0.15, 0.35))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + BOX[2] + LID[2]
    lx, ly = _rot(yaw, *LOCK_LOCAL)
    hx, hy = _rot(yaw, BOX[0] / 2, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": top + 0.06,
        "desk": {"top_z": BT, "x": [DESK_X0, DESK_X1], "y": [DESK_Y0, DESK_Y1], "thickness": DESK_T},
        "box": {"center_xy": r5([bx, by]), "yaw_deg": round(yaw, 3), "size": list(BOX), "mass": BOX_MASS, "mu": 0.8,
                "top_z": round(BT + BOX[2], 5)},
        "lid": {"size": list(LID), "mass": LID_MASS, "top_z": round(top, 5), "hinge_xy": r5([bx + hx, by + hy]),
                "hinge_z": round(BT + BOX[2], 5), "hinge_max_deg": HINGE_MAX_DEG, "spring": {"target_deg": SPRING_TARGET_DEG, "k_Nm_per_deg": SPRING_K}},
        "ledge": {"depth": LEDGE_D, "thickness": LEDGE_T},
        "lock": {"center_xy": r5([bx + lx, by + ly]), "recess_r": RECESS_R, "recess_depth": RECESS_D, "floor_z": round(top - RECESS_D, 5),
                 "bow": list(BOW), "bow_rest_deg": round(key0, 3), "unlock_deg": UNLOCK_DEG,
                 "unlock_sign": hand, "friction_torque_Nm": round(torque, 4)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["lock.unlock_sign (which way the key turns to unlock)", "lock.friction_torque_Nm (how hard it turns)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only home office around the desk: a wooden floor, the room's other walls, a window, a bookcase, an office
    chair and a ceiling light. No task collision (the wall behind the desk is the task's own, in add_task)."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.2, 0.0, -0.006), (7.0, 7.0, 0.012), A.mat("OakFloor", (.55, .40, .26), .55), .001, 2.0)
    for k in range(12):                                            # floor boards (visual seams)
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
    """A wooden desk (top 30 mm thick, four legs), the robot's riser plate, the wall behind it (visual), and the desk's
    things: a monitor, a keyboard, a mug and a desk lamp (visual)."""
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
    A.box(ROOT + "/WallBehind", (x1 + 0.12, 0.0, 1.4), (0.12, 4.8, 2.8), A.mat("WallPaint", (.88, .87, .82), .85), .002, 3.0)
    M = ROOT + "/DeskThings"; blk = A.mat("MonitorBlack", (.03, .03, .035), .45)
    A.box(M + "/MonitorFoot", (0.36, 0.52, BT + 0.006), (0.18, 0.22, 0.012), blk, .004)
    A.box(M + "/MonitorNeck", (0.38, 0.52, BT + 0.14), (0.03, 0.05, 0.26), blk, .004)
    A.box(M + "/Monitor", (0.36, 0.52, BT + 0.33), (0.03, 0.40, 0.30), blk, .006)
    A.box(M + "/Screen", (0.344, 0.52, BT + 0.33), (0.001, 0.37, 0.27), A.mat("ScreenBlue", (.05, .08, .14), .3, 0, emissive=(.10, .18, .35)), .0005)
    A.box(M + "/Keyboard", (0.08, 0.40, BT + 0.011), (0.14, 0.40, 0.022), A.mat("KeyboardGrey", (.20, .21, .23), .6), .004)
    A.prism(M + "/Mug", (0.20, 0.30, BT + 0.05), 0.04, 0.10, A.mat("MugTeal", (.10, .45, .50), .35), 24)
    A.prism(M + "/LampBase", (0.70, 0.55, BT + 0.012), 0.07, 0.024, blk, 24)
    A.box(M + "/LampArm", (0.70, 0.55, BT + 0.22), (0.016, 0.016, 0.40), A.mat("LampArm", (.70, .72, .74), .3, .9), .004)
    A.box(M + "/LampHead", (0.62, 0.55, BT + 0.42), (0.18, 0.08, 0.05), blk, .01)
    return {"desk_top_z": BT, "desk_x": [x0, x1], "desk_y": [y0, y1]}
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


def _hull_poly(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _flat_ring(A, path, center, r_in, r_out, z0, z1, mat, n=32):
    """An open ring (visual only): what lies inside it stays in sight."""
    pts = [[x, y, z] for r, z in ((r_out, z0), (r_out, z1), (r_in, z1), (r_in, z0)) for x, y in _circle(*center, r, n)]
    faces = [[a * n + k, a * n + (k + 1) % n, b * n + (k + 1) % n, b * n + k] for a, b in ((0, 1), (1, 2), (2, 3)) for k in range(n)]
    return A.mesh(path, pts, faces, mat)


def _circle(cx, cy, r, n):
    return [(cx + r * math.cos(2 * math.pi * k / n), cy + r * math.sin(2 * math.pi * k / n)) for k in range(n)]


# --------------------------------------------------------------------------------------------------- the task parts
def add_task(A, spec):
    st = A.stage
    b = spec["box"]; bx, by = b["center_xy"]; yaw = b["yaw_deg"]; lk = spec["lock"]
    steel = A.mat("CashBoxGrey", (.20, .22, .24), .35, .7)
    steel_lid = A.mat("CashBoxLid", (.24, .26, .29), .3, .7)
    dark = A.mat("RecessDark", (.05, .05, .06), .6)
    brass = A.mat("KeyBrass", (.78, .62, .28), .3, .9)
    chrome = A.mat("RosetteChrome", (.78, .79, .80), .2, 1.)
    pm_box = A.pmat("cashbox_rubberfeet", b["mu"], b["mu"] - .05)
    pm_steel = A.pmat("cashbox_steel", .4, .35)
    L, W, H = BOX
    # ---- the box: root link of a floating-base articulation (it stands loose on the desk); the key its child
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    P = PARTS["box"]
    S._rigid(A, P, (bx, by, BT), yaw, BOX_MASS)
    pieces = {"Floor": ((0, 0, FLOOR_T / 2), (L, W, FLOOR_T), pm_box),
              "WallFront": ((-L / 2 + WALL_T / 2, 0, H / 2), (WALL_T, W, H), pm_steel), "WallBack": ((L / 2 - WALL_T / 2, 0, H / 2), (WALL_T, W, H), pm_steel),
              "WallLeft": ((0, W / 2 - WALL_T / 2, H / 2), (L - 2 * WALL_T, WALL_T, H), pm_steel), "WallRight": ((0, -W / 2 + WALL_T / 2, H / 2), (L - 2 * WALL_T, WALL_T, H), pm_steel)}
    for n, (c, sz, pm) in pieces.items():
        A.box(P + "/" + n, c, sz, steel, .0015)
        A.collider_box(P + "/" + n + "Col", c, sz, pm)
    A.box(P + "/Tray", (0, 0, FLOOR_T + 0.012), (L - 0.03, W - 0.03, 0.024), A.mat("CashTrayBlack", (.06, .06, .07), .6), .002)
    for k in range(4):
        A.box(P + f"/Note{k}", (-0.04 + 0.04 * k, 0.02, FLOOR_T + 0.026), (0.03, 0.13, 0.004), A.mat("Banknote", (.55, .65, .52), .8), .0005)
    A.box(P + "/HingeBar", (L / 2 + 0.003, 0, H - 0.004), (0.006, W - 0.04, 0.008), steel, .002)
    # the lock ledge along the front top edge (z H .. H + LEDGE_T), with the key's recess
    lx, ly = LOCK_LOCAL; q = 0.0125; z0, z1 = H, H + LEDGE_T; x0, x1 = -L / 2, -L / 2 + LEDGE_D
    ledge = {"S": ((x0, -W / 2), (x1, ly - q)), "N": ((x0, ly + q), (x1, W / 2)),
             "W": ((x0, ly - q), (lx - q, ly + q)), "E": ((lx + q, ly - q), (x1, ly + q))}
    for n, (lo, hi) in ledge.items():
        if hi[0] - lo[0] <= 1e-6 or hi[1] - lo[1] <= 1e-6:
            continue
        c = ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, (z0 + z1) / 2); sz = (hi[0] - lo[0], hi[1] - lo[1], LEDGE_T)
        A.box(P + f"/Ledge{n}", c, sz, steel, .0005)
        A.collider_box(P + f"/Ledge{n}Col", c, sz, pm_steel, .0004)
    fz = z1 - RECESS_D
    _hull_poly(A, P + "/RecessFloor", [(x, y) for x, y in _circle(lx, ly, q * 1.4, 24)], z0, fz, steel, pm_steel, .0004)
    S.ring_colliders(A, P + "/Col/Recess", (lx, ly), RECESS_R, q * 1.415, fz, z1, pm_steel, n=16, visual_mat=steel)
    A.prism(P + "/RecessShade", (lx, ly, fz + 0.0002), RECESS_R * 0.99, 0.0004, dark, 24)
    _flat_ring(A, P + "/Rosette", (lx, ly), RECESS_R + 0.0003, RECESS_R + 0.0025, z1, z1 + 0.0006, chrome)   # open: the key is seen through it
    # the key (articulation child): its bow stands in the recess, turned key0 from the box's y
    key0 = lk["bow_rest_deg"]
    kx, ky = _rot(yaw, lx, ly)
    kp = S._rigid(A, KEY, (bx + kx, by + ky, BT + fz), yaw + key0, KEY_MASS)
    UsdPhysics.MassAPI(kp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_KEY, I_KEY, I_KEY))
    A.box(KEY + "/Bow", (0, 0, BOW[2] / 2), BOW, brass, .0006)
    A.prism(KEY + "/Shoulder", (0, 0, 0.0006), 0.004, 0.0012, brass, 16)
    A.collider_box(KEY + "/BowCol", (0, 0, BOW[2] / 2), BOW, A.pmat("key_brass", .35, .3), .0003)
    jt = UsdPhysics.RevoluteJoint.Define(st, KEY_J)
    jt.CreateBody0Rel().SetTargets([Sdf.Path(P)]); jt.CreateBody1Rel().SetTargets([Sdf.Path(KEY)])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    a = math.radians(key0) / 2
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(float(lx), float(ly), float(fz))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(math.cos(a)), 0.0, 0.0, float(math.sin(a))))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(lk["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    if lk["unlock_sign"] > 0:
        jt.CreateLowerLimitAttr(-0.5); jt.CreateUpperLimitAttr(KEY_LIMIT_DEG)
    else:
        jt.CreateLowerLimitAttr(-KEY_LIMIT_DEG); jt.CreateUpperLimitAttr(0.5)
    # ---- the lid: a free body behind the ledge, on the hinge (spring) and held shut by the latch
    PL = PARTS["lid"]
    ox, oy = _rot(yaw, LID_X, 0.0)
    S.rigid(A, PL, (bx + ox, by + oy, BT + H), yaw, LID_MASS)
    A.box(PL + "/Plate", (0, 0, LID[2] / 2), LID, steel_lid, .0015)
    A.collider_box(PL + "/PlateCol", (0, 0, LID[2] / 2), LID, A.pmat("lid_steel", .4, .35), .0004)
    A.box(PL + "/Label", (-LID[0] / 2 + 0.03, 0, LID[2] + 0.0002), (0.03, 0.09, 0.0004), A.mat("LidLabel", (.85, .83, .76), .6), .0002)
    UsdPhysics.FilteredPairsAPI.Apply(st.GetPrimAtPath(PL)).CreateFilteredPairsRel().SetTargets([Sdf.Path(P)])
    hj = UsdPhysics.RevoluteJoint.Define(st, HINGE_J)
    hj.CreateBody0Rel().SetTargets([Sdf.Path(P)]); hj.CreateBody1Rel().SetTargets([Sdf.Path(PL)])
    hj.CreateAxisAttr("Y"); hj.CreateCollisionEnabledAttr(False); hj.CreateExcludeFromArticulationAttr(True)
    hj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(L / 2), 0.0, float(H))); hj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    hj.CreateLocalPos1Attr().Set(Gf.Vec3f(float(L / 2 - LID_X), 0.0, 0.0)); hj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    hj.CreateLowerLimitAttr(0.0); hj.CreateUpperLimitAttr(HINGE_MAX_DEG)
    hd = UsdPhysics.DriveAPI.Apply(hj.GetPrim(), "angular")                  # the lid's spring (held shut by the latch)
    hd.CreateTypeAttr("force"); hd.CreateStiffnessAttr(SPRING_K); hd.CreateDampingAttr(SPRING_D); hd.CreateTargetPositionAttr(SPRING_TARGET_DEG)
    hd.CreateMaxForceAttr(SPRING_MAX_NM)
    lj = UsdPhysics.FixedJoint.Define(st, LATCH_J)
    lj.CreateBody0Rel().SetTargets([Sdf.Path(P)]); lj.CreateBody1Rel().SetTargets([Sdf.Path(PL)])
    lj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(LID_X), 0.0, float(H))); lj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    lj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); lj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    lj.CreateCollisionEnabledAttr(False); lj.CreateExcludeFromArticulationAttr(True); lj.CreateJointEnabledAttr(True)
    return {"box": P, "lid": PL, "key": KEY, "key_joint": KEY_J, "hinge": HINGE_J, "latch": LATCH_J}
def add_lights(A, spec):
    return S.add_rect_lights(A, [("Ceiling", (0.2, 0.0, 2.6), (1.2, 1.2), 1300., 4300.),
                                 ("WindowFill", (0.4, 1.9, 1.6), (1.0, 0.8), 600., 6200.),
                                 ("KeyFront", (1.2, -1.3, 1.9), (1.0, 0.8), 500., 5200.),
                                 ("DeskLamp", (0.55, 0.10, BT + 0.60), (0.30, 0.30), 240., 5000.)],
                             (0.4, 0.0, 0.8), dome=(HDRI, 320., 100.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/BoxArt/Key" in p: return "key"
    if "/Desk/" in p: return "desk"
    return None


def _rotm(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _art(env):
    a = getattr(env, "_cb_art", None)
    if a is None:
        from isaacsim.core.prims import SingleArticulation
        a = SingleArticulation(prim_path=ART, name="cashbox_box_art"); a.initialize(); env._cb_art = a
        env._cb_key_dof = a.get_dof_index("KeyTurn")
    return a


def _key_deg(env):
    a = _art(env)
    return math.degrees(float(np.asarray(a.get_joint_positions())[env._cb_key_dof]))


def _lid_deg(env):
    """The lid's opening angle on its hinge (0 = closed), from the box's and the lid's poses."""
    Rb = _rotm(env.part_state("box")["quat_wxyz"]); Rl = _rotm(env.part_state("lid")["quat_wxyz"])
    R = Rb.T @ Rl
    return math.degrees(math.atan2(R[0, 2], R[0, 0]))


def _release(env, st, key):
    """Declared: the lock is open: the latch (box -> lid) is switched off (one joint state change)."""
    UsdPhysics.Joint(env.stage.GetPrimAtPath(LATCH_J)).GetJointEnabledAttr().Set(False)
    st["unlocked"] = True
    st["release"] = {"t": round(float(env.world.current_time), 4), "key_deg": round(key, 2)}
    env.event("lid_unlocked", key_deg=round(key, 1), label="declared: the key has turned 85 deg the unlocking way: the latch lets go of the lid")


def extra_state(env):
    """30 Hz: the key's angle (key_deg; the unlocking way is + or -, hidden), whether the lock is open, the lid's angle on
    its hinge (lid_deg)."""
    st = getattr(env, "_cb", None)
    if st is None:
        st = env._cb = {"unlocked": False, "max_abs_key": 0.0}
    k = _key_deg(env)
    st["max_abs_key"] = max(st["max_abs_key"], abs(k))
    if not st["unlocked"] and abs(k) >= UNLOCK_DEG:
        _release(env, st, k)
    return {"key_deg": round(k, 2), "unlocked": bool(st["unlocked"]), "lid_deg": round(_lid_deg(env), 2)}


def audit_extra(env):
    st = getattr(env, "_cb", None) or {}
    return {"declared_joint_changes": [{"joint": LATCH_J, "change": "jointEnabled -> False (the lock opened)", **st["release"]}] if st.get("release") else [],
            "note": "the box is the root link of the articulation BoxArt, the key its child (friction drive, one-way limits); "
                    "the hinge (with the lid's spring) and the latch are joints box -> lid outside it; the latch is switched off "
                    "when the key has turned 85 deg. No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_cb", None) or {}
        return f"Measured: key {_key_deg(env):+.0f} deg · {'unlocked' if st.get('unlocked') else 'locked'} · lid open {_lid_deg(env):.0f} deg"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; b = sp["box"]; lk = sp["lock"]
    sb, sl = env.part_state("box"), env.part_state("lid")
    Rb = _rotm(sb["quat_wxyz"]); Rl = _rotm(sl["quat_wxyz"]); pb = np.asarray(sb["pos"], float); pl = np.asarray(sl["pos"], float)
    from isaacsim.core.prims import SingleRigidPrim
    kp = getattr(env, "_cb_keyprim", None)
    if kp is None:
        kp = SingleRigidPrim(prim_path=KEY, name="cashbox_key"); kp.initialize(); env._cb_keyprim = kp
    _, kq = kp.get_world_pose(); ky = _rotm(np.asarray(kq, float))[:, 1]
    lock = pb + Rb @ np.array([LOCK_LOCAL[0], LOCK_LOCAL[1], BOX[2] + LEDGE_T])
    hinge = pb + Rb @ np.array([BOX[0] / 2, 0.0, BOX[2]])
    objs = {"box": {"pos": np.round(pb, 5).tolist(), "quat_wxyz": np.round(sb["quat_wxyz"], 5).tolist(), "size_m": list(BOX),
                    "note": "pos = the centre of the box's bottom face; local x = its depth (the lid's hinge is on its +x side, "
                            "the lock ledge along its -x top edge), local y = its width, local z up"},
            "lid": {"pos": np.round(pl, 5).tolist(), "quat_wxyz": np.round(sl["quat_wxyz"], 5).tolist(), "size_m": list(LID),
                    "note": "pos = the centre of the lid's underside (on the box's top while closed, behind the ledge); same axes as the box while closed"}}
    fx = {"lock": {"recess_top_center_xyz": np.round(lock, 5).tolist(), "recess_radius_m": RECESS_R, "recess_depth_m": RECESS_D,
                   "bow_size_m": list(BOW), "bow_long_axis_xy": np.round(ky[:2] / max(1e-9, np.linalg.norm(ky[:2])), 5).tolist(),
                   "key_deg": round(_key_deg(env), 2), "unlocked": bool((getattr(env, "_cb", None) or {}).get("unlocked")),
                   "note": "the recess is in the box's front ledge; the key's bow stands 6 mm up from its floor (4 mm below the top); the key unlocks after "
                           "85 deg one way (which way is not reported) and turns no further than 92 deg"},
          "hinge": {"point_xyz": np.round(hinge, 5).tolist(), "axis_xyz": np.round(Rb[:, 1], 5).tolist(), "lid_deg": round(_lid_deg(env), 2),
                    "max_deg": HINGE_MAX_DEG, "note": "the lid opens by turning about this axis (its front edge goes up); once unlocked its spring opens it, it stops at 110 deg"},
          "desk_top_z": BT, "robot_base_xyz": sp["robot_base"],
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
        "box_top": ((0.24, 0.02, BT + 0.42), (0.38, 0.02, BT + 0.09), 26.0),     # from above the desk onto the ledge and the lock
        "box_side": ((0.46, -0.55, BT + 0.20), (0.46, 0.02, BT + 0.10), 30.0),   # from the side: the lid and its hinge
    }
