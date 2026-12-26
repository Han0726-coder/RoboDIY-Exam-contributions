"""Scene module of the RoboDIY Exam task memory-card-into-the-slot.

Push the memory card into the card dock's slot until it clicks and stays in.

An electronics service cell in a warehouse bay (the ESD bench of the reset and chip tasks). An aluminium card dock
(100 x 120 x 50 mm) stands on the bench (it does not move). In its top face is a card slot: a mouth 7 mm wide, 36 mm long
and 4.5 mm deep over a channel 5 mm wide and 32 mm long. A memory card (CFexpress size: 38.5 x 29.6 x 3.8 mm) stands in it, sticking 15 mm out. The slot is a
push-push socket: a spring (about 3 N at flush) pushes the card up; pushed past a click point a little below the top
face and let go, it latches 0.5 mm below the face; let go before the click, it springs back up. How deep the click is
(1.5-3 mm below the face) is hidden; 0.5 mm past the click is a hard stop. Upright, the stock fingertips (18 mm wide, 15 mm thick) do not enter the
7 mm mouth: they push the card only until it is flush with the face.

Coordinates: metres, Z up; worktop (ESD mat) top z = 0.78, robot base on a riser plate at z = 0.788. Everything a tool
can touch is a real PhysX collider (the dock's body around the slot's channel, the card); the bay is visual only.

Declared mechanisms (DECLARED_JOINTS: /World/Cell/Mech/): the card is the link of a fixed-base articulation
/Mech/CardArt: a vertical prismatic slide (from 16 mm out to the hard stop) with a linear spring drive (200 N/m, at rest
15 mm out with the card's weight; the card's mass raised to 100 g and its inertia to 2e-5 kg m2: a 15 g card
threw the pusher off with 20-60 N contact spikes); the latch = a D6 joint world -> card outside
the articulation, disabled at the start, whose limit holds the card 0.5 mm below the face. Once the card has been pushed
to the click depth, the latch is switched on as the card comes back up to 0.8 mm below the face (one joint state change).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "memory-card-into-the-slot"
TITLE = "Push the memory card into the slot"
GOAL = "Push the memory card into the card dock's slot until it clicks and stays in."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 31000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · card slot = declared spring slide + latch (the click depth is hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep the slot's click is."
BT = 0.78                                     # worktop (ESD mat) top
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -0.85, 1.30), (0.44, -0.02, 0.82), 30.0)
PIP_OFF = (-0.10, -0.12, 0.06)
PIP_FOCAL = 55.0
ART = ROOT + "/Mech/CardArt"
PARTS = {"card": ART + "/Card"}
SEALABLE = {"card": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
SLIDE_J = ART + "/CardSlide"
LATCH_J = ROOT + "/Mech/CardLatch"
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True

READER = (0.100, 0.120, 0.050)                # card dock body: x, y (the slot along it), height; the slot in its top face
SLOT_X = -0.015                               # the slot's centre on the top face (dock frame, towards the robot)
SLOT_W, SLOT_H, SLOT_DEPTH = 0.032, 0.0050, 0.046   # opening: along y, across (x); the channel's depth
MOUTH_W, MOUTH_H, MOUTH_D = 0.036, 0.0070, 0.0045    # the slot's mouth: a pocket at the top, wider than the channel
CARD = (0.0385, 0.0296, 0.0038)               # along the slot (down), across (y), thick (x)
CARD_MASS, CARD_I = 0.100, 2e-5                 # raised from 15 g for solver stability
OUT0 = -0.015                                 # the card's outer edge relative to the face at rest (sticking out)
SKIN = 0.0006                                # the card's collider: this much rest offset around a box as much smaller
LATCH_D, LATCH_ARM = 0.0005, 0.0008           # latched depth; the latch closes coming back out through this depth
SPRING = 200.0                                # N/m


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    lx, ly, lyaw = 0.50 + j(0.020), 0.04 + j(0.030), j(10.0)
    click = float(rng.uniform(0.0015, 0.0030))   # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    fx, fy = _rot(lyaw, SLOT_X, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.008],
        "clear_top_z": BT + READER[2] + 0.05,
        "reader": {"center_xy": r5([lx, ly]), "yaw_deg": round(lyaw, 3), "size": list(READER), "top_z": round(BT + READER[2], 5)},
        "slot": {"face_center_xyz": r5([lx + fx, ly + fy, BT + READER[2]]), "inward": [0.0, 0.0, -1.0], "length": SLOT_W, "width": SLOT_H},
        "card": {"size": list(CARD), "mass": CARD_MASS, "rest_out_m": OUT0, "latched_in_m": LATCH_D,
                 "click_in_m": round(click, 5), "hard_stop_in_m": round(click + 0.0005, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["card.click_in_m (how deep below the face the slot's click is)"],
    }
    return spec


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
    info["task"] = add_task(A, spec)
    return info
# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only warehouse bay around the cell: concrete floor with yellow aisle markings, a painted block wall,
    steel shelving with totes and drums, a parts rack, high-bay lamp panels. No task collision."""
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
    # parts rack with small enclosures and DIN-rail boxes (visual)
    rack = A.mat("RackBlue", (.10, .24, .46), .45, .3); grey = A.mat("BoxGrey", (.62, .64, .61), .5)
    rx, ry = 1.30, 0.95
    A.box(P + "/Rack/Frame", (rx, ry, 0.70), (0.50, 1.10, 1.40), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Shelf{k}", (rx - 0.01, ry, 0.30 + 0.42 * k), (0.48, 1.06, 0.02), grey, .002)
        for m in range(3):
            A.box(P + f"/Rack/Box{k}_{m}", (rx - 0.02, ry - 0.34 + 0.34 * m, 0.40 + 0.42 * k), (0.30, 0.22, 0.17), grey, .003)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Aluminium-profile ESD workbench (1.26 x 1.24 m) with a grey-green ESD mat; the robot on a riser plate; a back upright
    with an LED bar and a work-instruction monitor."""
    P = ROOT + "/Bench"
    alu = A.mat("AluProfile", (.62, .64, .66), .32, .9)
    mat_esd = A.mat("ESDMat", (.085, .13, .125), .9)
    mdf = A.mat("WorktopEdge", (.16, .16, .17), .6)
    dark = A.mat("DarkPlastic", (.03, .03, .035), .55)
    x0, x1, y0, y1 = -0.34, 0.92, -0.52, 0.72
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Worktop", (cx, cy, BT - 0.017), (W, D, 0.03), mdf, .003)
    A.box(P + "/ESDMat", (cx, cy, BT - 0.001), (W - 0.04, D - 0.04, 0.002), mat_esd, .0008, .5)
    A.collider_box(P + "/WorktopCollider", (cx, cy, BT - 0.016), (W, D, 0.032), A.pmat("esd_mat", .6, .5))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .03, x1 - .03]:
        for y in [y0 + .03, y1 - .03]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.032) / 2 + 0.03), (0.045, 0.045, BT - 0.062), alu, .004)
            A.prism(nm("Foot_", x, y), (x, y, 0.015), 0.03, 0.03, dark, 20)
    for y in [y0 + .03, y1 - .03]:
        A.box(nm("RailX_", y), (cx, y, 0.18), (W - 0.06, 0.045, 0.045), alu, .004)
        A.box(nm("TopRailX_", y), (cx, y, BT - 0.055), (W - 0.06, 0.045, 0.045), alu, .004)
    for x in [x0 + .03, x1 - .03]:
        A.box(nm("RailY_", x), (x, cy, 0.18), (0.045, D - 0.06, 0.045), alu, .004)
    A.box(P + "/LowerShelf", (cx, cy, 0.215), (W - 0.1, D - 0.1, 0.018), A.mat("ShelfGray", (.42, .44, .45), .7), .002)
    A.box(P + "/RobotPlate", (0, 0, BT + 0.004), (0.26, 0.26, 0.008), A.mat("RiserSteel", (.10, .11, .12), .4, .6), .002)
    for y in [y0 + .06, y1 - .06]:
        A.box(nm("Upright_", y), (x0 + 0.02, y, BT + 0.62), (0.045, 0.045, 1.24), alu, .004)
    A.box(P + "/UprightTop", (x0 + 0.02, cy, BT + 1.24), (0.045, D - 0.08, 0.045), alu, .004)
    A.box(P + "/LEDBar", (x0 + 0.05, cy, BT + 1.20), (0.06, D - 0.2, 0.03), A.mat("LEDHousing", (.75, .76, .77), .4, .5), .003)
    A.box(P + "/LEDDiffuser", (x0 + 0.05, cy, BT + 1.184), (0.045, D - 0.22, 0.004), A.mat("LEDDiffuser", (.9, .9, .9), .3, 0, emissive=(6., 6., 6.2)), .001)
    # work-instruction monitor (visual): dark screen with three step rows
    M = ROOT + "/Monitor"; mx, my, mz = -0.30, 0.50, BT + 0.62
    A.box(M + "/Arm", (mx, my, mz - 0.18), (0.03, 0.03, 0.36), alu, .003)
    A.box(M + "/Housing", (mx + 0.03, my, mz), (0.03, 0.54, 0.32), A.mat("MonitorBlack", (.02, .02, .022), .45), .006)
    A.box(M + "/Screen", (mx + 0.0455, my, mz), (0.001, 0.51, 0.29), A.mat("ScreenBg", (.03, .05, .08), .3, 0, emissive=(.05, .09, .16)), .0002)
    for k, col in enumerate([(.3, 2.2, .5), (.3, 1.0, 2.4), (2.4, 1.9, .5)]):
        A.box(M + f"/Row{k}", (mx + 0.0465, my + 0.06, mz + 0.09 - 0.09 * k), (0.001, 0.30, 0.035), A.mat(f"ScreenRow{k}", (.1, .1, .1), .3, 0, emissive=(col[0] * .4, col[1] * .4, col[2] * .4)), .0002)
        A.box(M + f"/Dot{k}", (mx + 0.0465, my - 0.17, mz + 0.09 - 0.09 * k), (0.001, 0.05, 0.05), A.mat(f"ScreenDot{k}", (.1, .1, .1), .3, 0, emissive=col), .0002)
    return {"worktop_z": BT, "bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def add_task(A, spec):
    lp = spec["reader"]; lx, ly = lp["center_xy"]; yaw = lp["yaw_deg"]; LX, LY, LZ = READER
    alu = A.mat("DockAlu", (.58, .60, .63), .3, .85)
    black = A.mat("SlotBlack", (.02, .02, .025), .5)
    pm = A.pmat("dock_alu", .35, .3)
    PL = ROOT + "/Reader"
    A.xform(PL, (lx, ly, BT), yaw)
    x0, x1 = SLOT_X - SLOT_H / 2, SLOT_X + SLOT_H / 2; y0, y1 = -SLOT_W / 2, SLOT_W / 2; zb = LZ - SLOT_DEPTH
    # the body around the slot (visual = colliders): the channel (5 x 32 mm) below, the mouth (7 x 36 mm, 4.5 mm deep) on
    # top; the card's top edge never goes below the mouth's floor (the hard stop is at most 3.5 mm in), so a blade that
    # follows it never comes near an edge of the dock
    zm = LZ - MOUTH_D; hc = zm - zb
    m0, m1 = SLOT_X - MOUTH_H / 2, SLOT_X + MOUTH_H / 2; w0, w1 = -MOUTH_W / 2, MOUTH_W / 2
    blocks = [("Base", (0, 0, zb / 2), (LX, LY, zb)),
              ("Left", ((-LX / 2 + x0) / 2, 0, (zb + zm) / 2), (x0 + LX / 2, LY, hc)),
              ("Right", ((LX / 2 + x1) / 2, 0, (zb + zm) / 2), (LX / 2 - x1, LY, hc)),
              ("Front", (SLOT_X, (-LY / 2 + y0) / 2, (zb + zm) / 2), (SLOT_H, y0 + LY / 2, hc)),
              ("Back", (SLOT_X, (LY / 2 + y1) / 2, (zb + zm) / 2), (SLOT_H, LY / 2 - y1, hc)),
              ("MouthLeft", ((-LX / 2 + m0) / 2, 0, (zm + LZ) / 2), (m0 + LX / 2, LY, MOUTH_D)),
              ("MouthRight", ((LX / 2 + m1) / 2, 0, (zm + LZ) / 2), (LX / 2 - m1, LY, MOUTH_D)),
              ("MouthFront", (SLOT_X, (-LY / 2 + w0) / 2, (zm + LZ) / 2), (MOUTH_H, w0 + LY / 2, MOUTH_D)),
              ("MouthBack", (SLOT_X, (LY / 2 + w1) / 2, (zm + LZ) / 2), (MOUTH_H, LY / 2 - w1, MOUTH_D))]
    for nm_, c, sz in blocks:
        A.box(PL + "/" + nm_, c, sz, alu, .0004)
        A.collider_box(PL + "/Col" + nm_, c, sz, pm, .0005)
    A.box(PL + "/SlotFloor", (SLOT_X, 0, zb + 0.0001), (SLOT_H, SLOT_W, 0.0002), black, .00005)
    for nm_, xx in (("WallA", x0 + 0.00005), ("WallB", x1 - 0.00005)):
        A.box(PL + "/Slot" + nm_, (xx, 0, (zb + zm) / 2), (0.0001, SLOT_W, hc), black, .00003)
    for nm_, xx in (("MouthWallA", m0 + 0.00005), ("MouthWallB", m1 - 0.00005)):
        A.box(PL + "/" + nm_, (xx, 0, (zm + LZ) / 2), (0.0001, MOUTH_W, MOUTH_D), black, .00003)
    for nm_, c, sz in (("MouthFloorA", ((m0 + x0) / 2, 0, zm + 0.00005), (x0 - m0, MOUTH_W, 0.0001)),
                       ("MouthFloorB", ((m1 + x1) / 2, 0, zm + 0.00005), (m1 - x1, MOUTH_W, 0.0001)),
                       ("MouthFloorC", (SLOT_X, (w0 + y0) / 2, zm + 0.00005), (SLOT_H, y0 - w0, 0.0001)),
                       ("MouthFloorD", (SLOT_X, (w1 + y1) / 2, zm + 0.00005), (SLOT_H, w1 - y1, 0.0001))):
        A.box(PL + "/" + nm_, c, sz, black, .00003)
    for nm_, c, sz in (("BezelA", (m0 - 0.0008, 0, LZ + 0.00005), (0.0016, MOUTH_W + 0.0032, 0.0001)),
                       ("BezelB", (m1 + 0.0008, 0, LZ + 0.00005), (0.0016, MOUTH_W + 0.0032, 0.0001)),
                       ("BezelC", (SLOT_X, w0 - 0.0008, LZ + 0.00005), (MOUTH_H, 0.0016, 0.0001)),
                       ("BezelD", (SLOT_X, w1 + 0.0008, LZ + 0.00005), (MOUTH_H, 0.0016, 0.0001))):
        A.box(PL + "/" + nm_, c, sz, black, .00003)
    A.box(PL + "/LED", (-LX / 2 - 0.0001, 0.035, LZ - 0.008), (0.0002, 0.003, 0.0015), A.mat("LEDGreen", (.1, .8, .2), .3, 0, emissive=(.4, 3.0, .6)), .00005)
    A.box(PL + "/Badge", (-LX / 2 - 0.0001, -0.020, LZ - 0.010), (0.0002, 0.030, 0.008), A.mat("BadgeGrey", (.30, .31, .33), .4, .6), .00005)
    for sx in (-1, 1):
        for sy in (-1, 1):
            A.prism(PL + f"/Foot{sx + 1}{sy + 1}", (sx * (LX / 2 - 0.012), sy * (LY / 2 - 0.012), 0.0006), 0.006, 0.0012, black, 16)
    # the card: the link of a fixed-base articulation (base fixed to the world at the card's flush pose -> prismatic
    # slide along the slot with the spring drive); its centre starts 15 mm out
    s = spec["slot"]; fx_, fy_, fz_ = s["face_center_xyz"]; u = np.array(s["inward"][:2])
    c = spec["card"]; st = A.stage
    pos, rot = _slide_frame(spec)
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(ART + "/Base", (float(pos[0]), float(pos[1]), float(pos[2])), yaw).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, ART + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(pos); fj.CreateLocalRot0Attr().Set(rot)
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    L = CARD[0]; size = (CARD[2], CARD[1], CARD[0])             # thick (x), across (y), along the slot (z)
    prim = S._rigid(A, PARTS["card"], (fx_, fy_, fz_ - L / 2 - OUT0), yaw, c["mass"])
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(CARD_I, CARD_I, CARD_I))
    body = A.mat("CardBlack", (.06, .06, .07), .45); gold = A.mat("ContactGold", (.85, .68, .25), .25, .95)
    A.box(PARTS["card"] + "/Body", (0, 0, 0), size, body, .0004)
    A.box(PARTS["card"] + "/Label", (-CARD[2] / 2 - 0.00003, 0, 0.004), (0.00005, 0.024, 0.022), A.mat("CardLabelRed", (.70, .10, .10), .5), .00002)
    A.box(PARTS["card"] + "/Text", (-CARD[2] / 2 - 0.00006, 0, 0.004), (0.00005, 0.016, 0.010), A.mat("CardText", (.92, .92, .94), .6), .00002)
    for k in range(6):
        A.box(PARTS["card"] + f"/Contact{k}", (CARD[2] / 2 + 0.00003, -0.011 + 0.0044 * k, -L / 2 + 0.003), (0.00005, 0.0022, 0.003), gold, .00002)
    # the collider: a box SKIN smaller on every side with a rest offset of SKIN, so things touch it exactly at the visible
    # faces. Without it the solver, once a blade overlapped the thin card a little, sometimes took the way out sideways: the
    # blade jumped 2-3 mm off the card or wedged beside it with thousands of newtons. The skin is more than a hand at the
    # default 0.1 m/s goes in one physics step (0.42 mm); 0.15 mm was enough only up to 0.05 m/s
    col = A.collider_box(PARTS["card"] + "/Col", (0, 0, 0), [v - 2 * SKIN for v in size], A.pmat("card_pc", .4, .35), .0003 + SKIN)
    PhysxSchema.PhysxCollisionAPI(col).CreateRestOffsetAttr(SKIN)
    # the slide alone guides the card (0.6 mm clear of the channel's walls): it never collides with the dock
    UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().SetTargets(
        [Sdf.Path(PL + "/Col" + nm_) for nm_ in ("Base", "Left", "Right", "Front", "Back", "MouthLeft", "MouthRight", "MouthFront", "MouthBack")])
    js = UsdPhysics.PrismaticJoint.Define(st, SLIDE_J)
    js.CreateBody0Rel().SetTargets([ART + "/Base"]); js.CreateBody1Rel().SetTargets([PARTS["card"]])
    js.CreateAxisAttr("Z"); js.CreateCollisionEnabledAttr(False)
    js.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    js.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    # the joint's position = how far the card's centre is above its flush place (= minus how far its top is in)
    js.CreateLowerLimitAttr(float(-c["hard_stop_in_m"])); js.CreateUpperLimitAttr(float(-OUT0 + 0.001))
    dx = UsdPhysics.DriveAPI.Apply(js.GetPrim(), "linear")
    dx.CreateTypeAttr("force"); dx.CreateStiffnessAttr(SPRING); dx.CreateDampingAttr(8.0)
    dx.CreateTargetPositionAttr(float(-OUT0 + c["mass"] * 9.81 / SPRING))     # at rest 15 mm out with the card's weight
    return {"reader": PL, "card": PARTS["card"], "slide": SLIDE_J}


def _slide_frame(spec):
    """The slides' world frame: at the card's centre when its top edge is flush with the face; z up (out of the slot)."""
    s = spec["slot"]; fx_, fy_, fz_ = s["face_center_xyz"]
    yaw = math.radians(spec["reader"]["yaw_deg"])
    return Gf.Vec3f(float(fx_), float(fy_), float(fz_ - CARD[0] / 2)), Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))


def post_build(H, spec):
    """Declared mechanism: the latch (D6 world -> card, outside the articulation, disabled at the start): its lower limit
    holds the card 0.5 mm below the face once the runtime hook switches it on. (The card's slide is the articulation's
    prismatic joint, built with the card.)"""
    stage = H["stage"]
    pos, rot = _slide_frame(spec)
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, LATCH_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["card"])])
    kp = k.GetPrim()
    ll = UsdPhysics.LimitAPI.Apply(kp, "transZ"); ll.CreateLowAttr(-1.0); ll.CreateHighAttr(-LATCH_D)   # at least 0.5 mm in
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(pos); k.CreateLocalRot0Attr(rot)
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateCollisionEnabledAttr(False); k.CreateExcludeFromArticulationAttr(True); k.CreateJointEnabledAttr(False)
    return {"card_slide": SLIDE_J, "card_latch": LATCH_J}


def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.50, -0.05, 1.40), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Reader" in p: return "reader"
    if "/Bench/" in p: return "bench_mat"
    return None


def _depth_mm(env):
    """How far the card's outer edge is inside the slot's face (mm; negative: sticking out), from the card's pose."""
    s = env.spec["slot"]; p = np.asarray(env.part_state("card")["pos"], float)
    u = np.array(s["inward"], float); f = np.array(s["face_center_xyz"], float)
    return 1000.0 * (float(np.dot(p - f, u)) - CARD[0] / 2)


def extra_state(env):
    """30 Hz: the card's top edge below the face (card_in_mm); clicked once pushed to the click depth; latched once the
    declared latch has been switched on (on the way back out through 0.8 mm after the click)."""
    st = getattr(env, "_sd", None)
    if st is None:
        st = env._sd = {"clicked": False, "latched": False, "max_in": -99.0}
    d = _depth_mm(env); c = env.spec["card"]
    st["max_in"] = max(st["max_in"], d)
    if not st["clicked"] and d >= c["click_in_m"] * 1000.0:
        st["clicked"] = True
        env.event("card_clicked", in_mm=round(d, 2), label="the slot clicked: let go now and it latches")
    if st["clicked"] and not st["latched"] and d <= LATCH_ARM * 1000.0:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(LATCH_J)).GetJointEnabledAttr().Set(True)
        st["latched"] = True
        st["latch"] = {"t": round(float(env.world.current_time), 4), "in_mm": round(d, 3)}
        env.event("card_latched", in_mm=round(d, 2), label="declared: the latch holds the card 0.5 mm below the face")
    return {"card_in_mm": round(d, 3), "card_clicked": bool(st["clicked"]), "card_latched": bool(st["latched"])}


def audit_extra(env):
    st = getattr(env, "_sd", None) or {}
    return {"declared_joint_changes": [{"joint": LATCH_J, "change": "jointEnabled -> True (the slot latched the card)", **st["latch"]}] if st.get("latch") else [],
            "note": "the card's slide (spring drive, hard stop past the click) and the latch are D6 joints world -> card; the latch "
                    "is switched on once, when the card comes back out through 0.8 mm after reaching the click. No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_sd", None) or {}
        return (f"Measured: card {_depth_mm(env):+.2f} mm below the face · "
                f"{'LATCHED' if st.get('latched') else ('clicked: let go' if st.get('clicked') else 'not clicked')}")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; lp = sp["reader"]; s = sp["slot"]; c = sp["card"]
    st = env.part_state("card"); ss = getattr(env, "_sd", None) or {}
    objs = {"card": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "size_m": list(CARD),
                     "in_m": round(_depth_mm(env) / 1000.0, 5),
                     "note": "pos = the card's centre; it stands in the slot (3.8 mm thick along the dock's x, 29.6 mm along its y); "
                             "in_m = its top edge below the slot's face (negative: sticking out)"}}
    fx = {"reader": {"center_xy": lp["center_xy"], "yaw_deg": lp["yaw_deg"], "size_m": list(READER), "top_z": lp["top_z"],
                     "note": "an aluminium card dock; it does not move; the slot is in its top face, along its local y"},
          "slot": {"face_center_xyz": s["face_center_xyz"], "inward": s["inward"], "opening_m": [MOUTH_W, MOUTH_H], "mouth_depth_m": MOUTH_D, "channel_m": [SLOT_W, SLOT_H],
                   "note_opening": "the mouth: 36 mm along the dock's y, 7 mm across, 4.5 mm deep; below it the card's channel, 32 x 5 mm",
                   "note": "push-push: a spring pushes the card up (about 3 N at flush); pushed to the click a little below "
                           "the face and let go, it latches 0.5 mm below; let go before the click, it springs back up; how "
                           "deep the click is is not reported; a hard stop 0.5 mm past it"},
          "state": {"clicked": bool(ss.get("clicked", False)), "latched": bool(ss.get("latched", False))},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return {"objects": objs, "fixtures": fx}


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "finger_width_further_up": 21,
                         "finger_thickness_further_up": 24, "fingertip_below_flange": 112,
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
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a service cell would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "dock": ((0.36, -0.18, BT + 0.30), (0.49, 0.04, BT + 0.05), 28.0),     # from the robot's side, onto the dock
        "slot": ((0.40, -0.05, BT + 0.16), (0.485, 0.04, BT + 0.05), 30.0),    # close, onto the slot in the top face, wide enough for every seed
    }
