"""Scene module of the RoboDIY Exam task prepare-the-digestion-run: open a microwave digestion vessel, swap its stir bar,
hang an uncapped sample tube in its holder ring, and close and screw it down again.

A digestion vessel (Ø 100 mm, its top 225 mm above the bench) is closed by a recessed, flush steel lid (Ø 76 x 8 mm, a
paper label at a hidden spot) under two slotted screws whose thread hands are hidden. Under the lid a Ø 29 mm
counterbore goes down to the holder ring, a ledge at a hidden depth (22-30 mm), and below it a Ø 22-23 mm PTFE-lined bore
goes on to 150-180 mm. The used stir bar lies on the bore's floor. On the bench: a wash tray, a tray with the clean stir
bar, a full tube rack (2 x 3 wells; every cap sits in its own round pocket, 3.7 mm of room round it), a decapping stand
whose hexagonal socket keeps a tube's foot from turning, and a green tray for the cap.
Coordinates: metres, Z up, robot base on the bench (top z = 0.86). The vessel, the rack with its five other tubes, the
stand, the trays and the bench are static colliders; the two stir bars, the lid, the sample tube and its cap are dynamic.

Declared mechanisms (true force limits via drives; runtime switches in extra_state):
  * screws: links of fixed-base articulations, a revolute joint with a Coulomb friction torque (saturated damping drive)
    and a one-sided stop at the seat; each screw's thread hand is hidden;
  * lid clamp: a fixed joint lid <-> world, released when both screws have been loosened >= 720 deg and re-created when
    the lid is seated again and both screws are tightened back to within 30 deg of their seat;
  * cap thread: a revolute joint tube <-> cap with a Coulomb friction torque (hidden) and a stop at the seat; switched
    off once the cap has turned RELEASE_DEG counter-clockwise relative to the tube (its axial travel is not modelled).
"""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "prepare-the-digestion-run"
TITLE = "Digestion run: stir bar, sample tube and sealed lid"
GOAL = ("Make the digestion vessel ready for the next run: unscrew and lift its lid, move the used stir bar from the vessel's "
        "floor to the wash tray, put the clean stir bar in, take the orange-capped sample tube out of the rack, take its cap "
        "off, hang the open tube in the vessel's holder ring, then put the lid back and screw it down.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
FOOTER = "Tool change and 3D print = assumed black-box service · screws, lid clamp, cap thread = declared joints (friction torque, seat stop)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 5 prints). Not reported: screw hands and torque, label spot, cap torque, holder ring depth."
BENCH_Z = 0.86

Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.36, 0.50, 1.82), (0.33, 0.03, 0.98), 25.0)
PIP_OFF = (0.17, 0.13, 0.20)
PIP_FOCAL = 40.0
PARTS = {"old_bar": ROOT + "/OldBar", "clean_bar": ROOT + "/CleanBar", "lid": ROOT + "/Lid", "tube": ROOT + "/SampleTube", "cap": ROOT + "/OrangeCap"}
SEALABLE = {"old_bar": False, "clean_bar": False, "lid": True, "tube": False, "cap": False}   # the cap's recess is vented
CLAMP = ROOT + "/Mech/LidClamp"
THREAD = ROOT + "/Mech/CapThread"
DECLARED_JOINTS = [ROOT + "/Mech/LidClamp", ROOT + "/Mech/Screw", ROOT + "/Mech/CapThread"]
FAST_CONTACTS = True
IK_SMOOTH = True
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
# ---- the vessel, its lid and screws
VESSEL_OD = 0.100
LID_R, LID_T = 0.038, 0.008
RECESS_R = 0.0383
SCREW_R = 0.0315
SLOT_HALF_DEG = 14.0
HEAD_R, HEAD_H = 0.0050, 0.005
SCREW_MASS, SCREW_INERTIA = 0.05, 5e-6
SLOT_W, SLOT_D, SLOT_CH = 0.0020, 0.0025, 0.0003
LABEL_SPOTS = {"centre": (0.0, 0.0), "east": (0.021, 0.0), "west": (-0.021, 0.0)}
LABEL_SIZE = (0.012, 0.034)
LOOSE_DEG, TIGHT_DEG = 720.0, 30.0
V_TOP = BENCH_Z + 0.225               # vessel top face = lid seat
V_FOOT = BENCH_Z + 0.030              # vessel stands on a 30 mm fixture plate
CBORE_R = 0.0145                      # counterbore above the holder ring
# ---- the sample tube (z from the bottom of its foot) and its cap (z from its bottom = the collar's top)
FOOT_AF, FOOT_H = 0.0138, 0.014       # hexagonal foot: across flats, height
TUBE_R, COLLAR_Z, COLLAR_R, COLLAR_T = 0.008, 0.060, 0.0135, 0.003
NECK_R, NECK_H = 0.008, 0.012
TUBE_H = COLLAR_Z + COLLAR_T + NECK_H
CAP_R, CAP_H, SKIRT_RIN = 0.0125, 0.020, 0.0087
HEX_AF, HEX_D = 0.010, 0.006          # the cap's hexagonal key recess: across flats, depth
CAP_GAP = 0.0005                      # the cap rides 0.5 mm above the collar while its thread holds
RELEASE_DEG = 150.0                   # a coarse thread; a free revolute joint cannot count past 180 deg
TUBE_MASS, CAP_MASS = 0.050, 0.030
# Inertias (kg m2) across and along the axis, raised, and solver iterations: the thread's drive holds its friction torque only
# in proportion to them. With 2e-5 and 32 it gave a tenth of it (0.03-0.07 Nm), crept in the jaws and could be unscrewed with
# bare fingers; with a much larger axial inertia alone the capped tube came to lean in the jaws.
I_SMALL, I_AXIAL, THREAD_ITERS = 1e-4, 1e-3, 64
# The colliders of the cap are REST smaller all round and have a rest offset of REST: its surface is where it is drawn, but
# the hulls of cap and fingers never overlap. When two flat faces overlapped by some micrometres, PhysX at times took the
# width of the face for the depth: the cap was shoved 7 mm through a firm grip.
REST = 0.00015
# ---- rack, stand, trays
PITCH, COLS, ROWS, MARGIN = 0.038, 3, 2, 0.003
POCKET_R, WELL_R = 0.0162, 0.0090     # round pocket for a cap (3.7 mm of room round it), hole for the tube below it
POCKET_Z = BENCH_Z + 0.064            # pocket floor: the tube hangs on it by its collar
RACK_TOP = POCKET_Z + COLLAR_T + CAP_H + 0.001
STAND_R, STAND_TOP, STAND_FLOOR = 0.030, BENCH_Z + 0.046, BENCH_Z + 0.006
SOCKET_AF, SOCKET_H, GUIDE_R = 0.0145, 0.012, 0.0086


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: every fixture's place, the vessel's bore and depth, both bars' length and yaw, the
    lid's yaw and screw slot angles, the tube's well and yaw, the stand's yaw; hidden: the label spot, the screws' torque
    and thread hands, the cap's torque, the depth of the holder ring."""
    rng = np.random.default_rng(91000 + int(seed))
    u = lambda a, b: float(rng.uniform(a, b))
    at = lambda x, y, s=0.010: [x + u(-s, s), y + u(-s, s)]
    vc = at(0.50, 0.09); depth = u(0.150, 0.180); ring = u(0.022, 0.030)
    lab = ["centre", "east", "west"][int(rng.integers(0, 3))]
    rc = at(0.50, -0.14); well = int(rng.integers(0, ROWS * COLS))
    wells = [[rc[0] + (c - (COLS - 1) / 2) * PITCH, rc[1] + (r - (ROWS - 1) / 2) * PITCH] for r in range(ROWS) for c in range(COLS)]
    clean_c = at(0.34, 0.19)
    spec = {
        "task": TASK_ID, "seed": int(seed), "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012],
        "vessel": {"center_xy": vc, "od": VESSEL_OD, "top_z": V_TOP, "rim_z": V_TOP + LID_T, "bore_d": u(0.022, 0.023), "bore_depth": depth,
                   "floor_z": V_TOP - depth, "cbore_r": CBORE_R, "ring_z": V_TOP - ring, "liner_mu": 0.08},
        "old_bar": {"length": u(0.012, 0.014), "d": 0.006, "mu": 0.10, "yaw_deg": u(0, 180)},
        "clean_bar": {"length": u(0.012, 0.014), "d": 0.006, "mu": 0.10, "yaw_deg": u(0, 180), "xy": [clean_c[0] + u(-.008, .008), clean_c[1] + u(-.008, .008)]},
        "wash_tray": {"center_xy": at(0.33, 0.33), "inner": [0.080, 0.080], "wall_h": 0.015, "floor_z": BENCH_Z + 0.004},
        "clean_tray": {"center_xy": clean_c, "inner": [0.064, 0.064], "wall_h": 0.010, "floor_z": BENCH_Z + 0.004},
        "cap_tray": {"center_xy": at(0.53, -0.32), "inner": [0.070, 0.070], "wall_h": 0.012, "floor_z": BENCH_Z + 0.004},
        "rack": {"center_xy": rc, "wells_xy": wells, "well": well, "tube_xy": wells[well], "tube_yaw_deg": u(-30, 30), "pocket_z": POCKET_Z, "top_z": RACK_TOP},
        "stand": {"center_xy": at(0.36, -0.27), "yaw_deg": u(-30, 30), "floor_z": STAND_FLOOR, "top_z": STAND_TOP},
        "cap": {"friction_torque_Nm": u(0.40, 0.60), "release_deg": RELEASE_DEG, "mu": 0.12},
        "lid": {"r": LID_R, "t": LID_T, "recess_r": RECESS_R, "seat_z": V_TOP, "top_z": V_TOP + LID_T, "yaw_deg": u(-15, 15),
                "slot_half_deg": SLOT_HALF_DEG, "mass": 0.30, "mu": 0.35, "label": {"spot": lab, "xy_local": list(LABEL_SPOTS[lab]), "size": list(LABEL_SIZE)}},
        "screws": {"r": SCREW_R, "angles_deg": [90.0, 270.0], "head_r": HEAD_R, "head_h": HEAD_H, "slot_width": SLOT_W, "slot_depth": SLOT_D,
                   "slot_yaw_deg": [u(-90, 90), u(-90, 90)], "friction_torque_Nm": u(0.35, 0.60), "loosen_deg": LOOSE_DEG, "tight_deg": TIGHT_DEG,
                   "thread_hand": ["left" if rng.random() < 0.5 else "right" for _ in range(2)]},
        "station": {"center_xy": [-0.02, 0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.34},
        "clear_top_z": V_TOP + LID_T + 0.05,
        "hidden": ["lid.label.spot", "screws.thread_hand", "screws.friction_torque_Nm", "cap.friction_torque_Nm", "vessel.ring_z"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.75]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _hex(af):
    """The corners of a hexagon af across its flats, a flat's normal along +x."""
    return _poly(af / math.sqrt(3.0), 6, math.pi / 6)


def _rest(prim):
    PhysxSchema.PhysxCollisionAPI(prim).GetRestOffsetAttr().Set(REST)


def _stack(A, path, layers, mat=None, pm=None, offset=.0003, rest=False):
    """Convex body through horizontal polygons [(polygon, z), ...]; with pm it is a collider (at most 64 corners: PhysX
    thins out a hull with more, and a collar cooked that way had a skew underside)."""
    assert pm is None or sum(len(poly) for poly, _ in layers) <= 64, path
    h = A.hull(path, [[x, y, z] for poly, z in layers for x, y in poly], mat)
    if pm is not None:
        A.make_collider(h, pm, offset + (REST if rest else 0.0))
        if rest: _rest(h)
    if mat is None:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring(A, path, c, r0, r1, r_out, z0, z1, pm, n=32, phase=0.0, mat=None, half=None, offset=.0003, rest=False):
    """A ring of n convex sectors about c: flat inner faces at distance r0 (at z0) to r1 (at z1), the first one's normal at
    phase (deg); its outside round (r_out) or, with half, the square |x|, |y| <= half (n a multiple of 8)."""
    w = math.pi / n
    def outer(a):
        return r_out if half is None else half / max(abs(math.cos(a)), abs(math.sin(a)))
    for k in range(n):
        a = 2 * w * k + math.radians(phase); angs = [a - w, a, a + w]
        pts = [[c[0] + r / math.cos(w) * math.cos(b), c[1] + r / math.cos(w) * math.sin(b), z] for r, z in ((r0, z0), (r1, z1)) for b in (a - w, a + w)]
        pts += [[c[0] + outer(b) * math.cos(b), c[1] + outer(b) * math.sin(b), z] for z in (z0, z1) for b in angs]
        h = A.hull(f"{path}/Seg{k:02d}", pts, mat); A.make_collider(h, pm, offset + (REST if rest else 0.0))
        if rest: _rest(h)
        if mat is None:
            UsdGeom.Imageable(h).MakeInvisible()


def add_backdrop(A, spec):
    """Visual-only analytical chemistry lab: vinyl floor, pale walls, wall cabinets, a fume-hood front, a reagent shelf, a
    hot-plate stirrer and a digestion block on a side cabinet. No task collision."""
    P = "/World/Room"; info = {"props": []}
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 3.0)
    X0 = -1.10
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), A.mat("LabWallBlue", (.62, .72, .80), .85), .002, 2.0)
    A.box(P + "/SideWall", (0.4, -1.65, 1.6), (6.0, 0.12, 3.2), A.mat("LabWallWhite", (.88, .89, .88), .85), .002, 3.0)
    cab = A.mat("LabCabinetWhite", (.90, .91, .90), .45); handle = A.mat("LabHandle", (.55, .57, .60), .3, .9)
    for i, yy in enumerate((-1.0, -0.4, 0.2, 0.8)):
        A.box(P + f"/WallCab{i}", (X0 + 0.18, yy, 2.05), (0.34, 0.58, 0.70), cab, .006)
        A.box(P + f"/WallCab{i}/Handle", (X0 + 0.355, yy + 0.22, 1.80), (0.012, 0.012, 0.12), handle, .002)
    # fume hood front (visual) to the right of the bench
    hood = A.mat("HoodFrame", (.80, .82, .84), .35, .3); sash = A.mat("HoodSash", (.75, .85, .90), .05, .0, opacity=0.25)
    A.box(P + "/Hood/Body", (0.5, -1.38, 1.40), (1.2, 0.42, 1.60), hood, .01)
    A.box(P + "/Hood/Sash", (0.5, -1.16, 1.25), (1.0, 0.01, 0.55), sash, .002)
    shelf = A.mat("ShelfSteel", (.70, .72, .74), .35, .8)
    A.box(P + "/ReagentShelf", (X0 + 0.12, 1.30, 1.30), (0.22, 0.70, 0.02), shelf, .003)
    for i in range(7):
        col = [(.55, .30, .10), (.85, .85, .80), (.20, .35, .70), (.80, .75, .20)][i % 4]
        A.prism(P + f"/Bottle{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.075), 0.032, 0.15, A.mat(f"Bottle{i % 4}", col, .2), 20)
        A.prism(P + f"/BottleCap{i}", (X0 + 0.12, 1.02 + 0.09 * i, 1.31 + 0.16), 0.016, 0.02, A.mat("BottleCapBlue", (.10, .20, .55), .5), 16)
    # side cabinet (left of the robot, behind the tool station) with a hot-plate stirrer and a digestion block (visual)
    A.box(P + "/SideCab", (-0.70, -0.55, 0.45), (0.50, 0.55, 0.90), cab, .006)
    grey = A.mat("StirrerGrey", (.82, .83, .84), .4, .2)
    A.box(P + "/Stirrer/Body", (-0.72, -0.50, 0.94), (0.20, 0.30, 0.08), grey, .01)
    A.prism(P + "/Stirrer/Plate", (-0.72, -0.53, 0.985), 0.075, 0.008, A.mat("StirrerPlate", (.85, .85, .83), .3, .6), 32)
    A.box(P + "/Block/Body", (-0.66, -0.75, 0.97), (0.26, 0.16, 0.14), A.mat("BlockAlu", (.70, .71, .73), .35, .8), .01)
    for i in range(4):
        A.prism(P + f"/Block/Vessel{i}", (-0.75 + 0.06 * i, -0.75, 1.07), 0.022, 0.07, A.mat("VesselSteel", (.74, .75, .77), .2, 1.), 24)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Tote", "tote_b02", (1.25, -0.95), 30.0), ("Drum", "steeldrum_a03", (1.35, 1.05), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    top = A.mat("LabBenchTop", (.16, .17, .19), .55, .05)
    frame = A.mat("LabBenchFrame", (.86, .87, .88), .45, .3)
    x0, x1, y0, y1 = -0.30, 0.85, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.06, 0.06, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Rail", ((x0 + x1) / 2, y1 - 0.04, 0.20), (x1 - x0 - 0.08, 0.05, 0.05), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.85, .86, .88), stripe=(.15, .45, .80), cabinet=True)
    info["vessel"] = add_vessel(A, spec)
    add_tray(A, spec["wash_tray"], "Wash", (.12, .32, .62))
    add_tray(A, spec["clean_tray"], "Clean", (.30, .31, .33))
    add_tray(A, spec["cap_tray"], "Green", (.15, .55, .35))
    info["old_bar"] = add_bar(A, "old_bar", spec["old_bar"], spec["vessel"]["center_xy"], spec["vessel"]["floor_z"], (.52, .36, .17))
    info["clean_bar"] = add_bar(A, "clean_bar", spec["clean_bar"], spec["clean_bar"]["xy"], spec["clean_tray"]["floor_z"], (.97, .97, .96))
    info["rack"] = add_rack(A, spec)
    info["stand"] = add_stand(A, spec)
    info["tube"] = add_tube(A, spec)
    info["screws"] = add_screws(A, spec)
    info["lid"] = add_lid(A, spec)
    return info


def add_vessel(A, spec):
    """The digestion vessel (static): stainless body on a fixture plate, a PTFE-lined bore, the holder ring (the ledge
    where the counterbore ends), the counterbore, a raised rim round the lid recess."""
    v = spec["vessel"]; hx, hy = v["center_xy"]
    steel = A.mat("VesselBody", (.72, .73, .75), .22, 1.); ptfe = A.mat("PTFELiner", (.95, .95, .93), .5)
    blue = A.mat("HolderRingBlue", (.10, .30, .75), .45)
    pm = A.pmat("vessel_steel", .30, .25); pl = A.pmat("ptfe_liner", v["liner_mu"], v["liner_mu"] - .02, "min")
    A.box(ROOT + "/Fixture/Plate", (hx, hy, BENCH_Z + 0.015), (0.16, 0.16, 0.03), A.mat("FixturePlate", (.12, .14, .16), .4, .6), .003)
    A.collider_box(ROOT + "/Fixture/PlateCol", (hx, hy, BENCH_Z + 0.015), (0.16, 0.16, 0.03), pm)
    P = ROOT + "/Fixture/Vessel"; A.xform(P, (hx, hy, 0.0))
    zt, zf, zr = v["top_z"], v["floor_z"], v["ring_z"]; rb = v["bore_d"] / 2; R = v["od"] / 2; rc = v["cbore_r"]
    _stack(A, P + "/Floor", [(_poly(R, 32), V_FOOT), (_poly(R, 32), zf)], steel, pl, .0004)
    A.prism(P + "/FloorVis", (0, 0, zf + 0.0002), rb - 0.0004, 0.0004, ptfe, 40)
    # the segments carry the steel look; the liner, the ring and the counterbore's lining are visual tubes 0.1-0.3 mm inside
    # (no hull thinner than 0.8 mm: PhysX cooks thinner ones too thick, which raised the holder ring by 0.6 mm)
    _ring(A, P + "/Bore", (0, 0), rb, rb, R, zf, zr, pl, 24, mat=steel, offset=.0005)
    _ring(A, P + "/Cbore", (0, 0), rc, rc, R, zr, zt - 0.001, pl, 24, mat=steel, offset=.0005)
    _ring(A, P + "/CboreMouth", (0, 0), rc, rc + 0.001, R, zt - 0.001, zt, pl, 16, mat=steel, offset=.0005)
    _tube(A, P + "/Liner", rb - 0.0003, rb - 0.0001, zf, zr - 0.0001, ptfe)
    _disc(A, P + "/HolderRingFace", rb - 0.0001, rc - 0.0002, zr + 0.00015, blue)
    for h in ((zt, zt + LID_T - 0.0008, RECESS_R, RECESS_R, "Rim"), (zt + LID_T - 0.0008, zt + LID_T, RECESS_R, RECESS_R + 0.0008, "RimMouth")):
        _ring(A, P + "/" + h[4], (0, 0), h[2], h[3], R, h[0], h[1], pm, 40, mat=steel, offset=.00015)
    A.box(P + "/Nameplate", (R + 0.0005, 0, V_FOOT + 0.06), (0.001, 0.04, 0.02), A.mat("PlateAlu", (.78, .78, .76), .35, .8), .0003)
    A.box(P + "/Hazard", (R + 0.0006, 0, V_FOOT + 0.10), (0.001, 0.03, 0.03), A.mat("HazardYellow", (.95, .80, .10), .5), .0003)
    return {"vessel": P}


def _tube(A, path, r0, r1, z0, z1, mat, nn=64):
    """Visual-only annular tube mesh (inner radius r0, outer r1)."""
    pts, faces = [], []
    for kk in range(nn):
        a0, a1 = 2 * math.pi * kk / nn, 2 * math.pi * (kk + 1) / nn
        for r, (p, q) in ((r1, (a0, a1)), (r0, (a1, a0))):
            i0 = len(pts); pts += [[r * math.cos(b), r * math.sin(b), z] for b, z in ((p, z0), (q, z0), (q, z1), (p, z1))]; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    return A.mesh(path, pts, faces, mat)


def _disc(A, path, r0, r1, z, mat, nn=64):
    """Visual-only flat ring facing up."""
    pts, faces = [], []
    for kk in range(nn):
        a0, a1 = 2 * math.pi * kk / nn, 2 * math.pi * (kk + 1) / nn
        i0 = len(pts); pts += [[r * math.cos(b), r * math.sin(b), z] for r, b in ((r0, a0), (r1, a0), (r1, a1), (r0, a1))]; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    return A.mesh(path, pts, faces, mat)


def add_tray(A, t, name, color):
    (bx, by), (ix, iy), h, w = t["center_xy"], t["inner"], t["wall_h"], 0.003
    P = ROOT + "/Trays/" + name; col = A.mat("Tray" + name, color, .5, .05); pm = A.pmat("tray_pp", .5, .45); zf = t["floor_z"]
    boxes = [("Floor", (bx, by, (BENCH_Z + zf) / 2), (ix + 2 * w, iy + 2 * w, zf - BENCH_Z))]
    for s, nm in ((1, "P"), (-1, "M")):
        boxes += [("WallY" + nm, (bx, by + s * (iy + w) / 2, zf + h / 2), (ix + 2 * w, w, h)), ("WallX" + nm, (bx + s * (ix + w) / 2, by, zf + h / 2), (w, iy, h))]
    for nm, c, sz in boxes:
        A.box(f"{P}/{nm}", c, sz, col, .0008); A.collider_box(f"{P}/{nm}Col", c, sz, pm, .0004)


def add_bar(A, name, b, xy, floor_z, color):
    """A PTFE magnetic stir bar lying on the surface at floor_z."""
    L, d = b["length"], b["d"]; P = PARTS[name]
    S._rigid(A, P, (xy[0], xy[1], floor_z + d / 2 + 0.0002), b["yaw_deg"], 0.003 + 0.1 * L)
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(P)).CreateEnableSpeculativeCCDAttr(True)
    n = 8; pts = []
    for x, rr in [(-L / 2, d / 2 * 0.55), (-L / 2 + d * 0.35, d / 2), (L / 2 - d * 0.35, d / 2), (L / 2, d / 2 * 0.55)]:
        pts += [[x, rr * math.cos(2 * math.pi * k / n + math.pi / n), rr * math.sin(2 * math.pi * k / n + math.pi / n)] for k in range(n)]
    h = A.hull(P + "/Body", pts, A.mat("PTFE_" + name, color, .45))
    A.make_collider(h, A.pmat("ptfe", b["mu"], b["mu"] * 0.8, "min"), .0004)
    A.box(P + "/Ring", (0, 0, 0), (0.0015, d * 1.005, d * 1.005), A.mat("PivotRing", (.3, .3, .32), .4), .0004)
    return P


def add_rack(A, spec):
    """The full rack (static): a block of round pockets, a blue-capped tube in every well but the orange one's."""
    r = spec["rack"]; cx, cy = r["center_xy"]; P = ROOT + "/Rack"; h2 = PITCH / 2
    white = A.mat("RackWhite", (.88, .89, .90), .5); pm = A.pmat("rack_pp", .3, .25); blue = A.mat("CapBlue", (.10, .25, .60), .45)
    dark = A.mat("RecessDark", (.03, .04, .06), .7)
    for k, w in enumerate(r["wells_xy"]):
        Q = P + f"/Well{k}"; mine = k == r["well"]
        _ring(A, Q + "/Pocket", w, POCKET_R, POCKET_R, 0, POCKET_Z, RACK_TOP, pm, 32, mat=white, half=h2)
        _ring(A, Q + "/Hole", w, WELL_R, WELL_R, 0, BENCH_Z + 0.002, POCKET_Z, pm, 16, mat=white, half=h2)
        if not mine:                          # neighbours: collar, cap and its recess (they do not move)
            zc = POCKET_Z + COLLAR_T
            _stack(A, Q + "/Capped", [([[w[0] + x, w[1] + y] for x, y in _poly(CAP_R, 32)], z) for z in (POCKET_Z, zc + CAP_H)], blue, pm)
            A.hull(Q + "/Recess", [[w[0] + x, w[1] + y, z] for x, y in _hex(HEX_AF) for z in (zc + CAP_H, zc + CAP_H + 0.0002)], dark)
    X, Y = COLS * PITCH, ROWS * PITCH; zc = (BENCH_Z + RACK_TOP) / 2; hz = RACK_TOP - BENCH_Z
    for s, nm in ((1, "P"), (-1, "M")):
        for ax, c, sz in (("X", (cx + s * (X + MARGIN) / 2, cy, zc), (MARGIN, Y + 2 * MARGIN, hz)), ("Y", (cx, cy + s * (Y + MARGIN) / 2, zc), (X, MARGIN, hz))):
            A.box(f"{P}/Skin{ax}{nm}", c, sz, white, .0008); A.collider_box(f"{P}/Skin{ax}{nm}Col", c, sz, pm, .0004)
    A.box(P + "/Tag", (cx, cy - Y / 2 - MARGIN - 0.0003, BENCH_Z + 0.05), (0.05, 0.0006, 0.018), A.mat("RackTag", (.95, .75, .15), .6), .0002)
    return P


def add_stand(A, spec):
    """The decapping stand (static, bolted down): a hexagonal socket for a tube's foot under a round guide."""
    s = spec["stand"]; c, yaw = s["center_xy"], s["yaw_deg"]; P = ROOT + "/Stand"
    grey = A.mat("StandGrey", (.42, .45, .50), .35, .7); pm = A.pmat("stand_alu", .30, .25); mark = A.mat("StandMark", (.95, .45, .05), .5)
    a, corner = SOCKET_AF / 2, GUIDE_R * math.cos(math.pi / 6); zs = STAND_FLOOR + SOCKET_H
    _stack(A, P + "/Floor", [([[c[0] + x, c[1] + y] for x, y in _poly(STAND_R, 32)], z) for z in (BENCH_Z, STAND_FLOOR)], grey, pm)
    # each sector of the socket and its bevelled mouth is one hull: with a seam between them, a foot that came down square
    # and centred stopped on it, 10 mm above the floor
    w = math.pi / 6
    for k in range(6):
        t = 2 * w * k + math.radians(yaw); at = lambda r, b, z: [c[0] + r * math.cos(b), c[1] + r * math.sin(b), z]
        pts = [at(r / math.cos(w), b, z) for r, z in ((a, STAND_FLOOR), (a, zs), (corner, zs + 0.0015)) for b in (t - w, t + w)]
        A.make_collider(A.hull(f"{P}/Socket/Seg{k:02d}", pts + [at(STAND_R, b, z) for z in (STAND_FLOOR, zs + 0.0015) for b in (t - w, t, t + w)], grey), pm, .0003)
    _ring(A, P + "/Guide", c, GUIDE_R, GUIDE_R, STAND_R, zs + 0.0015, STAND_TOP - 0.002, pm, 32, mat=grey)
    _ring(A, P + "/Mouth", c, GUIDE_R, GUIDE_R + 0.002, STAND_R, STAND_TOP - 0.002, STAND_TOP, pm, 32, mat=grey)
    A.xform(P + "/SocketShell", (c[0], c[1], 0.0))      # visual: the six socket sectors are round outside, like the rest
    _tube(A, P + "/SocketShell/Tube", STAND_R - 0.0012, STAND_R + 0.0001, STAND_FLOOR, zs + 0.0015, grey)
    A.hull(P + "/SocketHex", [[c[0] + x * math.cos(math.radians(yaw)) - y * math.sin(math.radians(yaw)), c[1] + x * math.sin(math.radians(yaw)) + y * math.cos(math.radians(yaw)), z]
                              for x, y in _hex(SOCKET_AF) for z in (STAND_FLOOR + 0.0001, STAND_FLOOR + 0.0002)], A.mat("SocketDark", (.05, .05, .06), .7))
    for k in range(6):                        # engraved marks on the top face: the directions of the socket's flats
        t = math.radians(yaw + 60 * k); q = A.xform(f"{P}/Mark{k}", (c[0] + 0.0205 * math.cos(t), c[1] + 0.0205 * math.sin(t), STAND_TOP), math.degrees(t))
        A.box(f"{P}/Mark{k}/Line", (0, 0, 0.0001), (0.010, 0.0014, 0.0002), mark, .00005)
    return P


def add_tube(A, spec):
    """The sample tube (hexagonal foot, collar, neck) hanging in its well by its collar, its cap on the declared thread."""
    st = A.stage; r = spec["rack"]; x, y = r["tube_xy"]; yaw = r["tube_yaw_deg"]; z = POCKET_Z - COLLAR_Z + 0.0002; T, C = PARTS["tube"], PARTS["cap"]
    clear = A.mat("TubeFrosted", (.80, .86, .88), .25)     # opaque: a see-through tube rendered black through the rack
    pm = A.pmat("tube_quartz", .35, .30)
    tp = S._rigid(A, T, (x, y, z), yaw, TUBE_MASS); UsdPhysics.MassAPI(tp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_SMALL, I_SMALL, I_AXIAL))
    zc, zn, e = COLLAR_Z + COLLAR_T, TUBE_H, REST
    for nm, lay in (("Foot", [(_hex(FOOT_AF - 0.0024), 0.0), (_hex(FOOT_AF), 0.0015), (_hex(FOOT_AF), FOOT_H)]), ("Body", [(_poly(TUBE_R, 32), FOOT_H), (_poly(TUBE_R, 32), COLLAR_Z)]),
                    ("Collar", [(_poly(COLLAR_R, 32), COLLAR_Z), (_poly(COLLAR_R, 32), zc)]), ("Neck", [(_poly(NECK_R, 32), zc), (_poly(NECK_R, 32), zn)])):
        _stack(A, f"{T}/{nm}", lay, clear, pm)
    # the collar comes to rest 0.05 mm above what it hangs on: flat on the ledge, a micrometre into it, PhysX at times took the
    # 2 mm of the ledge's width for the depth of the contact and threw the tube (one gentle landing in five)
    PhysxSchema.PhysxCollisionAPI(st.GetPrimAtPath(T + "/Collar")).GetRestOffsetAttr().Set(0.00005)
    A.prism(T + "/Mouth", (0, 0, zn + 0.0001), NECK_R - 0.0015, 0.0002, A.mat("SampleAmber", (.55, .30, .06), .3), 24)
    cp = S._rigid(A, C, (x, y, z + zc + CAP_GAP), yaw, CAP_MASS); UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_SMALL, I_SMALL, I_AXIAL))
    PhysxSchema.PhysxRigidBodyAPI(cp).CreateEnableSpeculativeCCDAttr(True)
    for body in (tp, cp):
        PhysxSchema.PhysxRigidBodyAPI(body).GetSolverPositionIterationCountAttr().Set(THREAD_ITERS)
    orange = A.mat("CapOrange", (.95, .42, .05), .45); mu = spec["cap"]["mu"]; pc = A.pmat("cap_ptfe", mu, mu - .02, "min"); zw = NECK_H + 0.0005
    _ring(A, C + "/Skirt", (0, 0), SKIRT_RIN + e, SKIRT_RIN + e, CAP_R - e, e, zw + e, pc, 24, mat=orange, rest=True)
    _stack(A, C + "/Web", [(_poly(CAP_R - e, 32), zw + e), (_poly(CAP_R - e, 32), CAP_H - HEX_D - e)], orange, pc, rest=True)
    # the key recess: six walls, each a slice of the round cap outside one flat
    for k in range(6):
        a0 = math.radians(60 * k); R6 = lambda p: [p[0] * math.cos(a0) - p[1] * math.sin(a0), p[0] * math.sin(a0) + p[1] * math.cos(a0)]
        arc = [[(CAP_R - e) * math.cos(t), (CAP_R - e) * math.sin(t)] for t in np.linspace(-math.pi / 6, math.pi / 6, 9)]
        flat = lambda f: [[f, -f * math.tan(math.pi / 6)], [f, f * math.tan(math.pi / 6)]]
        _stack(A, C + f"/Key{k}", [([R6(p) for p in flat(f) + arc], zz) for f, zz in ((HEX_AF / 2 + e, CAP_H - HEX_D - e), (HEX_AF / 2 + e, CAP_H - e))], orange, pc, .0002, rest=True)
    A.hull(C + "/RecessFloor", [[u, v, CAP_H - HEX_D + d] for u, v in _hex(HEX_AF - 0.0002) for d in (0.0, 0.0002)], A.mat("RecessShade", (.35, .13, .02), .7))
    A.prism(C + "/Vent", (0, 0, CAP_H - HEX_D + 0.0003), 0.0008, 0.0002, A.mat("RecessDark", (.03, .04, .06), .7), 12)
    j = UsdPhysics.RevoluteJoint.Define(st, THREAD)
    j.CreateBody0Rel().SetTargets([T]); j.CreateBody1Rel().SetTargets([C]); j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(zc + CAP_GAP))); j.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLowerLimitAttr(-0.3); j.CreateUpperLimitAttr(172.0); j.CreateCollisionEnabledAttr(True); j.CreateJointEnabledAttr(True)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(0.0); d.CreateDampingAttr(20.0); d.CreateTargetVelocityAttr(0.0); d.CreateMaxForceAttr(float(spec["cap"]["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim())
    return {"tube": T, "cap": C}


# ------------------------------------------------------------------------------------------------ the lid and its screws


def _rot(yaw_deg):
    c, s_ = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return np.array([[c, -s_], [s_, c]])


def body_to_world(spec, xy):
    return (np.array(spec["vessel"]["center_xy"]) + _rot(spec["lid"]["yaw_deg"]) @ np.asarray(xy, float)).tolist()


def screw_xy(spec, k):
    a = math.radians(spec["screws"]["angles_deg"][k]); r = spec["screws"]["r"]
    return body_to_world(spec, [r * math.cos(a), r * math.sin(a)])


def hand_sign(spec, k):
    return -1.0 if spec["screws"]["thread_hand"][k] == "left" else 1.0


def _fb_art(A, path, base_pos, iters=32):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(iters); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def add_screws(A, spec):
    """Two slotted cheese-head screws: links of fixed-base articulations, revolute joint (z), Coulomb friction
    torque (saturated damping drive), one-sided stop at the seat in the tightening direction (hand per screw)."""
    st = A.stage; sc = spec["screws"]; cv = spec["lid"]
    steel = A.mat("ScrewBlack", (.06, .06, .07), .35, .8); pm = A.pmat("screw_steel", .35, .30)
    out = []
    for k in range(2):
        sx, sy = screw_xy(spec, k)
        PM = ROOT + f"/Mech/Screw{k}"
        z_top = cv["top_z"] - 0.0005; z_bot = z_top - HEAD_H
        base = _fb_art(A, PM, (sx, sy, z_bot - 0.004))
        PL = PM + "/Head"; hy = sc["slot_yaw_deg"][k]
        hp = S._rigid(A, PL, (sx, sy, z_top), hy, SCREW_MASS)
        UsdPhysics.MassAPI(hp).CreateDiagonalInertiaAttr(Gf.Vec3f(SCREW_INERTIA, SCREW_INERTIA, SCREW_INERTIA))
        w2 = SLOT_W / 2
        for side in (-1, 1):
            arc = [[side * abs(HEAD_R * math.cos(a)), HEAD_R * math.sin(a)] for a in np.linspace(-math.pi / 2, math.pi / 2, 13)]
            arc = [[x, y] for x, y in arc if abs(x) >= w2]
            lo = [[side * w2, -math.sqrt(HEAD_R ** 2 - w2 ** 2)], [side * w2, math.sqrt(HEAD_R ** 2 - w2 ** 2)]] + arc
            hi = [[side * (w2 + SLOT_CH), -math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)], [side * (w2 + SLOT_CH), math.sqrt(HEAD_R ** 2 - (w2 + SLOT_CH) ** 2)]] + [[x, y] for x, y in arc if abs(x) >= w2 + SLOT_CH]
            pts = [[x, y, z] for x, y in lo for z in (-HEAD_H, -SLOT_CH)] + [[x, y, 0.0] for x, y in hi]
            h = A.hull(PL + f"/Col/Half{'P' if side > 0 else 'M'}", pts, None); A.make_collider(h, pm, .0003); UsdGeom.Imageable(h).MakeInvisible()
        fl = A.hull(PL + "/Col/Floor", [[x, y, z] for x, y in _poly(HEAD_R, 24) for z in (-HEAD_H, -SLOT_D)], None)
        A.make_collider(fl, pm, .0003); UsdGeom.Imageable(fl).MakeInvisible()
        A.prism(PL + "/Vis", (0, 0, -HEAD_H / 2), HEAD_R, HEAD_H, steel, 36)
        A.box(PL + "/VisSlot", (0, 0, -SLOT_D / 2 + 0.0001), (SLOT_W, 2 * HEAD_R - 0.0002, SLOT_D), A.mat("SlotDark", (.02, .02, .02), .7), .00005)
        PhysxSchema.PhysxRigidBodyAPI.Apply(st.GetPrimAtPath(PL)).CreateEnableSpeculativeCCDAttr(True)
        jt = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
        jt.CreateBody0Rel().SetTargets([base]); jt.CreateBody1Rel().SetTargets([PL]); jt.CreateAxisAttr("Z")
        qh = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(hy)).GetQuat()
        jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(HEAD_H + 0.004))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(float(qh.GetReal()), *map(float, qh.GetImaginary())))
        jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
        jt.CreateCollisionEnabledAttr(False)
        lo_, hi_ = (-0.3, 7200.0) if sc["thread_hand"][k] == "right" else (-7200.0, 0.3)
        jt.CreateLowerLimitAttr(float(lo_)); jt.CreateUpperLimitAttr(float(hi_))
        drv = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
        drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(20.0)
        drv.CreateMaxForceAttr(float(sc["friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
        PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
        A.prism(PM + "/ShankVis", (sx, sy, z_bot - 0.004), 0.0025, 0.008, steel, 16)
        out.append(PL)
    return out


def add_lid(A, spec):
    """Recessed steel lid (Ø76 x 8): inner disc + outer sectors with two open slots for the screw heads; paper label at
    a hidden spot; declared clamp (fixed joint to the world) while the screws are tight."""
    st = A.stage; cv = spec["lid"]; cx, cy = spec["vessel"]["center_xy"]; yaw = cv["yaw_deg"]
    zc = cv["seat_z"] + LID_T / 2 + 0.0001
    PC = PARTS["lid"]
    S._rigid(A, PC, (cx, cy, zc), yaw, cv["mass"])
    PhysxSchema.PhysxRigidBodyAPI(st.GetPrimAtPath(PC)).CreateEnableSpeculativeCCDAttr(True)
    pm = A.pmat("lid_steel", cv["mu"], cv["mu"] - .05)
    steel = A.mat("LidSteel", (.62, .64, .66), .28, 1.)
    h2 = LID_T / 2; r_in = SCREW_R - HEAD_R - 0.0012
    disc = A.hull(PC + "/Col/Core", [[x, y, z] for x, y in _poly(r_in, 48) for z in (-h2, h2)], steel)
    A.make_collider(disc, pm, .0002)
    sh = cv["slot_half_deg"]
    for nm, (a0, a1) in (("E", (-90.0 + sh, 90.0 - sh)), ("W", (90.0 + sh, 270.0 - sh))):
        arc = [[LID_R * math.cos(math.radians(a)), LID_R * math.sin(math.radians(a))] for a in np.linspace(a0, a1, 25)]
        h = A.hull(PC + f"/Col/{nm}", [[x, y, z] for x, y in arc + [[0.0, 0.0]] for z in (-h2, h2)], steel)
        A.make_collider(h, pm, .0002)
    lab = cv["label"]; lx, ly = lab["xy_local"]; sx_, sy_ = lab["size"]
    A.box(PC + "/Label", (lx, ly, h2 + 0.0001), (sx_, sy_, 0.0002), A.mat("LabelPaper", (.93, .92, .86), .9), .00005)
    A.make_collider(A.stage.GetPrimAtPath(PC + "/Label"), A.pmat("paper", .5, .45), .0002)
    for i, yy in enumerate((0.010, 0.005, 0.0, -0.005)):
        A.box(PC + f"/LabelText{i}", (lx, ly + yy, h2 + 0.00022), (sx_ * (0.7 if i else 0.8), 0.0016, 0.00002), A.mat("LabelInk", (.1, .1, .12), .8), .00001)
    A.box(PC + "/LabelTextRed", (lx, ly - 0.011, h2 + 0.00022), (sx_ * 0.6, 0.0035, 0.00002), A.mat("LabelInkRed", (.6, .06, .05), .8), .00001)
    cj = UsdPhysics.FixedJoint.Define(st, CLAMP)
    cj.CreateBody1Rel().SetTargets([PC])
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw)).GetQuat()
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(cx), float(cy), float(zc))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return {"lid": PC, "clamp": CLAMP}


def add_lights(A, spec):
    rects = [("HighBayA", (-0.2, 0.1, 2.9), (1.0, 1.0), 1500., 4700.), ("HighBayB", (1.0, 0.1, 2.9), (1.0, 1.0), 1500., 4700.),
             ("KeyFront", (1.8, -1.6, 2.0), (1.2, 0.9), 650., 5000.), ("RimBack", (-1.0, 0.8, 2.0), (0.8, 0.6), 350., 4200.)]
    return S.add_rect_lights(A, rects, (0.42, 0.0, 0.95), dome=(HDRI, 500., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Screw" in p: return "screw" + p.split("/Mech/Screw")[1][0]
    if "/Fixture/Vessel" in p: return "vessel"
    if "/Fixture/" in p: return "fixture"
    if "/Rack/" in p: return "rack"
    if "/Stand/" in p: return "stand"
    if "/Trays/" in p: return p.split("/Trays/")[1].split("/")[0].lower() + "_tray"
    if "/Bench/" in p: return "bench"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def tilt_deg(q):
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def _rel_yaw(env):
    return _yaw(env.part_state("cap")["quat_wxyz"]) - _yaw(env.part_state("tube")["quat_wxyz"])


def _cstate(env):
    st = getattr(env, "_dig", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        heads = []
        for k in range(2):
            h = SingleRigidPrim(prim_path=ROOT + f"/Mech/Screw{k}/Head", name=f"lid_screw{k}"); h.initialize(); heads.append(h)
        y0 = [_yaw(np.asarray(h.get_world_pose()[1], float)) for h in heads]
        st = env._dig = {"heads": heads, "prev": y0, "acc": [0.0, 0.0], "max": [0.0, 0.0], "clamp": True, "clamp_path": CLAMP, "n_clamp": 0,
                         "released_once": False, "cap_prev": _rel_yaw(env), "cap_acc": 0.0, "thread": True, "changes": []}
    return st


def screw_angles(env):
    st = _cstate(env)
    for k, h in enumerate(st["heads"]):
        y = _yaw(np.asarray(h.get_world_pose()[1], float))
        st["acc"][k] += _wrap(y - st["prev"][k]); st["prev"][k] = y
        st["max"][k] = max(st["max"][k], hand_sign(env.spec, k) * st["acc"][k])
    return [hand_sign(env.spec, k) * st["acc"][k] for k in range(2)]


def lid_seated(env, tol_mm=0.4, tol_deg=6.0):
    sp = env.spec; cv = sp["lid"]; c = env.part_state("lid")
    p = np.array(c["pos"]); q = c["quat_wxyz"]; hx, hy = sp["vessel"]["center_xy"]
    lat = math.hypot(p[0] - hx, p[1] - hy) * 1000
    dz = (p[2] - LID_T / 2 - cv["seat_z"]) * 1000; tilt = tilt_deg(q); dyaw = abs(_wrap(_yaw(q) - cv["yaw_deg"])); dyaw = min(dyaw, 180.0 - dyaw)
    return bool(lat <= 1.0 and abs(dz) <= tol_mm and tilt < 1.0 and dyaw <= tol_deg), {"lat_mm": lat, "dz_mm": dz, "tilt_deg": tilt, "dyaw_deg": dyaw}


def _lid_clamp(env, st, acc):
    """Declared: the lid is held to the vessel by its screws; let go at >= 720 deg on both, held again once seated and tight."""
    if st["clamp"] and all(a >= LOOSE_DEG for a in acc):
        UsdPhysics.Joint(env.stage.GetPrimAtPath(st["clamp_path"])).CreateJointEnabledAttr().Set(False)
        st["clamp"] = False; st["released_once"] = True
        st["changes"].append({"joint": st["clamp_path"], "change": "jointEnabled -> False (both screws loosened)"})
        env.event("lid_clamp_released", screws_deg=[round(a, 1) for a in acc], label="declared: both screws backed out (>= 2 turns)")
    elif not st["clamp"] and all(a <= TIGHT_DEG for a in acc):
        ok, d = lid_seated(env)
        if ok:
            c = env.part_state("lid"); st["n_clamp"] += 1; path = CLAMP + f"_{st['n_clamp']}"
            cj = UsdPhysics.FixedJoint.Define(env.stage, path); q = c["quat_wxyz"]
            cj.CreateBody1Rel().SetTargets([PARTS["lid"]])
            cj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, c["pos"]))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(*map(float, q)))
            cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
            st["clamp"] = True; st["clamp_path"] = path
            st["changes"].append({"joint": path, "change": "created (lid seated, both screws tight)"})
            env.event("lid_clamp_engaged", screws_deg=[round(a, 1) for a in acc], seat={k: round(vv, 3) for k, vv in d.items()},
                      label="declared: lid seated and both screws tightened to their seat")


def extra_state(env):
    """30 Hz: the screws' angles (loosening = +) and the lid clamp; the cap's angle on the tube (counter-clockwise = +) and
    whether its thread still holds; the two declared switches."""
    st = _cstate(env); acc = screw_angles(env)
    _lid_clamp(env, st, acc)
    if st["thread"]:
        y = _rel_yaw(env); st["cap_acc"] += _wrap(y - st["cap_prev"]); st["cap_prev"] = y
        if st["cap_acc"] >= RELEASE_DEG:
            UsdPhysics.Joint(env.stage.GetPrimAtPath(THREAD)).GetJointEnabledAttr().Set(False)
            st["thread"] = False; st["changes"].append({"joint": THREAD, "change": "jointEnabled -> False (the cap is unscrewed)"})
            env.event("cap_thread_released", turned_deg=round(st["cap_acc"], 1), label="declared: the cap is off its thread")
    return {"screw_deg": [round(a, 2) for a in acc], "screw_raw_deg": [round(a, 2) for a in st["acc"]], "screw_max_deg": [round(a, 2) for a in st["max"]],
            "clamp": bool(st["clamp"]), "clamp_released_once": bool(st["released_once"]), "cap_turned_deg": round(st["cap_acc"], 2), "cap_thread": bool(st["thread"])}


def audit_extra(env):
    return {"declared_joint_changes": list((getattr(env, "_dig", None) or {}).get("changes", [])), "note": "no pose writes to parts"}


def hud(env):
    try:
        st = env._dig; sp = env.spec; a = [hand_sign(sp, k) * st["acc"][k] for k in range(2)]
        return f"Measured: screws {a[0]:+.0f}° / {a[1]:+.0f}° (out at 720°) · lid clamp {'ON' if st['clamp'] else 'released'} · cap {st['cap_acc']:+.0f}° {'on its thread' if st['thread'] else 'off'}"
    except Exception:
        return ""


def _pose(env, k):
    c = env.part_state(k)
    return {"pos": np.round(c["pos"], 5).tolist(), "quat_wxyz": np.round(c["quat_wxyz"], 5).tolist()}


def privileged_observation(env):
    sp = env.spec; v = sp["vessel"]; st = getattr(env, "_dig", None); r5 = lambda a: [round(float(x), 5) for x in a]
    bars = {k: {**_pose(env, k), "size_m": {"length": round(sp[k]["length"], 5), "diameter": sp[k]["d"]}, "note": "PTFE stir bar (μ 0.1); pos = centre, local x = its axis"}
            for k in ("old_bar", "clean_bar")}
    trays = {k: {"center_xy": r5(sp[k]["center_xy"]), "inner_size_m": sp[k]["inner"], "floor_z": round(sp[k]["floor_z"], 5), "wall_height_m": sp[k]["wall_h"]}
             for k in ("wash_tray", "clean_tray", "cap_tray")}
    return {"objects": {**bars,
                        "lid": {**_pose(env, "lid"), "size_m": {"diameter": 2 * LID_R, "thickness": LID_T},
                                "note": "pos = centre; two open slots for the screw heads along its local +-y; a paper label is stuck on its top (position not reported)"},
                        "tube": {**_pose(env, "tube"), "size_m": {"body_diameter": 2 * TUBE_R, "height": TUBE_H, "foot_across_flats": FOOT_AF, "foot_height": FOOT_H,
                                                                  "collar_diameter": 2 * COLLAR_R, "collar_underside_z": COLLAR_Z, "collar_thickness": COLLAR_T, "neck_diameter": 2 * NECK_R, "neck_height": NECK_H},
                                 "note": "pos = the middle of its foot's underside, local z = its axis; a flat of the hexagonal foot faces local x"},
                        "cap": {**_pose(env, "cap"), "size_m": {"diameter": 2 * CAP_R, "height": CAP_H, "recess_across_flats": HEX_AF, "recess_depth": HEX_D},
                                "note": "pos = the middle of its underside (on the tube's collar); a flat of its hexagonal key recess faces local x"}},
            "fixtures": {"vessel": {"bore_axis_xy": r5(v["center_xy"]), "bore_diameter_m": round(v["bore_d"], 5), "bore_floor_z": round(v["floor_z"], 5), "top_z": round(v["top_z"], 5),
                                    "rim_top_z": round(v["rim_z"], 5), "counterbore_diameter_m": 2 * v["cbore_r"], "outer_diameter_m": v["od"],
                                    "note": "top_z = the lid's seat; the holder ring is the ledge where the counterbore ends (its depth is not reported)"},
                         "lid_recess": {"diameter_m": 2 * RECESS_R, "seat_z": round(sp["lid"]["seat_z"], 5), "rim_top_z": round(sp["lid"]["top_z"], 5)},
                         "screws": _screw_obs(env), "lid_clamp": "engaged" if (st is None or st["clamp"]) else "released",
                         **trays,
                         "rack": {"wells_xy": [r5(w) for w in sp["rack"]["wells_xy"]], "tube_well": sp["rack"]["well"], "pocket_diameter_m": 2 * POCKET_R, "pocket_floor_z": round(POCKET_Z, 5), "top_z": round(RACK_TOP, 5)},
                         "stand": {"center_xy": r5(sp["stand"]["center_xy"]), "socket_yaw_deg": round(sp["stand"]["yaw_deg"], 2), "socket_across_flats_m": SOCKET_AF, "floor_z": round(STAND_FLOOR, 5), "top_z": round(STAND_TOP, 5),
                                   "note": "a flat of the hexagonal socket faces socket_yaw_deg"},
                         "cap_thread": {"turned_deg": round(st["cap_acc"], 1) if st else 0.0, "state": "engaged" if (st is None or st["thread"]) else "released", "release_after_deg": RELEASE_DEG},
                         "bench_top_z": BENCH_Z, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def _screw_obs(env):
    sp = env.spec; sc = sp["screws"]; st = getattr(env, "_dig", None); heads = []
    for k in range(2):
        if st is not None:
            p, q = st["heads"][k].get_world_pose(); p = np.asarray(p, float); hy = _yaw(np.asarray(q, float))
        else:
            sx, sy = screw_xy(sp, k); p = np.array([sx, sy, sp["lid"]["top_z"] - 0.0005]); hy = sc["slot_yaw_deg"][k]
        heads.append({"head_top_center_xyz": np.round(p, 5).tolist(), "slot_yaw_deg": round(hy, 2), "head_diameter_m": 2 * HEAD_R,
                      "slot_width_m": SLOT_W, "slot_depth_m": SLOT_D, "turned_deg": round((st["acc"][k] if st else 0.0), 1),
                      "note": "the slot runs along slot_yaw_deg + 90 deg; turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand is not reported"})
    return heads


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "fingertip_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 5 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def pip_focus(env):
    return env.focus if env.focus is not None else env.tcp()


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a lab cell would have them; they do not follow the
    seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "vessel": ((0.72, -0.12, 1.26), (0.50, 0.09, 1.06), 38.0),
        "vessel_top": ((0.52, 0.08, 1.36), (0.50, 0.09, 1.09), 40.0),   # from above, onto the lid and into the bore
        "rack_top": ((0.50, -0.16, 1.32), (0.50, -0.14, 0.95), 34.0),
        "stand": ((0.50, -0.45, 1.10), (0.36, -0.27, 0.91), 40.0),
        "trays": ((0.52, 0.42, 1.16), (0.34, 0.26, 0.86), 24.0),        # wash tray and clean bar tray
        "green_tray": ((0.66, -0.44, 1.06), (0.53, -0.32, 0.87), 30.0),
    }
