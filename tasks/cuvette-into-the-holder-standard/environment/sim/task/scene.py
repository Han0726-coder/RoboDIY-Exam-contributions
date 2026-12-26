"""Scene module of the RoboDIY Exam task cuvette-into-the-holder.

Set the cuvette into the spectrometer's sample holder, all the way down, with its clear faces toward the beam.

A molecular-biology lab. On an epoxy bench stand a cuvette rack (four square wells) and a UV-Vis spectrometer. A quartz
cuvette (12.5 x 12.5 x 45 mm, walls 1.25 mm, open at the top) stands in one well of the rack: two opposite faces are
clear (the optical windows), the other two frosted. The spectrometer's sample holder is a square well 14 mm across in
its top face; the beam crosses it along the spectrometer's x axis. Seated on the holder's floor, the cuvette ends a few
millimetres below the spectrometer's top face: the stock fingers, which can hold it only by its outside, cannot follow it
down, and a quartz cuvette let fall into the holder cracks. How deep the holder is (where the cuvette's top ends: 4-10 mm
below the face) is hidden: the cameras see only the well's top 12 mm, below that it is drawn as a black floor.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part can touch is
a real PhysX collider (bench, rack: boxes around its wells, spectrometer: boxes around its holder well, cuvette: four
walls and a floor); the lab around is visual only. The rack and the spectrometer are static; the cuvette is a free rigid
body (its mass raised from about 6 g to 30 g and its inertia to 1e-5 kg m2 for solver stability). No declared
mechanism.
"""
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cuvette-into-the-holder"
TITLE = "Seat the cuvette in the spectrometer"
GOAL = "Set the cuvette into the spectrometer's sample holder, all the way down, with its clear faces toward the beam."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 34000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · holder depth hidden (found by touch)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how deep the spectrometer's holder is."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.85, 1.40), (0.42, 0.0, 0.84), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
PARTS = {"cuvette": ROOT + "/Cuvette"}
SEALABLE = {"cuvette": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

CUV, CUV_H, CUV_W = 0.0125, 0.045, 0.00125    # cuvette: outside square, height, wall (inside 10 x 10 mm)
CUV_MASS, CUV_I = 0.030, 1.0e-5
RACK = (0.100, 0.030, 0.020)                  # cuvette rack: x (along its wells), y, height
RACK_HOLE, RACK_FLOOR, RACK_PITCH = 0.0136, 0.005, 0.024
SPEC_BOX = (0.300, 0.240, 0.100)              # spectrometer body: x (the beam), y, height
WELL, WELL_X = 0.0140, -0.075                 # the holder's well: square opening, its place along the body's x
SHADE = 0.012                                 # visual only: how deep the cameras see into the well (deeper than any seated cuvette's top)
JOINT = 0.040                                 # visual only: the joint line round the spectrometer's body, above the bench


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    sx, sy, syaw = 0.53 + j(0.020), 0.16 + j(0.030), j(10.0)
    rx, ry, ryaw = 0.42 + j(0.020), -0.20 + j(0.030), j(10.0)
    well_k = int(rng.integers(0, 4))          # which rack well holds the cuvette
    turn = 90.0 * int(rng.integers(0, 4)) + j(3.0)   # the cuvette's turn in it (its clear faces along its local x)
    sink = float(rng.uniform(0.004, 0.010))   # hidden: the seated cuvette's top below the spectrometer's face
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    top = BT + SPEC_BOX[2]
    wx, wy = _rot(syaw, WELL_X, 0.0)
    kx, ky = _rot(ryaw, (well_k - 1.5) * RACK_PITCH, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": top + 0.06,
        "spectrometer": {"center_xy": r5([sx, sy]), "yaw_deg": round(syaw, 3), "size": list(SPEC_BOX), "top_z": round(top, 5)},
        "holder": {"center_xy": r5([sx + wx, sy + wy]), "opening": WELL, "top_z": round(top, 5),
                   "floor_z": round(top - sink - CUV_H, 5), "sink_m": round(sink, 5)},
        "rack": {"center_xy": r5([rx, ry]), "yaw_deg": round(ryaw, 3), "size": list(RACK), "well": well_k},
        "cuvette": {"size": [CUV, CUV, CUV_H], "wall": CUV_W, "mass": CUV_MASS, "mu": 0.3,
                    "center_xy": r5([rx + kx, ry + ky]), "bottom_z": round(BT + RACK_FLOOR, 5), "yaw_deg": round(ryaw + turn, 3)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["holder.floor_z / holder.sink_m (how deep the holder is: the seated cuvette's top 4-10 mm below the face)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.45, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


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
    """Epoxy lab bench (x -0.34..0.80, y -0.48..0.78; the tool station stands beyond its -y end) with white cabinets,
    the robot on a riser plate."""
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.48, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, (y0 + y1) / 2, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, (y0 + y1) / 2, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, (y0 + y1) / 2, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.30, 0.0, 0.30, 0.60)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.26, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    A.box(ROOT + "/Bench/Riser", (0.0, 0.0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    return {"bench_xy": [x0, x1, y0, y1]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("LabVinyl", (.62, .66, .64), .55), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    info["task"] = add_task(A, spec)
    return info


# --------------------------------------------------------------------------------------------------- the task parts
def _block_with_hole(A, P, name, hx, hy, z0, z1, size_xy, hole, mat, pm, offset=.0003, visual=True, collide=True):
    """Four boxes (in the parent xform's frame) around a square hole of side `hole` centred at (hx, hy) inside a block
    whose footprint is size_xy centred on (0, 0), from z0 to z1."""
    X, Y = size_xy; h = hole / 2; hz = z1 - z0; zc = (z0 + z1) / 2
    parts = [("L", ((-X / 2 + hx - h) / 2, 0), (hx - h + X / 2, Y)), ("R", ((X / 2 + hx + h) / 2, 0), (X / 2 - hx - h, Y)),
             ("F", (hx, (-Y / 2 + hy - h) / 2), (hole, hy - h + Y / 2)), ("B", (hx, (Y / 2 + hy + h) / 2), (hole, Y / 2 - hy - h))]
    for k, c, sz in parts:
        if visual:
            A.box(f"{P}/{name}{k}", (c[0], c[1], zc), (sz[0], sz[1], hz), mat, .0004)
        if collide:
            A.collider_box(f"{P}/{name}{k}Col", (c[0], c[1], zc), (sz[0], sz[1], hz), pm, offset)


def add_task(A, spec):
    sp = spec["spectrometer"]; sx, sy = sp["center_xy"]; syaw = sp["yaw_deg"]; SX, SY, SZ = SPEC_BOX
    hd = spec["holder"]; depth = sp["top_z"] - hd["floor_z"]; zf = SZ - depth          # the holder's floor, above the bench
    shell = A.mat("SpecShell", (.86, .87, .88), .45, .1)
    lid = A.mat("SpecLid", (.30, .33, .38), .4, .2)
    black = A.mat("HolderAnodised", (.05, .05, .06), .45, .4)
    orange = A.mat("BeamMark", (.95, .45, .05), .5)
    pm_s = A.pmat("spec_abs", .45, .4); pm_w = A.pmat("holder_alu", .3, .25)
    PS = ROOT + "/Spectrometer"
    A.xform(PS, (sx, sy, BT), syaw)
    # body: below the holder's floor a full block, around the well four boxes. Drawn with the joint at JOINT, the same for
    # every seed: its line runs round the outside and would show how deep the holder is
    A.box(PS + "/Base", (0, 0, JOINT / 2), (SX, SY, JOINT), shell, .004)
    A.collider_box(PS + "/BaseCol", (0, 0, zf / 2), (SX, SY, zf), pm_s, .0003)
    _block_with_hole(A, PS, "Body", WELL_X, 0.0, JOINT, SZ, (SX, SY), WELL, shell, pm_w, collide=False)
    _block_with_hole(A, PS, "Body", WELL_X, 0.0, zf, SZ, (SX, SY), WELL, shell, pm_w, visual=False)
    # the sample port (visual): a dark square plate open at the well, lining its walls, the beam marks along the body's x;
    # a black floor SHADE below the face keeps the holder's depth out of the colour and depth images
    A.xform(PS + "/Port", (WELL_X, 0, 0))
    _block_with_hole(A, PS + "/Port", "Plate", 0.0, 0.0, SZ - SHADE, SZ + 0.0004, (0.060, 0.060), WELL - 0.0002, black, None, collide=False)
    A.box(PS + "/PortHoleShade", (WELL_X, 0, SZ - SHADE), (WELL + 0.0004, WELL + 0.0004, 0.0002), A.mat("WellDark", (.01, .01, .012), .9), .00005)
    for s in (-1, 1):
        A.box(PS + f"/BeamMark{'N' if s < 0 else 'P'}", (WELL_X + s * 0.020, 0, SZ + 0.00045), (0.012, 0.003, 0.0002), orange, .00005)
        A.box(PS + f"/BeamTip{'N' if s < 0 else 'P'}", (WELL_X + s * 0.0275, 0, SZ + 0.00045), (0.003, 0.007, 0.0002), orange, .00005)
    A.box(PS + "/Lid", (0.060, 0, SZ + 0.003), (0.160, 0.200, 0.006), lid, .002)
    A.box(PS + "/Screen", (0.105, -0.060, SZ + 0.0062), (0.060, 0.045, 0.0004), A.mat("SpecScreen", (.05, .2, .3), .2, 0, emissive=(.2, .9, 1.4)), .0001)
    A.box(PS + "/Badge", (0.020, 0.070, SZ + 0.0062), (0.060, 0.012, 0.0004), A.mat("SpecBadge", (.75, .77, .80), .4, .6), .0001)
    for s in (-1, 1):                                                   # rubber feet (visual)
        for t in (-1, 1):
            A.box(PS + f"/Foot{s + 1}{t + 1}", (s * (SX / 2 - 0.02), t * (SY / 2 - 0.02), 0.001), (0.02, 0.02, 0.002), black, .002)
    # the rack: a white block with four square wells (5 mm floor), boxes round each well
    r = spec["rack"]; rx, ry = r["center_xy"]; RX, RY, RZ = RACK
    white = A.mat("RackWhitePP", (.92, .92, .90), .55)
    pm_r = A.pmat("rack_pp", .45, .4)
    PR = ROOT + "/Rack"
    A.xform(PR, (rx, ry, BT), r["yaw_deg"])
    A.box(PR + "/Floor", (0, 0, RACK_FLOOR / 2), (RX, RY, RACK_FLOOR), white, .001)
    A.collider_box(PR + "/FloorCol", (0, 0, RACK_FLOOR / 2), (RX, RY, RACK_FLOOR), pm_r, .0003)
    h = RACK_HOLE / 2; zc = (RACK_FLOOR + RZ) / 2; hz = RZ - RACK_FLOOR
    xs = [(k - 1.5) * RACK_PITCH for k in range(4)]
    edges = [-RX / 2] + [x for c in xs for x in (c - h, c + h)] + [RX / 2]
    for i in range(0, len(edges), 2):                                   # the walls across the rack, between wells
        x0, x1 = edges[i], edges[i + 1]
        A.box(PR + f"/Bar{i // 2}", ((x0 + x1) / 2, 0, zc), (x1 - x0, RY, hz), white, .001)
        A.collider_box(PR + f"/Bar{i // 2}Col", ((x0 + x1) / 2, 0, zc), (x1 - x0, RY, hz), pm_r, .0003)
    for k, c in enumerate(xs):                                          # the two long walls beside each well
        for s in (-1, 1):
            w = (RY - RACK_HOLE) / 2
            cc = (c, s * (h + w / 2), zc)
            A.box(PR + f"/Side{k}{'N' if s < 0 else 'P'}", cc, (RACK_HOLE, w, hz), white, .0005)
            A.collider_box(PR + f"/Side{k}{'N' if s < 0 else 'P'}Col", cc, (RACK_HOLE, w, hz), pm_r, .0003)
    # the cuvette: a free body standing in its rack well; frame at the centre of its underside; clear faces along local x
    c = spec["cuvette"]; cx, cy = c["center_xy"]
    prim = S.rigid(A, PARTS["cuvette"], (cx, cy, c["bottom_z"]), c["yaw_deg"], CUV_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(CUV_I, CUV_I, CUV_I))
    UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, CUV_H * 0.45))
    # nothing here has an opacity below 1: the renderer draws such surfaces over nearer opaque ones (the frosted faces, the
    # spectrometer). A clear face is therefore drawn as its edges only; one sees through it to the sample
    quartz = A.mat("CuvetteQuartz", (.45, .68, .78), .1)
    frost = A.mat("CuvetteFrost", (.93, .94, .94), .85)
    pm_c = A.pmat("cuvette_quartz", c["mu"], c["mu"] - .05)
    o = CUV / 2 - CUV_W / 2
    walls = [("ClearN", (-o, 0, CUV_H / 2), (CUV_W, CUV, CUV_H), quartz), ("ClearP", (o, 0, CUV_H / 2), (CUV_W, CUV, CUV_H), quartz),
             ("FrostN", (0, -o, CUV_H / 2), (CUV - 2 * CUV_W, CUV_W, CUV_H), frost), ("FrostP", (0, o, CUV_H / 2), (CUV - 2 * CUV_W, CUV_W, CUV_H), frost),
             ("Floor", (0, 0, CUV_W / 2), (CUV - 2 * CUV_W, CUV - 2 * CUV_W, CUV_W), quartz)]
    for nm_, cc, sz, m in walls:
        if nm_.startswith("Clear"):
            for k, y, z, w, h in (("E0", -o, CUV_H / 2, CUV_W, CUV_H), ("E1", o, CUV_H / 2, CUV_W, CUV_H),
                                  ("Bottom", 0, CUV_W / 2, CUV - 2 * CUV_W, CUV_W), ("Top", 0, CUV_H - CUV_W / 2, CUV - 2 * CUV_W, CUV_W)):
                A.box(PARTS["cuvette"] + "/" + nm_ + k, (cc[0], y, z), (CUV_W, w, h), m, .0002)
        else:
            A.box(PARTS["cuvette"] + "/" + nm_, cc, sz, m, .0002)
        A.collider_box(PARTS["cuvette"] + "/" + nm_ + "Col", cc, sz, pm_c, .0002)
    A.box(PARTS["cuvette"] + "/Sample", (0, 0, CUV_W + 0.0125), (CUV - 2 * CUV_W - 0.0002, CUV - 2 * CUV_W - 0.0002, 0.025),
          A.mat("SampleBlue", (.10, .25, .80), .3), .0001)
    return {"spectrometer": PS, "rack": PR, "cuvette": PARTS["cuvette"]}


def post_build(H, spec):
    """No declared mechanism: the holder's depth is plain geometry (hidden), the cuvette a free body."""
    UsdGeom.Scope.Define(H["stage"], ROOT + "/Mech")
    return {}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Spectrometer" in p: return "spectrometer"
    if "/Rack" in p: return "rack"
    if "/Bench/" in p: return "bench"
    return None


def _axis_x(q):
    w, x, y, z = [float(v) for v in q]
    return np.array([1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y)])


def beam_error_deg(spec, q):
    """How far the cuvette's clear-face axis (its local x) is turned from the beam (the spectrometer's x), mod 180."""
    a = _axis_x(q); yaw = math.degrees(math.atan2(a[1], a[0]))
    d = (yaw - spec["spectrometer"]["yaw_deg"]) % 180.0
    return min(d, 180.0 - d)


def _seat_mm(env):
    """The cuvette's underside above the holder's floor (mm)."""
    return 1000.0 * (float(env.part_state("cuvette")["pos"][2]) - env.spec["holder"]["floor_z"])


def extra_state(env):
    """30 Hz: the cuvette's underside above the holder's floor (cuvette_above_floor_mm); the first time it is down to
    1 mm there and inside the well, the event cuvette_seated."""
    st = getattr(env, "_cv", None)
    if st is None:
        st = env._cv = {"seated": False}
    s = env.part_state("cuvette"); p = np.asarray(s["pos"], float); hc = np.array(env.spec["holder"]["center_xy"])
    seat = _seat_mm(env); inside = float(np.hypot(*(p[:2] - hc))) < 0.003
    if not st["seated"] and inside and seat < 1.0:
        st["seated"] = True
        env.event("cuvette_seated", above_floor_mm=round(seat, 2), beam_error_deg=round(beam_error_deg(env.spec, s["quat_wxyz"]), 1),
                  label="the cuvette is down on the holder's floor")
    return {"cuvette_above_floor_mm": round(seat, 2), "cuvette_seated": bool(st["seated"])}


def hud(env):
    try:
        s = env.part_state("cuvette")
        return f"Measured: cuvette {_seat_mm(env):+.1f} mm above the holder's floor · clear faces {beam_error_deg(env.spec, s['quat_wxyz']):.0f}° off the beam"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; s = sp["spectrometer"]; hd = sp["holder"]; r = sp["rack"]
    st = env.part_state("cuvette")
    objs = {"cuvette": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                        "outer_m": [CUV, CUV, CUV_H], "inner_m": [CUV - 2 * CUV_W, CUV - 2 * CUV_W], "wall_m": CUV_W, "mass_kg": CUV_MASS,
                        "note": "pos = the centre of the cuvette's underside; open at the top; its two clear faces (the optical "
                                "windows) face along its local x, the frosted ones along its local y; quartz: never let it fall"}}
    fx = {"spectrometer": {"center_xy": s["center_xy"], "yaw_deg": s["yaw_deg"], "size_m": list(SPEC_BOX), "top_z": s["top_z"],
                           "beam_axis": "the spectrometer's local x (orange marks either side of the sample port)",
                           "note": "it does not move"},
          "holder": {"center_xy": hd["center_xy"], "opening_m": [WELL, WELL], "top_z": hd["top_z"],
                     "note": "a square well in the sample port, its sides along the spectrometer's axes; how deep it is (where a "
                             "seated cuvette's top ends below the face) is not reported"},
          "rack": {"center_xy": r["center_xy"], "yaw_deg": r["yaw_deg"], "size_m": list(RACK), "well_opening_m": RACK_HOLE,
                   "well_depth_m": RACK[2] - RACK_FLOOR},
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is added
    by the platform."""
    return {
        "overview": MAIN_CAM,
        "spectrometer": ((0.62, -0.10, BT + 0.42), (0.47, 0.15, BT + 0.10), 24.0),   # from above onto the sample port
        "rack": ((0.66, -0.36, BT + 0.30), (0.42, -0.20, BT + 0.02), 24.0),           # the cuvette rack
    }
