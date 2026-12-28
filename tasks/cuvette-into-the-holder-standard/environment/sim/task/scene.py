"""UV-Vis sample measurement on a laboratory bench."""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "cuvette-into-the-holder"
TITLE = "Run a spectrometer measurement"
GOAL = "Exchange the blank for the sample, seal it, select the method filter and start the measurement."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 34000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · holder depth hidden (found by touch)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 4 prints). Hidden: how deep the spectrometer's holder is."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.85, 1.40), (0.42, 0.0, 0.84), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
PARTS = {name: ROOT + "/" + name.capitalize() for name in ("cuvette", "lid", "latch", "blank", "stopper", "collar", "wheel", "button", "vent")}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [ROOT + "/Mech/" + name for name in
                   ("CoverSlide", "LatchSpring", "BlankLeaf", "StopperSeal", "WheelDetent", "ButtonSpring", "VentBond")]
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
    spec["blank"] = {"center_xy": spec["holder"]["center_xy"], "bottom_z": top-.0035-CUV_H, "yaw_deg": syaw,
                     "pull_N": float(rng.uniform(4, 8))}
    spec["hidden"].append("blank leaf spring release load (4–8 N)")
    spec["stopper_N"] = float(rng.uniform(6, 12))
    spec["wheel"] = {"target": int(rng.integers(1, 12)), "torque_Nm": float(rng.uniform(.15, .35))}
    spec["button"] = {"force": float(rng.uniform(3, 7)), "stiffness": float(rng.uniform(2450, 3800)),
                      "depth": float(rng.uniform(.005, .014))}
    spec["hidden"] += ["stopper sealing load", "wheel detent torque", "start switch depth, spring and actuation load"]
    spec["vent_corner"] = int(rng.integers(4))
    spec["hidden"].append("sample overflow vent clocking, one of four corners")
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
    for name in ("cuvette", "blank"):
        add_cell(A, spec, name)
    add_vent(A, spec)
    add_chamber(A, spec)
    add_console(A, spec)
    add_stopper(A, spec)
    return {"spectrometer": PS, "rack": PR, "cuvette": PARTS["cuvette"]}


def add_cell(A, spec, name):
    c = spec[name]; cx, cy = c["center_xy"]
    prim = S.rigid(A, PARTS[name], (cx, cy, c["bottom_z"]), c["yaw_deg"], CUV_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(CUV_I, CUV_I, CUV_I))
    UsdPhysics.MassAPI(prim).CreateCenterOfMassAttr(Gf.Vec3f(0.0, 0.0, CUV_H * 0.45))
    # nothing here has an opacity below 1: the renderer draws such surfaces over nearer opaque ones (the frosted faces, the
    # spectrometer). A clear face is therefore drawn as its edges only; one sees through it to the sample
    quartz = A.mat("CuvetteQuartz", (.45, .68, .78), .1)
    frost = A.mat("CuvetteFrost", (.93, .94, .94), .85)
    pm_c = A.pmat("cuvette_quartz", c.get("mu", .30), c.get("mu", .30) - .05)
    o = CUV / 2 - CUV_W / 2
    walls = [("ClearN", (-o, 0, CUV_H / 2), (CUV_W, CUV, CUV_H), quartz), ("ClearP", (o, 0, CUV_H / 2), (CUV_W, CUV, CUV_H), quartz),
             ("FrostN", (0, -o, CUV_H / 2), (CUV - 2 * CUV_W, CUV_W, CUV_H), frost), ("FrostP", (0, o, CUV_H / 2), (CUV - 2 * CUV_W, CUV_W, CUV_H), frost),
             ("Floor", (0, 0, CUV_W / 2), (CUV - 2 * CUV_W, CUV - 2 * CUV_W, CUV_W), quartz)]
    for nm_, cc, sz, m in walls:
        if nm_.startswith("Clear"):
            for k, y, z, w, h in (("E0", -o, CUV_H / 2, CUV_W, CUV_H), ("E1", o, CUV_H / 2, CUV_W, CUV_H),
                                  ("Bottom", 0, CUV_W / 2, CUV - 2 * CUV_W, CUV_W), ("Top", 0, CUV_H - CUV_W / 2, CUV - 2 * CUV_W, CUV_W)):
                A.box(PARTS[name] + "/" + nm_ + k, (cc[0], y, z), (CUV_W, w, h), m, .0002)
        else:
            A.box(PARTS[name] + "/" + nm_, cc, sz, m, .0002)
        A.collider_box(PARTS[name] + "/" + nm_ + "Col", cc, sz, pm_c, .0002)
    if name == "blank":
        for side in (-1, 1):
            solid(A, PARTS[name]+f"/Return{side+1}", (0, side*.00445, CUV_H-.003),
                  (.0098, .0011, .002), quartz, pm_c)
        joint(A, "BlankLeaf", name, (cx, cy, c["bottom_z"]), c["yaw_deg"], "transZ", (0., .004), 3200., 3.)
        return
    A.box(PARTS[name] + "/Sample", (0, 0, CUV_W + .0205), (CUV - 2 * CUV_W - 0.0002, CUV - 2 * CUV_W - 0.0002, .041),
          A.mat("SampleBlue", (.10, .25, .80), .3), .0001)


# Positions on the instrument are in its local frame, heights above its top face.
TRAVEL = .060
LID_X = WELL_X - .020
PEDAL_X = LID_X - .023
LATCH_Z = .020
M = ROOT + "/Mech"


def point(spec, x, y, z):
    sp = spec["spectrometer"]
    dx, dy = _rot(sp["yaw_deg"], x, y)
    return np.array([sp["center_xy"][0] + dx, sp["center_xy"][1] + dy, sp["top_z"] + z])


def solid(A, path, center, size, mat, pm):
    A.box(path, center, size, mat, .00015)
    return A.collider_box(path + "Col", center, size, pm, .00015)


def moving(A, name, pos, yaw, mass, inertia):
    body = S.rigid(A, PARTS[name], pos, yaw, mass)
    UsdPhysics.MassAPI(body).CreateDiagonalInertiaAttr(Gf.Vec3f(inertia, inertia, inertia))
    return PARTS[name]


def joint(A, name, child, pos, yaw, axis, limits, stiffness, damping, parent=None):
    j = UsdPhysics.Joint.Define(A.stage, M + "/" + name)
    if parent:
        j.GetBody0Rel().SetTargets([Sdf.Path(PARTS[parent])])
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS[child])])
    angle = math.radians(yaw) / 2
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, pos)))
    j.CreateLocalRot0Attr(Gf.Quatf(math.cos(angle), 0, 0, math.sin(angle)))
    j.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    for ax in ("transX", "transY", "transZ", "rotX", "rotY", "rotZ"):
        limit = UsdPhysics.LimitAPI.Apply(j.GetPrim(), ax)
        lo, hi = limits if ax == axis else (1., -1.)
        limit.CreateLowAttr(lo)
        limit.CreateHighAttr(hi)
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), axis)
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(float(stiffness))
    drive.CreateDampingAttr(float(damping))
    drive.CreateTargetPositionAttr(0.)
    j.CreateCollisionEnabledAttr(False)
    return drive


def add_chamber(A, spec):
    yaw = spec["spectrometer"]["yaw_deg"]
    pm = A.pmat("chamber_guide", .2, .15)
    grey = A.mat("ChamberCover", (.16, .22, .27), .42, .5)
    amber = A.mat("LatchAmber", (.92, .48, .10), .42)
    rail = A.mat("Rail", (.52, .55, .56), .4, .6)
    pose = point(spec, LID_X, 0, .011)
    lid = moving(A, "lid", pose, yaw, .15, .00009)
    solid(A, lid + "/Sheet", (.018, 0, .002), (.056, .047, .004), grey, pm)
    # Open socket in the cover, physically separate from the spring pedal.
    for sign in (-1, 1):
        solid(A, lid + f"/Cheek{sign+1}", (sign*.0055, 0, .009), (.003, .015, .010), rail, pm)
        solid(A, lid + f"/End{sign+1}", (0, sign*.006, .009), (.008, .003, .010), rail, pm)
    solid(A, lid + "/Pawl", (-.0105, 0, .0004), (.005, .0022, .005), rail, pm)
    joint(A, "CoverSlide", "lid", pose, yaw, "transY", (0., TRAVEL), 0., 10.)
    pos = point(spec, PEDAL_X, TRAVEL/2, LATCH_Z)
    pedal = moving(A, "latch", pos, yaw, .035, .00004)
    solid(A, pedal + "/Strip", (0, 0, -.002), (.006, .086, .004), amber, pm)
    solid(A, pedal + "/Spine", (.006, 0, -.0128), (.015, .074, .002), amber, pm)
    for i in range(12):
        solid(A, pedal + f"/Tooth{i}", (.0115, (i-5.5)*.006, -.0104), (.0035, .002, .0032), amber, pm)
    joint(A, "LatchSpring", "latch", pos, yaw, "transZ", (-.0045, 0.), 1050., 3.)
    base = ROOT + "/Spectrometer"
    for sign in (-1, 1):
        solid(A, base + f"/LatchGuard{sign+1}", (PEDAL_X + sign*.007, TRAVEL/2, SPEC_BOX[2]+.021),
              (.006, .106, .008), rail, pm)
    for sign in (-1, 1):
        solid(A, base + f"/LatchEnd{sign+1}", (PEDAL_X, TRAVEL/2 + sign*.050, SPEC_BOX[2]+.021),
              (.008, .006, .008), rail, pm)


def cover_state(env):
    sp = env.spec
    yc = np.array(_rot(sp["spectrometer"]["yaw_deg"], 0, 1))
    slide = float((np.asarray(env.part_state("lid")["pos"]) - point(sp, LID_X, 0, .011))[:2] @ yc)
    press = float(point(sp, PEDAL_X, TRAVEL/2, LATCH_Z)[2] - env.part_state("latch")["pos"][2])
    return slide, press


# All coordinates on the console are relative to its top face.
WHEEL = (.025, -.044, .017)
RADIUS = .035
BUTTON = (.072, .045, .027)
LAMP = ROOT + "/Spectrometer/Panel/StartLamp"
SEGMENTS = ("abcdef", "bc", "abdeg", "abcdg", "bcfg", "acdfg", "acdefg", "abc", "abcdefg", "abcdfg")


def digits(A, path, number, mat):
    """Raised seven-segment numerals on the horizontal face, read from the front."""
    chars = str(number)
    for i, char in enumerate(chars):
        for k, (x, y) in zip("abcdefg", ((0, 2), (1, 1), (1, -1), (0, -2), (-1, -1), (-1, 1), (0, 0))):
            if k in SEGMENTS[int(char)]:
                dx = (i - (len(chars)-1)/2) * .009
                size = (.0053, .0011) if k in "adg" else (.0011, .0053)
                A.box(path + f"/D{i}{k}", (dx+x*.003, y*.003, 0), (*size, .0003), mat, .00008)


def add_console(A, spec):
    yaw = spec["spectrometer"]["yaw_deg"]
    panel = ROOT + "/Spectrometer/Panel"
    A.xform(panel, (0, 0, SPEC_BOX[2]))
    pm = A.pmat("console", .35, .28)
    grey = A.mat("ControlPanel", (.18, .23, .26), .45)
    white = A.mat("Ink", (.95, .94, .86), .6)
    blue = A.mat("WheelBlue", (.17, .38, .48), .5)
    red = A.mat("MethodCard", (.68, .035, .045), .65)
    # Each dimple has a floor and four sides. A rigid hood leaves one arc accessible.
    center = point(spec, *WHEEL)
    rotor = moving(A, "wheel", center, yaw, .11, .00010)
    A.make_collider(A.prism(rotor+"/Disk", (0, 0, -.002), .041, .004, blue, 48), pm, .00015)
    for i in range(12):
        a = 15 + 30*i
        c, s = _rot(a, RADIUS, 0)
        p = rotor+f"/Dimple{i}"
        A.xform(p, (c, s, 0), a)
        for sign in (-1, 1):
            solid(A, p+f"/Tang{sign+1}", (0, sign*.0028, .0015), (.0072, .0016, .003), blue, pm)
            solid(A, p+f"/Rad{sign+1}", (sign*.0028, 0, .0015), (.0016, .004, .003), blue, pm)
    bearing = UsdPhysics.RevoluteJoint.Define(A.stage, M + "/WheelDetent")
    bearing.GetBody1Rel().SetTargets([Sdf.Path(rotor)])
    bearing.CreateAxisAttr("Z")
    bearing.CreateLocalPos0Attr(Gf.Vec3f(*map(float, center)))
    a = math.radians(yaw)/2
    bearing.CreateLocalRot0Attr(Gf.Quatf(math.cos(a), 0, 0, math.sin(a)))
    d = UsdPhysics.DriveAPI.Apply(bearing.GetPrim(), "angular")
    d.CreateTypeAttr("force")
    d.CreateStiffnessAttr(spec["wheel"]["torque_Nm"]/15)
    d.CreateDampingAttr(.0006)
    d.CreateMaxForceAttr(spec["wheel"]["torque_Nm"])
    d.CreateTargetPositionAttr(0.)
    wx, wy, wz = WHEEL
    hood = panel + "/Hood"
    A.xform(hood, (wx, wy, 0))
    for sign in (-1, 1):
        solid(A, hood+f"/Wall{sign+1}", (sign*.047, 0, .013), (.006, .098, .026), grey, pm)
        solid(A, hood+f"/End{sign+1}", (0, sign*.047, .013), (.088, .006, .026), grey, pm)
    _block_with_hole(A, hood, "Top", .034, 0, .023, .027, (.098, .098), .027, grey, pm)
    # Narrow the radial opening while preserving room for a complete detent stroke.
    for sign in (-1, 1):
        solid(A, hood+f"/Lip{sign+1}", (.034+sign*.0095, 0, .025), (.008, .027, .004), grey, pm)
    card = panel + "/Method"
    A.xform(card, (-.033, -.085, .001))
    solid(A, card+"/Card", (0, 0, 0), (.035, .023, .002), red, pm)
    A.xform(card+"/Number", (0, 0, .0012))
    digits(A, card+"/Number", spec["wheel"]["target"], white)
    for i in range(12):
        path = hood + f"/Index{i}"
        prim = A.xform(path, (-.008, 0, .0273))
        digits(A, path, i, white)
        if i:
            UsdGeom.Imageable(prim).MakeInvisible()
    bx, by, bz = BUTTON
    block = panel+"/Switch"
    A.xform(block, (bx, by, 0))
    _block_with_hole(A, block, "Guide", 0, 0, .001, bz, (.045, .035), .004, grey, pm)
    # Black optical baffle hides the resting plunger depth, as in the sample port.
    A.box(block+"/DarkBore", (0, 0, bz-.003), (.004, .004, .0001),
          A.mat("BoreShade", (.012, .014, .016), .9), .00004)
    pos = point(spec, bx, by, bz-spec["button"]["depth"])
    button = moving(A, "button", pos, yaw, .010, .000001)
    solid(A, button+"/Plunger", (0, 0, -.0008), (.0032, .0032, .0016), red, pm)
    joint(A, "ButtonSpring", "button", pos, yaw, "transZ", (-.0038, 0.), spec["button"]["stiffness"], 3.)
    for name, offset, color in (("StartLamp", -.014, (.07, .95, .16)), ("ContactLamp", .014, (1., .55, .04))):
        off = (bx+offset, by, bz+.0003)
        A.prism(panel+"/"+name+"Off", off, .003, .0006, grey, 16)
        on = A.prism(panel+"/"+name, (off[0], off[1], off[2]+.0004), .003, .0006,
                     A.mat(name, color, .25, emissive=color), 16)
        UsdGeom.Imageable(on).MakeInvisible()


VENT_OFFSET = .00555
VENT_HEIGHT = .0023
VENT_LIMIT_N = 3.0
SWITCH_OVERTRAVEL_MM = .45


def add_vent(A, spec):
    """A fused glass capillary bonded to the rim, separately instrumented at its root."""
    cell = spec["cuvette"]
    x, y = _rot(90 * spec["vent_corner"], VENT_OFFSET, VENT_OFFSET)
    dx, dy = _rot(cell["yaw_deg"], x, y)
    c = cell["center_xy"]
    pose = (c[0]+dx, c[1]+dy, cell["bottom_z"]+CUV_H)
    vent = moving(A, "vent", pose, cell["yaw_deg"], .0015, .00000015)
    glass = A.mat("VentGlass", (.48, .73, .78), .17)
    pm = A.pmat("vent_glass", .28, .24)
    _block_with_hole(A, vent, "Tip", 0, 0, 0, VENT_HEIGHT,
                     (.00135, .00135), .00045, glass, pm, offset=.00008)
    bond = UsdPhysics.FixedJoint.Define(A.stage, M+"/VentBond")
    bond.GetBody0Rel().SetTargets([Sdf.Path(PARTS["cuvette"])])
    bond.GetBody1Rel().SetTargets([Sdf.Path(vent)])
    bond.CreateLocalPos0Attr(Gf.Vec3f(x, y, CUV_H))
    bond.CreateCollisionEnabledAttr(False)


def sustained(st, key, value, limit):
    window = st.setdefault(key, [])
    window.append(value)
    if len(window) > 3:
        window.pop(0)
    return len(window) == 3 and sorted(window)[1] > limit


def fracture_vent(env):
    # Leave the bonded mass and remove only the chipped, protruding lip.
    for side in "LRFB":
        path = PARTS["vent"] + "/Tip" + side
        UsdGeom.Imageable(env.stage.GetPrimAtPath(path)).MakeInvisible()
        UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(path+"Col")).GetCollisionEnabledAttr().Set(False)


def add_stopper(A, spec):
    """A PTFE plug with a compliant snap collar. Its guide and shoulder are real contacts."""
    sx, sy = spec["rack"]["center_xy"]
    pos = (sx, sy+.065, BT+.004)
    yaw = spec["rack"]["yaw_deg"]
    ptfe = A.mat("PTFE", (.88, .86, .71), .6)
    band = A.mat("SealBand", (.32, .53, .53), .55)
    pm = A.pmat("ptfe", .45, .35)
    core = moving(A, "stopper", pos, yaw, .014, .000001)
    solid(A, core+"/Pilot", (0, 0, -.0002), (.008, .008, .0076), ptfe, pm)
    solid(A, core+"/Shoulder", (0, 0, .0044), (.0093, .0093, .0016), ptfe, pm)
    solid(A, core+"/Post", (0, 0, .0081), (.004, .004, .006), ptfe, pm)
    collar = moving(A, "collar", pos, yaw, .005, .0000004)
    # The +x,+y corner is relieved through the collar, leaving space for the vent.
    for side, bounds in (("South", (-.006, .006, -.006, -.0042)),
                         ("West", (-.006, -.0042, -.0042, .006)),
                         ("East", (.0042, .006, -.0042, .0036)),
                         ("North", (-.0042, .0036, .0042, .006))):
        x0, x1, y0, y1 = bounds
        solid(A, collar+"/Lip"+side, ((x0+x1)/2, (y0+y1)/2, .0008),
              (x1-x0, y1-y0, .0016), band, pm)
    joint(A, "StopperSeal", "collar", (0, 0, 0), 0., "transZ", (0., .0031), 5000., 1., parent="stopper")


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


def tilt(q):
    return math.degrees(math.acos(float(np.clip(1-2*(q[1]**2+q[2]**2), -1, 1))))


def on_contact_wants(a, b):
    return "blank" in (a, b) and any(n.startswith(("robot:", "tool:")) for n in (a, b))


def on_contact(env, a, b, points):
    # The platform groups both printed fingers under one tool name. Split at the jaw
    # midplane before taking either vector norm, so opposed pushes cannot cancel.
    parts = getattr(env, "_jaw_impulses", None)
    if parts is None:
        parts = env._jaw_impulses = np.zeros((2, 3))
    p, q = env.hand_pose()
    w, x, y, z = q
    jaw_axis = np.array([2*(x*y-w*z), 1-2*(x*x+z*z), 2*(y*z+w*x)])
    for pos, impulse in points:
        side = int((np.asarray(pos)-p) @ jaw_axis > 0)
        parts[side] += impulse


def console_state(env, st, slide, press, s, seat):
    spec = env.spec
    t = float(env.world.current_time)
    contacts = {k: env._contact_row(v).get("N", 0.) for k, v in env.contact_tick.items()}
    def tool_load(part):
        return sum(v for k,v in contacts.items() if part in k.split("|") and ("robot:" in k or "tool:" in k))
    jaws = getattr(env, "_jaw_impulses", np.zeros((2, 3)))
    squeeze = float(np.linalg.norm(jaws, axis=1).sum()*30)
    jaws.fill(0)
    blank = env.part_state("blank")
    bp = np.array(blank["pos"])
    r = spec["rack"]
    rack_wells = [np.array(r["center_xy"])+_rot(r["yaw_deg"], (k-1.5)*RACK_PITCH, 0) for k in range(4) if k != r["well"]]
    parked = (bool(st.get("blank_free")) and min(np.linalg.norm(bp[:2]-xy) for xy in rack_wells) <= .002
              and abs(bp[2]-BT-RACK_FLOOR) <= .001 and tilt(blank["quat_wxyz"]) < 4 and tool_load("blank") <= .25)
    p = np.array(s["pos"])
    aligned = np.linalg.norm(p[:2]-spec["holder"]["center_xy"]) <= .002
    seated = bool(aligned and -.5 <= seat <= 1 and tilt(s["quat_wxyz"]) < 3 and beam_error_deg(spec,s["quat_wxyz"]) <= 10)
    collar = np.array(env.part_state("collar")["pos"])
    stopper = env.part_state("stopper")
    core = np.array(stopper["pos"])
    straight = tilt(stopper["quat_wxyz"]) <= 4
    mouth = p+[0, 0, CUV_H]
    at_mouth = bool(np.linalg.norm(collar[:2]-mouth[:2]) <= .0015 and abs(collar[2]-mouth[2]) <= .001)
    load = sum(contacts.get(k, 0.) for k in ("collar|cuvette", "cuvette|stopper"))
    tip_pairs = {pair: n for pair, n in contacts.items() if "vent" in pair.split("|")}
    vent_load = max(tip_pairs.values(), default=0.)
    histories = st.setdefault("vent_pairs", {})
    sustained_tip = 0.
    for pair in histories.keys() | tip_pairs.keys():
        histories.setdefault(pair, [0., 0.])
        if sustained(histories, pair, tip_pairs.get(pair, 0.), VENT_LIMIT_N):
            sustained_tip = max(sustained_tip, sorted(histories[pair])[1])
    if not st.get("vent_chipped") and sustained_tip > VENT_LIMIT_N:
        st["vent_chipped"] = True
        fracture_vent(env)
        env.event("vent_chipped", load_N=round(sustained_tip, 3), label="The fused rim vent chips")
    # The vent must pass through the notch, regardless of how the sample faces the beam.
    cap_x = _axis_x(stopper["quat_wxyz"])
    cell_x = _axis_x(s["quat_wxyz"])
    clocking = math.degrees(math.atan2(cap_x[1],cap_x[0])-math.atan2(cell_x[1],cell_x[0]))-90*spec["vent_corner"]
    clock_error = abs((clocking+180)%360-180)
    registered = clock_error <= 8. or st.get("vent_chipped", False)
    if registered and seated and at_mouth and straight and not st.get("clicked") and load >= spec["stopper_N"]:
        UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(M+"/StopperSeal"), "transZ").GetTargetPositionAttr().Set(.0028)
        st["clicked"] = True
        env.event("stopper_click", label="The stopper clicks home")
    home = bool(registered and st.get("clicked") and at_mouth and straight and collar[2]-core[2] >= .002)
    wheel = env.part_state("wheel")
    ax = _axis_x(wheel["quat_wxyz"])
    raw = math.degrees(math.atan2(ax[1], ax[0]))-spec["spectrometer"]["yaw_deg"]
    prior = st.get("wheel_angle", 0.)
    angle = prior+(raw-prior+180)%360-180
    st["wheel_angle"] = angle
    index = int(math.floor(angle/30+.5))
    old = st.get("index", 0)
    if index != old:
        target = UsdPhysics.DriveAPI(env.stage.GetPrimAtPath(M+"/WheelDetent"), "angular")
        # A revolute spring's target is in degrees; wrap to its principal branch.
        target.GetTargetPositionAttr().Set(float((index*30+180)%360-180))
        base = ROOT+"/Spectrometer/Panel/Hood/Index"
        UsdGeom.Imageable(env.stage.GetPrimAtPath(base+str(old%12))).MakeInvisible()
        UsdGeom.Imageable(env.stage.GetPrimAtPath(base+str(index%12))).MakeVisible()
        st["index"] = index
        env.event("filter_detent", position=index%12, label="The filter clicks into the next detent")
    correct = index%12 == spec["wheel"]["target"] and abs(angle-index*30) <= 3.
    last = st.get("previous_slide", 0.)
    proven = st.get("driven_slide", 0.)
    same_tool = any(k.startswith("latch|tool:") and v > 0 and
                    contacts.get("lid|" + k.split("|")[1], 0.) > 0 for k,v in contacts.items())
    if press >= .002 and same_tool and abs(last-proven) <= .002:
        proven = slide
    if slide <= .002 and last > .002:
        # Returning to the closed stop resets a missed engagement for another attempt.
        st["closed_with_key"] = proven <= .002
        proven = 0.
    st["previous_slide"], st["driven_slide"] = slide, proven
    opened = slide >= TRAVEL-.002 and proven >= TRAVEL-.002
    latched = slide <= .002 and press <= .001 and st.get("closed_with_key", True)
    button = tool_load("button")
    switch = spec["button"]
    rest = point(spec, *BUTTON)[2] - switch["depth"] - .010*9.81/switch["stiffness"]
    travel = rest - env.part_state("button")["pos"][2]
    make = switch["force"]/switch["stiffness"]
    overtravel = max(0., (travel-make)*1000.) if button > .25 else 0.
    if not st.get("switch_creased") and sustained(st, "overtravel", overtravel, SWITCH_OVERTRAVEL_MM):
        st["switch_creased"] = True
        env.event("switch_creased", overtravel_mm=round(sorted(st["overtravel"])[1], 4),
                  label="The start switch diaphragm is permanently creased")
    contact = button >= switch["force"] and travel >= make
    if contact != st.get("contact", False):
        light = UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT+"/Spectrometer/Panel/ContactLamp"))
        (light.MakeVisible if contact else light.MakeInvisible)()
    st["contact"] = contact
    stage = st.get("stage", 0)
    # A responding instrument records assembly progress even if inspection later rejects a part.
    conditions = (opened, opened and parked, opened and parked and seated, opened and parked and seated and home,
                  opened and parked and seated and home and correct, latched and parked and seated and home and correct)
    if stage < len(conditions) and conditions[stage]:
        stage += 1
        st["stage"] = stage
    if stage == 6 and latched and parked and seated and home and correct and contact:
        st.setdefault("since", t)
        if t-st["since"] >= 2.0:
            st["started"] = True
            st["stage"] = 7
            UsdGeom.Imageable(env.stage.GetPrimAtPath(LAMP)).MakeVisible()
            env.event("measurement_started", label="Measurement starts; green lamp on")
    else:
        st.pop("since", None)
    return dict(switch_creased=bool(st.get("switch_creased")), switch_closed=bool(contact), vent_load_N=vent_load, vent_chipped=bool(st.get("vent_chipped")),
                vent_clock_error_deg=clock_error, button_overtravel_mm=overtravel, stage=st.get("stage", 0), blank_in_rack=bool(parked), blank_jaws_N=round(squeeze, 4),
                sample_ok=seated, stopper_home=home, seal_load_N=load, filter_set=bool(correct),
                lid_latched=bool(latched), button_load_N=button, measurement_started=bool(st.get("started")))


def extra_state(env):
    """30 Hz: the cuvette's underside above the holder's floor (cuvette_above_floor_mm); the first time it is down to
    1 mm there and inside the well, the event cuvette_seated."""
    st = getattr(env, "_cv", None)
    if st is None:
        st = env._cv = {"seated": False}
    bp = env.part_state("blank")["pos"]
    blank = env.spec["blank"]
    extension = bp[2] - blank["bottom_z"]
    if not st.get("blank_free") and extension * 3200 >= blank["pull_N"]:
        UsdPhysics.Joint(env.stage.GetPrimAtPath(M + "/BlankLeaf")).GetJointEnabledAttr().Set(False)
        st["blank_free"] = True
        env.event("blank_free", extension_mm=round(extension*1000, 2), label="The blank clears the leaf spring")
    slide, press = cover_state(env)
    s = env.part_state("cuvette"); p = np.asarray(s["pos"], float); hc = np.array(env.spec["holder"]["center_xy"])
    seat = _seat_mm(env); inside = float(np.hypot(*(p[:2] - hc))) < 0.003
    if not st["seated"] and inside and seat < 1.0:
        st["seated"] = True
        env.event("cuvette_seated", above_floor_mm=round(seat, 2), beam_error_deg=round(beam_error_deg(env.spec, s["quat_wxyz"]), 1),
                  label="the cuvette is down on the holder's floor")
    return {**console_state(env, st, slide, press, s, seat), "blank_free": bool(st.get("blank_free")), "cover_travel": slide, "latch_press": press, "cuvette_above_floor_mm": round(seat, 2), "cuvette_seated": bool(st["seated"])}


def hud(env):
    try:
        s = env.part_state("cuvette")
        stage = getattr(env, "_cv", {}).get("stage", 0)
        return f"Measurement sequence {stage}/7 · clear faces {beam_error_deg(env.spec, s['quat_wxyz']):.0f}° off the beam"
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
    b = env.part_state("blank")
    # The leaf supports the blank above the hidden floor. Its observed pose cannot reveal the floor depth.
    objs["blank"] = {"pos": b["pos"], "quat_wxyz": b["quat_wxyz"], "outer_m": [CUV, CUV, CUV_H],
                     "inner_m": [.010, .010], "return_gap_m": .0078, "return_depth_m": .003}
    fx["rack"]["wells_xy"] = [(np.array(r["center_xy"]) + _rot(r["yaw_deg"], (k-1.5)*RACK_PITCH, 0)).tolist() for k in range(4)]
    slide, press = cover_state(env)
    fx["chamber"] = {"socket_xyz": point(sp, LID_X, slide, .025).tolist(), "pedal_xyz": point(sp, PEDAL_X, slide, LATCH_Z-press).tolist(),
                     "travel_m": TRAVEL, "opening_m": slide, "press_m": press, "socket_width_m": [.008, .009], "pedal_slot_m": .008}
    for part in ("stopper", "collar"):
        state = env.part_state(part)
        objs[part] = {"pos": state["pos"], "quat_wxyz": state["quat_wxyz"]}
    objs["stopper"].update(post_width_m=.004, shoulder_z_m=.0052, post_top_z_m=.0111,
                           note="Heights relative to the stopper origin; the collar rests on the sample rim.")
    cv = getattr(env, "_cv", {})
    fx["filter"] = {"center_xyz": point(sp, *WHEEL).tolist(), "dimple_radius_m": RADIUS,
                    "dimple_top_z": point(sp, *WHEEL)[2]+.003, "scale_deg": cv.get("wheel_angle", 0.)%360,
                    "readout": cv.get("index", 0)%12, "method_card": sp["wheel"]["target"],
                    "note": "Twelve dimples; at zero the two visible ones are at +/-15 degrees to the instrument x axis."}
    fx["start"] = {"hole_xyz": point(sp, *BUTTON).tolist(), "opening_m": .004,
                   "amber": bool(cv.get("contact")), "green": bool(cv.get("started"))}
    objs["stopper"]["relief"] = "through-notch at local +x,+y collar corner; position is the body frame origin"
    fx["holder"]["stopper_clicked"] = bool(cv.get("clicked"))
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
                                  "(once per design, 60 s charged to the episode clock, at most 4 prints per episode) and mounts it",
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
