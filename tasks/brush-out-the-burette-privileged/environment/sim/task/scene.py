"""Scene module of the RoboDIY Exam task brush-out-the-burette.

Brush the dried residue off the inside of the burette, all the way round.

A biology lab, set for a titration. On the bench in front of the robot a burette is clamped upright on a lab stand over
a titration flask: a thick-walled graduated glass column, 18 mm across and 230 mm long, its open end up 380 mm above the
bench, a closed stopcock and a tip below it. A band of dried brown residue (a permanganate film) sticks to its inner wall
somewhere below the rim. Its bore is narrower than the fingertips. How wide the bore is (12-14 mm) and where the band
lies are not reported (the band shows through the glass).

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a tool can touch
is a real PhysX collider (the bench top, the stand's base and rod, the clamp's jaws, the burette: 24 wall sectors round its
bore, its bottom, the stopcock and the tip); the room around and the flask under the tip are visual only. The residue is a record of where the inner wall has been brushed (a
tool touching it there), judged from the episode.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Mech/): the clamp's grip, a D6 joint world -> tube at the clamp's height
with every axis locked (/World/Cell/Mech/ClampGrip); the tube is a rigid body held by it (its collisions with the clamp's
jaws are filtered).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "brush-out-the-burette"
TITLE = "Brush out the burette"
GOAL = "Brush the dried residue off the inside of the burette, all the way round."
LEVEL = "medium"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 48000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · brushed = a tool touching the burette's inner wall there (bore and band not reported)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Not reported: how wide the bore is and where the residue lies."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.15, -0.78, 1.52), (0.46, 0.04, 1.06), 30.0)
PIP_OFF = (0.10, -0.14, 0.10)
PIP_FOCAL = 50.0
PARTS = {"tube": ROOT + "/Tube"}
SEALABLE = {"tube": False}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CLAMP_J = ROOT + "/Mech/ClampGrip"
CLAMP_Z = 0.120                               # the clamp holds the burette this far above its column's bottom
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

TUBE_R, TUBE_L, TUBE_BOTTOM = 0.009, 0.230, 0.004   # the burette's column: outer radius, length, the closed stopcock's floor
TUBE_MASS = 0.110
TUBE_Z0 = 0.150                               # the column's bottom above the bench (the stopcock and the tip below it)
ROD_L = 0.600                                 # the stand's rod
GRAD_N, GRAD_STEP, GRAD_TOP = 21, 0.010, 0.020   # graduation marks: 0-20 mL, every 10 mm, the first 20 mm below the rim
N_WALL = 24                                   # wall sectors round the bore
SECTORS, ROW_H = 12, 0.005                    # the residue's cells: 12 sectors round (from world +x), rows of about 5 mm
BRUSH_N = 0.2                                 # a touch that counts as brushing (N)


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    tx, ty = 0.46 + j(0.020), 0.05 + j(0.030)
    syaw = j(20.0)                            # the stand's turn (its rod behind the tube)
    bore_r = float(rng.uniform(0.0060, 0.0070))           # hidden: 12-14 mm bore
    top = float(rng.uniform(0.015, 0.030)); h = float(rng.uniform(0.035, 0.050))   # hidden: the band, below the rim
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    rim = BT + TUBE_Z0 + TUBE_L
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": rim + 0.06,
        "tube": {"axis_xy": r5([tx, ty]), "r_out": TUBE_R, "bore_r": round(bore_r, 5), "length": TUBE_L,
                 "bottom_z": round(BT + TUBE_Z0, 5), "rim_z": round(rim, 5), "inner_floor_z": round(BT + TUBE_Z0 + TUBE_BOTTOM, 5)},
        "stand": {"yaw_deg": round(syaw, 3)},
        "residue": {"top_below_rim": round(top, 5), "height": round(h, 5), "sectors": SECTORS, "row_h": ROW_H,
                    "top_z": round(rim - top, 5), "bottom_z": round(rim - top - h, 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["tube.bore_r (how wide the bore is)", "residue (where along the tube the band lies)"],
    }
    return spec


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BT - 0.005, BT + 0.75]}


# ---------------------------------------------------------------------------------------------------------- the room
def add_backdrop(A, spec):
    """Visual-only biology lab: vinyl floor, pale blue walls, wall cabinets, a reagent shelf with bottles, a benchtop
    centrifuge and a pipette stand. No task collision."""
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
    grey = A.mat("CentrifugeGrey", (.78, .80, .82), .4, .2)
    A.box(P + "/Centrifuge/Body", (-0.18, 0.60, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, 0.60, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (0.60, 0.62, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (0.56 + 0.04 * i, 0.62, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    # a wash bottle and a rack of clean tubes beside the stand (visual)
    A.prism(P + "/WashBottle", (0.74, 0.36, BENCH_Z + 0.09), 0.035, 0.18, A.mat("WashBottle", (.92, .92, .88), .3, opacity=0.8), 24)
    A.prism(P + "/WashBottleCap", (0.74, 0.36, BENCH_Z + 0.19), 0.012, 0.02, A.mat("WashCapRed", (.75, .12, .10), .4), 16)
    rk = A.mat("TubeRackWhite", (.92, .92, .90), .45); glass = A.mat("CleanGlass", (.86, .90, .92), .1, opacity=0.45)
    A.box(P + "/CleanRack/Base", (0.30, 0.42, BENCH_Z + 0.004), (0.14, 0.05, 0.008), rk, .002)
    A.box(P + "/CleanRack/Top", (0.30, 0.42, BENCH_Z + 0.064), (0.14, 0.05, 0.006), rk, .002)
    for k in range(5):
        A.prism(P + f"/CleanRack/Tube{k}", (0.25 + 0.025 * k, 0.42, BENCH_Z + 0.068), 0.009, 0.12, glass, 20)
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
def _sector(cx, cy, r_in, r_out, a0, a1, z0, z1):
    """Points of a wall sector round (cx, cy) between angles a0..a1, its inner face a chord tangent to r_in."""
    half = (a1 - a0) / 2; pts = []
    for a in (a0, a1):
        for rr in (r_in / math.cos(half), r_out / math.cos(half)):
            for z in (z0, z1):
                pts.append([cx + rr * math.cos(a), cy + rr * math.sin(a), z])
    return pts


def add_task(A, spec):
    tb = spec["tube"]; tx, ty = tb["axis_xy"]; z0, z1 = tb["bottom_z"], tb["rim_z"]; ri = tb["bore_r"]
    steel = A.mat("StandSteel", (.60, .62, .64), .35, .8); black = A.mat("StandBlack", (.08, .08, .09), .5)
    clamp_cork = A.mat("ClampCork", (.62, .45, .28), .8)
    glass = A.mat("TubeGlass", (.85, .90, .92), .08, opacity=0.40)
    residue = A.mat("Residue", (.42, .26, .10), .8, opacity=0.85)
    pm_glass = A.pmat("glass", .3, .25); pm_steel = A.pmat("stand_steel", .4, .35)
    # ---- the lab stand: a base plate, a rod behind the tube (along the stand's turn) and a clamp holding it
    syaw = spec["stand"]["yaw_deg"]; bx, by = _rot(syaw, 0.10, 0.0)
    rx_, ry_ = tx + bx, ty + by
    P = ROOT + "/Stand"
    A.box(P + "/Base", (tx + _rot(syaw, 0.06, 0.0)[0], ty + _rot(syaw, 0.06, 0.0)[1], BT + 0.006), (0.20, 0.13, 0.012), black, .004)
    A.collider_box(P + "/BaseCol", (tx + _rot(syaw, 0.06, 0.0)[0], ty + _rot(syaw, 0.06, 0.0)[1], BT + 0.006), (0.20, 0.13, 0.012), pm_steel, .001)
    A.prism(P + "/Rod", (rx_, ry_, BT + 0.012 + ROD_L / 2), 0.006, ROD_L, steel, 20)
    A.collider_box(P + "/RodCol", (rx_, ry_, BT + 0.012 + ROD_L / 2), (0.012, 0.012, ROD_L), pm_steel, .001)
    zc = z0 + CLAMP_Z                                # the clamp: a boss on the rod, an arm, two cork-lined jaws
    A.box(P + "/Boss", (rx_, ry_, zc), (0.024, 0.024, 0.030), black, .003)
    ax, ay = _rot(syaw, 0.05, 0.0)
    A.xform(P + "/Clamp", (tx, ty, zc), syaw)
    A.box(P + "/Clamp/Arm", (0.055, 0.0, 0.0), (0.090, 0.010, 0.010), steel, .002)
    for s in (-1, 1):
        A.box(P + f"/Clamp/Jaw{s + 1}", (0.004, s * (TUBE_R + 0.004), 0.0), (0.030, 0.008, 0.022), steel, .002)
        A.box(P + f"/Clamp/Cork{s + 1}", (0.004, s * (TUBE_R + 0.0008), 0.0), (0.024, 0.0016, 0.018), clamp_cork, .0005)
        A.collider_box(P + f"/Clamp/JawCol{s + 1}", (0.004, s * (TUBE_R + 0.004), 0.0), (0.030, 0.008, 0.022), pm_steel, .001)
    # ---- the tube: a rigid body (held by the clamp's declared grip): 24 wall sectors round the bore, a bottom; visual
    #      glass, rim lip, residue band (all in its frame: origin at its bottom's centre)
    T = PARTS["tube"]
    tp = S._rigid(A, T, (float(tx), float(ty), float(z0)), 0.0, TUBE_MASS)
    UsdPhysics.MassAPI(tp).CreateDiagonalInertiaAttr(Gf.Vec3f(5e-4, 5e-4, 8e-6))
    L = z1 - z0
    for k in range(N_WALL):
        a0, a1 = 2 * math.pi * k / N_WALL, 2 * math.pi * (k + 1) / N_WALL
        h = A.hull(f"{T}/Wall{k:02d}", _sector(0.0, 0.0, ri, TUBE_R, a0, a1, TUBE_BOTTOM, L), None)
        A.make_collider(h, pm_glass, 0.0008); UsdGeom.Imageable(h).MakeInvisible()
    h = A.hull(f"{T}/Bottom", [[TUBE_R * math.cos(a), TUBE_R * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 24, endpoint=False) for z in (0.0, TUBE_BOTTOM)], None)
    A.make_collider(h, pm_glass, 0.0008); UsdGeom.Imageable(h).MakeInvisible()
    rs = spec["residue"]; zr0, zr1 = rs["bottom_z"] - z0, rs["top_z"] - z0
    for k in range(48):                              # visual: the glass wall and the residue lining, as rings of sectors
        a0, a1 = 2 * math.pi * k / 48, 2 * math.pi * (k + 1) / 48
        A.hull(f"{T}/Glass{k:02d}", _sector(0.0, 0.0, ri, TUBE_R, a0, a1, 0.0, L), glass)
        A.hull(f"{T}/Residue{k:02d}", _sector(0.0, 0.0, ri - 0.0003, ri + 0.0002, a0, a1, zr0, zr1), residue)
    A.prism(T + "/GlassBottom", (0, 0, TUBE_BOTTOM / 2), TUBE_R, TUBE_BOTTOM, glass, 40)
    # ---- the burette's parts below its column (part of its rigid body): a glass neck, the PTFE stopcock (closed: its
    #      key across the flow) and the tip down into the flask's neck
    ptfe = A.mat("StopcockPTFE", (.93, .93, .90), .5); key_blue = A.mat("StopcockKey", (.12, .30, .62), .45)
    h = A.prism(T + "/Neck", (0, 0, -0.008), 0.0045, 0.016, glass, 24); A.make_collider(h, pm_glass, 0.0008)
    h = A.box(T + "/Stopcock", (0, 0, -0.022), (0.016, 0.022, 0.014), ptfe, .002); A.make_collider(h, pm_glass, 0.0008)
    A.box(T + "/StopcockKey", (0, 0.0, -0.022), (0.036, 0.006, 0.005), key_blue, .0015)
    A.box(T + "/StopcockKeyGrip", (0.018, 0.0, -0.022), (0.006, 0.014, 0.012), key_blue, .0015)
    h = A.prism(T + "/TipUpper", (0, 0, -0.037), 0.0035, 0.016, glass, 20); A.make_collider(h, pm_glass, 0.0008)
    A.prism(T + "/TipLower", (0, 0, -0.054), 0.0022, 0.018, glass, 16)
    # graduation marks on the column (visual): a short arc every 10 mm, a long one every 50 mm, towards the camera (sized to
    #      read on the overview video, not to scale)
    ink = A.mat("GraduationInk", (.06, .07, .12), .6)
    face = math.atan2(MAIN_CAM[0][1] - ty, MAIN_CAM[0][0] - tx)
    for k in range(GRAD_N):
        zg = L - GRAD_TOP - k * GRAD_STEP
        span, nseg, hz = (math.radians(120.0), 8, 0.0026) if k % 5 == 0 else (math.radians(64.0), 4, 0.0018)
        for j in range(nseg):
            a0 = face - span / 2 + span * j / nseg; a1 = a0 + span / nseg
            A.hull(f"{T}/Mark{k:02d}_{j:02d}", _sector(0.0, 0.0, TUBE_R + 0.00002, TUBE_R + 0.00100, a0, a1, zg, zg + hz), ink)
    jaws = [P + f"/Clamp/JawCol{s + 1}" for s in (-1, 1)]
    UsdPhysics.FilteredPairsAPI.Apply(tp).CreateFilteredPairsRel().SetTargets([Sdf.Path(j) for j in jaws])
    # ---- the titration flask under the tip (visual only): a conical flask on the stand's base plate
    fglass = A.mat("FlaskGlass", (.86, .90, .92), .08, opacity=0.35)
    titrant = A.mat("FlaskTitrant", (.93, .45, .62), .15, opacity=0.55)
    fz = BT + 0.012
    ring = lambda r, z: [[tx + r * math.cos(a), ty + r * math.sin(a), z] for a in np.linspace(0, 2 * math.pi, 40, endpoint=False)]
    A.hull(ROOT + "/Flask/Body", ring(0.034, fz) + ring(0.036, fz + 0.004) + ring(0.0115, fz + 0.070), fglass)
    A.hull(ROOT + "/Flask/Titrant", ring(0.031, fz + 0.002) + ring(0.033, fz + 0.005) + ring(0.026, fz + 0.022), titrant)
    A.prism(ROOT + "/Flask/Neck", (tx, ty, fz + 0.087), 0.011, 0.034, fglass, 24)
    A.prism(ROOT + "/Flask/Lip", (tx, ty, fz + 0.106), 0.0128, 0.004, fglass, 24)
    return {"tube": T, "stand": P}


def post_build(H, spec):
    """Declared mechanism: the clamp's grip, a D6 joint world -> tube at the clamp's height with every axis locked."""
    stage = H["stage"]; tb = spec["tube"]; x, y = tb["axis_xy"]
    UsdGeom.Scope.Define(stage, ROOT + "/Mech")
    k = UsdPhysics.Joint.Define(stage, CLAMP_J)
    k.GetBody1Rel().SetTargets([Sdf.Path(PARTS["tube"])])
    kp = k.GetPrim()
    for ax in ("transX", "transY", "transZ", "rotX", "rotY", "rotZ"):       # low > high: the axis is locked
        la = UsdPhysics.LimitAPI.Apply(kp, ax); la.CreateLowAttr(1.0); la.CreateHighAttr(-1.0)
    PhysxSchema.PhysxJointAPI.Apply(kp)
    k.CreateLocalPos0Attr(Gf.Vec3f(float(x), float(y), float(tb["bottom_z"] + CLAMP_Z))); k.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, CLAMP_Z)); k.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    k.CreateCollisionEnabledAttr(False); k.CreateJointEnabledAttr(True)
    return {"clamp_grip": CLAMP_J}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Stand" in p: return "stand"
    if "/Bench/" in p: return "bench"
    return None


def on_contact_wants(n0, n1):
    return "tube" in (n0, n1) and any(n.startswith(("tool:", "robot:")) for n in (n0, n1))


def _state(env):
    st = getattr(env, "_br", None)
    if st is None:
        rs = env.spec["residue"]; nrow = max(1, int(round((rs["top_z"] - rs["bottom_z"]) / ROW_H)))
        st = env._br = {"cells": set(), "n": SECTORS * nrow, "step": None, "sum": 0.0, "low": None, "f": 0.0, "z": None, "shown": 0.0, "tcp": (0.0, 0.0)}
    return st


def _end_step(st):
    """Close a physics step: its force on the inner wall and, if that is a touch, its lowest point, into the 1/30 s."""
    st["f"] = max(st["f"], st["sum"])
    if st["sum"] > BRUSH_N:
        st["z"] = st["low"] if st["z"] is None else min(st["z"], st["low"])
    st["sum"], st["low"] = 0.0, None


def on_contact(env, n0, n1, points, friction=()):
    """The robot's and its tool's touch on the burette's inner wall: the contact points nearer the axis than the middle of the
    glass wall (a touch from outside brushes nothing) and within 45 deg of the working point's direction off the axis (the
    agent chooses the working point: one beside the tool must not book the sectors that the tool does not touch); their sideways force (a shoulder resting on the rim does not
    count). The lowest point may be one that lies on the glass without force: the arm's give tilts a tool by a hair."""
    st = _state(env); k = env.world.current_time_step_index; tb = env.spec["tube"]; ax, ay = tb["axis_xy"]
    if st["step"] != k:
        _end_step(st); st["step"] = k; t = env.tcp(); st["tcp"] = (float(t[0]) - ax, float(t[1]) - ay)
    tx, ty = st["tcp"]
    for (x, y, z), imp in points:
        r = math.hypot(x - ax, y - ay)
        if r < (tb["bore_r"] + TUBE_R) / 2 and (x - ax) * tx + (y - ay) * ty >= math.cos(math.radians(45.0)) * r * math.hypot(tx, ty):
            st["sum"] += math.hypot(imp[0], imp[1]) * 240.0; st["low"] = z if st["low"] is None else min(st["low"], z)


def brush_cell(spec, tcp, zc):
    """The residue cell a touch brushes: its sector from the direction of the tool's working point tcp off the tube's
    axis, its row from the touch's height zc; None outside the band (or with the working point off the bore)."""
    tb = spec["tube"]; rs = spec["residue"]
    dx, dy = tcp[0] - tb["axis_xy"][0], tcp[1] - tb["axis_xy"][1]
    if math.hypot(dx, dy) > tb["bore_r"] + 0.001 or zc is None or not rs["bottom_z"] <= zc <= rs["top_z"]:
        return None
    a = math.atan2(dy, dx) % (2 * math.pi)
    nrow = max(1, int(round((rs["top_z"] - rs["bottom_z"]) / ROW_H)))
    row = min(nrow - 1, int((rs["top_z"] - zc) / ((rs["top_z"] - rs["bottom_z"]) / nrow)))
    return int(a / (2 * math.pi / SECTORS)) % SECTORS, row


def extra_state(env):
    """30 Hz: wall_force_N (the robot's and its tool's force on the burette's inner wall: the worst physics step of this tick),
    wall_touch_z (the lowest point of that touch, m; 0 without one), tcp_in_bore_m (the working point's distance from the
    tube's axis), brushed (latched: how many residue cells have been touched, out of cells)."""
    st = _state(env); _end_step(st); f, zc = st["f"], st["z"]; st["f"], st["z"], st["shown"] = 0.0, None, f
    tcp = np.asarray(env.tcp(), float); tb = env.spec["tube"]
    c = brush_cell(env.spec, tcp, zc)
    if c is not None:
        st["cells"].add(c)
    return {"wall_force_N": round(f, 3), "wall_touch_z": round(zc or 0.0, 5),
            "tcp_in_bore_m": round(float(math.hypot(tcp[0] - tb["axis_xy"][0], tcp[1] - tb["axis_xy"][1])), 5),
            "brushed": len(st["cells"]), "cells": st["n"]}


def hud(env):
    st = _state(env)
    return f"Measured: tool on the inner wall {st['shown']:.1f} N · residue brushed {100.0 * len(st['cells']) / st['n']:.0f} %"


def privileged_observation(env):
    sp = env.spec; tb = sp["tube"]
    fx = {"tube": {"axis_xy": tb["axis_xy"], "outer_r_m": TUBE_R, "length_m": TUBE_L, "bottom_z": tb["bottom_z"], "rim_z": tb["rim_z"],
                   "inner_floor_z": tb["inner_floor_z"],
                   "note": "the burette's column: thick-walled graduated glass, clamped upright, its stopcock closed (inner_floor_z) and its tip below; how wide its bore is (12-14 mm) and where the residue lies inside are not reported"},
          "stand": {"yaw_deg": sp["stand"]["yaw_deg"], "note": "its rod stands 100 mm behind the burette along this turn; the clamp "
                                                               "holds the burette 120 mm above its column's bottom"},
          "worktop_z": BT, "robot_base_xyz": sp["robot_base"],
          "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    st = env.part_state("tube")
    objs = {"tube": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(),
                     "note": "pos = the centre of the burette column's bottom (outside, above the stopcock); its axis is its local z"}}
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
    """The lab's fixed cameras (640 x 480, RGB + depth); they do not follow the seed. The wrist camera on the hand is
    added by the platform."""
    t = BT + TUBE_Z0 + TUBE_L
    return {
        "overview": MAIN_CAM,
        "tube_top": ((0.56, -0.18, t + 0.30), (0.46, 0.05, t), 37.0),      # from above, into the burette's mouth (clear of the arm at its start)
        "tube_side": ((0.46, -0.32, t - 0.05), (0.46, 0.05, t - 0.06), 32.0),   # from the side, through the glass
    }
