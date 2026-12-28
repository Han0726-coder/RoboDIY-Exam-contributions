from __future__ import annotations
import json, math
from pathlib import Path
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, UsdLux

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

TASK_ID = "uncap-the-sample-tube"
TITLE = "Prepare the filter tube with two arms"
GOAL = "Uncap the sample tube, peel its seal, install the keyed filter and tighten the replacement cap, then seat the tube in the rotor."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · cap thread = declared joint (friction torque); at 1.5 turns the declared coupling lets go of the cap"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 5 prints for both arms). Hidden: the cap's thread hand (left/right) and friction torque."
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
BENCH_Z = 0.80
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.42, -0.62, 1.42), (0.36, 0.0, 0.92), 26.0)
PIP_OFF = (0.17, -0.12, 0.10)
PIP_FOCAL = 36.0
ART = ROOT + "/Mech/TubeArt"
PARTS = {"tube": ROOT + "/SampleTube", "cap": ROOT + "/Cap", "foil": ROOT + "/Foil",
         "insert": ROOT + "/Filter", "newcap": ROOT + "/Closure"}
SEALABLE = {"tube": False, "cap": True, "foil": False, "insert": False, "newcap": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CAP_LINK = ART + "/CapLink"
COUPLE = ROOT + "/Mech/CapCouple"
LIFT_Z = 0.0002                                    # the cap rides 0.2 mm above the shoulder while coupled
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True
IK_SMOOTH = True

TUBE_R, NECK_R, NECK_H = 0.0145, 0.0110, 0.006     # tube body radius, neck boss radius / height (inside the cap skirt)
CAP_R, CAP_H, SKIRT_RIN = 0.0155, 0.016, 0.0120     # cap radius, height, skirt inner radius (1 mm play on the neck: 0.3 mm interlocked the polygons under preload)
PITCH, N_TUBES = 0.032, 5                           # rack pitch (Ø29 bodies: 3 mm gaps), tubes in the row
HOLE_R = 0.0150                                     # rack hole radius (0.5 mm radial play)
TUBE_BOT = BENCH_Z + 0.008                          # tube bottom (rack floor)
SHOULDER = TUBE_BOT + 0.100                         # top of the tube body = bottom of the cap
GUIDE_Z0, GUIDE_Z1 = BENCH_Z + 0.050, BENCH_Z + 0.056   # rack guide plate (holes)
RELEASE_DEG = 540.0
RACK_FRICTION_NM = 0.02
I_TUBE, I_CAP = 2e-5, 2e-5


def make_spec(seed, variant=None):
    """The scene of a seed. Varies: the rack's place, which hole holds the capped tube, the tube's start yaw, the tray's
    place; hidden: the cap's friction torque and its thread hand."""
    rng = np.random.default_rng(14000 + int(seed))
    j = lambda s: float(rng.uniform(-s, s))
    rx, ry = 0.48 + j(0.010), 0.0 + j(0.010)
    k = int(rng.integers(1, 4))
    holes = [[rx, ry + (i - (N_TUBES - 1) / 2) * PITCH] for i in range(N_TUBES)]
    start_yaw = j(40.0)
    torque = float(rng.uniform(0.12, 0.22))
    tray_xy = [0.40 + j(0.01), -0.17 + j(0.01)]
    hand = "left" if rng.random() < 0.5 else "right"
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, -0.32, BENCH_Z + 0.012], "clear_top_z": SHOULDER + CAP_H + 0.05,
        "arms": {"right": {"base": [0.0, -0.32, BENCH_Z + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BENCH_Z + 0.012], "station_key": "station_left"}},
        "rack": {"center_xy": [rx, ry], "row_axis": "y", "pitch": PITCH, "holes_xy": holes, "target_index": k, "hole_r": HOLE_R,
                 "guide_z": [GUIDE_Z0, GUIDE_Z1], "floor_z": TUBE_BOT},
        "tube": {"r": TUBE_R, "bottom_z": TUBE_BOT, "shoulder_z": SHOULDER, "neck_r": NECK_R, "neck_h": NECK_H, "mass": 0.045, "mu": 1.8,
                 "start_yaw_deg": start_yaw},
        "cap": {"r": CAP_R, "h": CAP_H, "skirt_r_in": SKIRT_RIN, "mass": 0.05, "mu": 1.0,
                "friction_torque_Nm": torque, "release_deg": RELEASE_DEG, "thread_hand": hand},
        "tray": {"center_xy": tray_xy, "inner": [0.075, 0.075], "wall_h": 0.018, "floor_z": BENCH_Z + 0.004},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.friction_torque_Nm", "cap.thread_hand"],
    }
    spec["prep"] = {"bin_xy": [0.54 + j(.008), -.22 + j(.008)],
                    "stand_xy": [.41 + j(.008), -.30 + j(.008)],
                    "cap_xy": [.52 + j(.008), -.33 + j(.008)],
                    "rotor_xyz": [.40 + j(.008), -.46 + j(.008), BENCH_Z + .013],
                    "insert_yaw": j(55), "cap_yaw": j(35),
                    "peel_N": float(rng.uniform(3, 6)), "click_N": float(rng.uniform(8, 14))}
    spec["hidden"] += ["prep.peel_N", "prep.click_N"]
    return spec


def hand_sign(spec):
    """+1: right-hand thread (loosens counter-clockwise from above = + relative angle), -1: left-hand."""
    return -1.0 if spec["cap"].get("thread_hand") == "left" else 1.0


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-1.10, 1.10], "z": [BENCH_Z, BENCH_Z + 0.70]}


def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _prism_hull(A, path, poly_xy, z0, z1, mat=None, pm=None, offset=.0004, invisible=False):
    pts = [[x, y, z] for x, y in poly_xy for z in (z0, z1)]
    h = A.hull(path, pts, mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    if invisible:
        UsdGeom.Imageable(h).MakeInvisible()
    return h


def _ring_local(A, path, r_in, r_out, z0, z1, pm, n=24, offset=.0003):
    """Ring of n convex sectors in the parent body's frame (inner faces tangent to r_in), invisible colliders."""
    half = math.pi / n; out = []
    for k in range(n):
        a = 2 * math.pi * k / n; pts = []
        for da in (-half, half):
            c, s = math.cos(a + da), math.sin(a + da)
            for rr in (r_in / math.cos(half), r_out / math.cos(half)):
                for z in (z0, z1):
                    pts.append([rr * c, rr * s, z])
        h = A.hull(f"{path}/Seg{k:02d}", pts, None); A.make_collider(h, pm, offset); UsdGeom.Imageable(h).MakeInvisible(); out.append(h)
    return out


# ------------------------------------------------------------------------------------------------ backdrop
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
    A.box(P + "/Centrifuge/Body", (-0.18, -0.62, BENCH_Z + 0.11), (0.30, 0.34, 0.22), grey, .02)
    A.prism(P + "/Centrifuge/Lid", (-0.18, -0.62, BENCH_Z + 0.225), 0.13, 0.012, A.mat("CentrifugeLid", (.25, .45, .70), .3), 32)
    A.box(P + "/Pipettes/Base", (-0.16, 0.66, BENCH_Z + 0.01), (0.16, 0.10, 0.02), A.mat("PipStand", (.15, .15, .17), .5), .004)
    for i in range(3):
        A.prism(P + f"/Pipettes/P{i}", (-0.20 + 0.04 * i, 0.66, BENCH_Z + 0.16), 0.008, 0.26, A.mat("PipetteBody", (.88, .88, .86), .4), 12)
    lamp = A.mat("LabLamp", (.95, .95, .95), .3, 0, emissive=(9.0, 9.2, 9.6))
    for x in (-0.2, 1.0):
        A.box(P + f"/Lamp{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.0), (1.2, 0.20, 0.04), lamp, .002)
    for name, asset, xy, yaw in [("Stool", "stool_a01", (1.25, -0.95), 30.0), ("Bin", "trashcan_a02", (1.35, 1.05), 0.0)]:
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
    top = A.mat("EpoxyBenchGrey", (.20, .22, .24), .35, .05)
    frame = A.mat("BenchFrameWhite", (.86, .87, .86), .45, .2)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), top, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    A.box(ROOT + "/Bench/Cabinets", ((x0 + x1) / 2, 0, (BENCH_Z - 0.04) / 2 + 0.06), (x1 - x0 - 0.04, y1 - y0 - 0.04, BENCH_Z - 0.16), frame, .006)
    A.box(ROOT + "/Bench/Plinth", ((x0 + x1) / 2, 0, 0.04), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.08), A.mat("PlinthDark", (.10, .10, .11), .6), .003)
    for i, yy in enumerate((-0.52, -0.17, 0.17, 0.52)):
        A.box(ROOT + f"/Bench/Drawer{i}", (x1 - 0.018, yy, BENCH_Z - 0.16), (0.006, 0.30, 0.16), A.mat("DrawerFront", (.80, .82, .84), .4), .003)
    for nm, (bx, by) in (("R", (0.0, -0.32)), ("L", (0.0, 0.32))):
        A.box(ROOT + f"/Bench/Riser{nm}", (bx, by, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]}, floor_z=0.0, base_color=(.78, .80, .82), stripe=(.95, .55, .10), cabinet=True)
    finally:
        S.ROOT = saved_root
    info["rack"] = add_rack(A, spec)
    info["tray"] = add_tray(A, spec)
    add_prep(A, spec)
    return info


def post_build(H, spec):
    """The left arm (/World/Franka2) with its own tool library and station (robodiy_sim.bimanual)."""
    from robodiy_sim import bimanual as BIM
    return BIM.add_second_arm(H, spec, None)


# ------------------------------------------------------------------------------------------------ rack, tubes, cap
def add_rack(A, spec):
    r = spec["rack"]; holes = r["holes_xy"]; k = r["target_index"]; rx, ry = r["center_xy"]
    blue = A.mat("RackBlue", (.12, .38, .72), .5, .05); pm = A.pmat("rack_pp", .3, .25)
    L = PITCH * N_TUBES + 0.016; W = 0.044
    # floor plate, 1 mm below the tube bottoms (the target tube is an articulation link: a floor exactly at its bottom
    # fought the joint, and the resulting contact friction stopped it from spinning - measured)
    A.box(ROOT + "/Rack/Floor", (rx, ry, BENCH_Z + 0.0035), (W, L, 0.007), blue, .002)
    A.collider_box(ROOT + "/Rack/FloorCol", (rx, ry, BENCH_Z + 0.0035), (W, L, 0.007), pm)
    # end walls
    for s in (-1, 1):
        A.box(ROOT + f"/Rack/End{'P' if s > 0 else 'M'}", (rx, ry + s * (L / 2 - 0.004), (BENCH_Z + GUIDE_Z1) / 2), (W, 0.008, GUIDE_Z1 - BENCH_Z), blue, .002)
        A.collider_box(ROOT + f"/Rack/End{'P' if s > 0 else 'M'}Col", (rx, ry + s * (L / 2 - 0.004), (BENCH_Z + GUIDE_Z1) / 2), (W, 0.008, GUIDE_Z1 - BENCH_Z), pm)
    # guide plate: rings around every hole (collider only at the target hole; the others are filled by static tubes)
    for i, (hx, hy) in enumerate(holes):
        if i == k:
            S.ring_colliders(A, ROOT + f"/Rack/Hole{i}", (hx, hy), HOLE_R, HOLE_R + 0.0035, GUIDE_Z0, GUIDE_Z1, pm, n=32, visual_mat=blue)
        else:
            for kk, h in enumerate(S.ring_colliders(A, ROOT + f"/Rack/Hole{i}", (hx, hy), HOLE_R, HOLE_R + 0.0035, GUIDE_Z0, GUIDE_Z1, pm, n=24, visual_mat=blue)):
                UsdPhysics.CollisionAPI(h).GetCollisionEnabledAttr().Set(False)
    for s in (-1, 1):       # front / back rails of the guide plate
        A.box(ROOT + f"/Rack/Rail{'P' if s > 0 else 'M'}", (rx + s * (W / 2 - 0.0028), ry, (GUIDE_Z0 + GUIDE_Z1) / 2), (0.0056, L, GUIDE_Z1 - GUIDE_Z0), blue, .001)
    # tubes: the neighbours are static open tubes; the target is a dynamic body with the cap
    pp = A.mat("TubePPFrosted", (.86, .88, .88), .4); liquid = A.mat("SampleLiquid", (.70, .45, .15), .2, opacity=0.8)
    label = A.mat("TubeLabelWhite", (.95, .95, .93), .7); dark = A.mat("TubeInsideDark", (.30, .32, .33), .6)
    pmt = A.pmat("tube_pp", 1.8, 1.65,"max")
    for i, (hx, hy) in enumerate(holes):
        if i == k:
            continue
        P = ROOT + f"/Rack/Open{i}"
        _prism_hull(A, P + "/Body", [(hx + x, hy + y) for x, y in _poly(TUBE_R, 32)], TUBE_BOT, SHOULDER, pp, pmt)
        _prism_hull(A, P + "/Neck", [(hx + x, hy + y) for x, y in _poly(NECK_R, 24)], SHOULDER, SHOULDER + NECK_H, pp, pmt)
        A.prism(P + "/Opening", (hx, hy, SHOULDER + NECK_H + 0.0002), NECK_R - 0.0012, 0.0004, dark, 24)
        A.box(P + "/Label", (hx - TUBE_R - 0.0002, hy, TUBE_BOT + 0.075), (0.0004, 0.018, 0.026), label, .0001)
    add_target(A, spec)
    return {"rack": ROOT + "/Rack", "target_index": k}


def add_target(A, spec):
    r = spec["rack"]; hx, hy = r["holes_xy"][r["target_index"]]; t = spec["tube"]; c = spec["cap"]
    pp = A.mat("TubePPFrosted", (.86, .88, .88), .4); liquid = A.mat("SampleLiquid", (.70, .45, .15), .2, opacity=0.8)
    label = A.mat("TubeLabelWhite", (.95, .95, .93), .7)
    pmt = A.pmat("tube_pp",1.8,1.65,"max")
    st = A.stage
    H = SHOULDER - TUBE_BOT
    # ---- fixed-base articulation: base (world-fixed, below the hole) -> TubeSpin -> tube
    art = UsdGeom.Xform.Define(st, ART)
    UsdPhysics.ArticulationRootAPI.Apply(art.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(art.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(32); pa.CreateSolverVelocityIterationCountAttr(4)
    base_pos = (hx, hy, TUBE_BOT - 0.006)
    base = A.xform(ART + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, ART + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([ART + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    # tube link (frame origin at the bottom centre)
    tp = S._rigid(A, PARTS["tube"], (hx, hy, TUBE_BOT), t["start_yaw_deg"], t["mass"])
    UsdPhysics.MassAPI(tp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_TUBE, I_TUBE, I_TUBE))
    _prism_hull(A, PARTS["tube"] + "/Col/Body", _poly(TUBE_R, 32), 0.0, H - .024, None, pmt, .0003, invisible=True)
    _ring_local(A, PARTS["tube"] + "/Col/Bore", .0082, TUBE_R, H-.024, H, pmt)
    _ring_local(A, PARTS["tube"] + "/Col/Lip", .0082, NECK_R, H, H + NECK_H, pmt)
    # Keyed shoulder in the bore. Leave a single opening towards local +x.
    for k in range(1, 24):
        angle = k * 15
        lo, hi = max(15, angle-7.5), min(345, angle+7.5)
        pts = [(r*math.cos(math.radians(a)), r*math.sin(math.radians(a)))
               for r, a in ((.0054,lo),(.0084,lo),(.0084,hi),(.0054,hi))]
        _prism_hull(A, PARTS["tube"] + f"/Keyway/S{k}", pts, H+.002, H+NECK_H, pp,pmt,.0001)
    A.prism(PARTS["tube"] + "/Vis/Body", (0, 0, (H-.024)/2), TUBE_R, H-.024, pp, 40)
    for sub in ("Bore","Lip"):
        for prim in A.stage.GetPrimAtPath(PARTS["tube"]+"/Col/"+sub).GetChildren():
            UsdGeom.Imageable(prim).MakeVisible()
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(pp)
    # The spindle remains articulated. Its detachable sleeve carries the real tube.
    spin = ART + "/Spindle"
    spindle = S._rigid(A, spin, (hx, hy, TUBE_BOT), t["start_yaw_deg"], .025)
    UsdPhysics.MassAPI(spindle).CreateDiagonalInertiaAttr(Gf.Vec3f(I_TUBE,I_TUBE,I_TUBE))
    fixed(A, "RackSleeve", spin, "tube", (0,0,0), True)
    A.box(PARTS["tube"] + "/Vis/Label", (-TUBE_R - 0.0002, 0, 0.07), (0.0004, 0.018, 0.030), label, .0001)
    A.box(PARTS["tube"] + "/Vis/Stripe", (-TUBE_R - 0.0004, 0, 0.082), (0.0004, 0.012, 0.004), A.mat("LabelStripeRed", (.75, .10, .08), .6), .0001)
    js = UsdPhysics.RevoluteJoint.Define(st, ART + "/TubeSpin")
    js.CreateBody0Rel().SetTargets([ART + "/Base"]); js.CreateBody1Rel().SetTargets([spin])
    js.CreateAxisAttr("Z"); js.CreateCollisionEnabledAttr(False)
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(t["start_yaw_deg"])).GetQuat()
    js.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, 0.006)); js.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    js.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); js.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    ds = UsdPhysics.DriveAPI.Apply(js.GetPrim(), "angular")
    ds.CreateTypeAttr("force"); ds.CreateStiffnessAttr(0.0); ds.CreateDampingAttr(20.0); ds.CreateTargetVelocityAttr(0.0)
    ds.CreateMaxForceAttr(RACK_FRICTION_NM)
    PhysxSchema.PhysxJointAPI.Apply(js.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    # cap link (the cap while it is screwed on): thread friction joint to the tube
    pmc = A.pmat("cap_pp_knurl", c["mu"], c["mu"] - .1)
    _cap_body(A, CAP_LINK, (hx, hy, SHOULDER), t["start_yaw_deg"], dict(c, mass=0.01), pmc, visible=False, colliders=False)
    jt = UsdPhysics.RevoluteJoint.Define(st, ART + "/CapThread")
    jt.CreateBody0Rel().SetTargets([spin]); jt.CreateBody1Rel().SetTargets([CAP_LINK])
    jt.CreateAxisAttr("Z"); jt.CreateCollisionEnabledAttr(False)
    jt.CreateLocalPos0Attr().Set(Gf.Vec3f(0, 0, float(H))); jt.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    jt.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); jt.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    dr = UsdPhysics.DriveAPI.Apply(jt.GetPrim(), "angular")
    dr.CreateTypeAttr("force"); dr.CreateStiffnessAttr(0.0); dr.CreateDampingAttr(20.0); dr.CreateTargetVelocityAttr(0.0)
    dr.CreateMaxForceAttr(float(c["friction_torque_Nm"]))
    PhysxSchema.PhysxJointAPI.Apply(jt.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    # T14-H: seated cap -> one-sided limit at the seat in the tightening direction (as T12-H / T16 screws)
    lo, hi = (-0.3, 7200.0) if c.get("thread_hand", "right") == "right" else (-7200.0, 0.3)
    jt.CreateLowerLimitAttr(float(lo)); jt.CreateUpperLimitAttr(float(hi))
    # the cap (the part): a free rigid body 0.2 mm above the shoulder, held to the thread link by a fixed coupling joint
    # until the thread releases (then the joint is switched off: one declared state change, no pose writes)
    _cap_body(A, PARTS["cap"], (hx, hy, SHOULDER + LIFT_Z), t["start_yaw_deg"], c, pmc, visible=True, colliders=True)
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(PARTS["cap"])).CreateFilteredPairsRel().SetTargets([CAP_LINK])
    UsdGeom.Scope.Define(st, ROOT + "/Mech")
    cj = UsdPhysics.FixedJoint.Define(st, COUPLE)
    cj.CreateBody0Rel().SetTargets([CAP_LINK]); cj.CreateBody1Rel().SetTargets([PARTS["cap"]])
    cj.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(LIFT_Z))); cj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    cj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); cj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    cj.CreateCollisionEnabledAttr(False); cj.CreateExcludeFromArticulationAttr(True); cj.CreateJointEnabledAttr(True)
    return {"tube": PARTS["tube"], "cap": PARTS["cap"], "cap_link": CAP_LINK, "thread": ART + "/CapThread", "coupling": COUPLE}


def _cap_body(A, path, pos, yaw, c, pmc, visible, colliders):
    """Cap geometry (frame origin at its bottom centre): top disc + skirt ring round the neck; knurled visual."""
    cp = S._rigid(A, path, pos, yaw, c["mass"])
    UsdPhysics.MassAPI(cp).CreateDiagonalInertiaAttr(Gf.Vec3f(I_CAP, I_CAP, I_CAP))
    PhysxSchema.PhysxRigidBodyAPI(cp).CreateEnableSpeculativeCCDAttr(True)
    cols = [_prism_hull(A, path + "/Col/Top", _poly(CAP_R, 32), NECK_H + 0.0002, CAP_H, None, pmc, .0003, invisible=True)]
    cols += _ring_local(A, path + "/Col/Skirt", SKIRT_RIN, CAP_R, 0.0, NECK_H + 0.0002, pmc, n=24)
    if not colliders:
        for h in cols:
            UsdPhysics.CollisionAPI(h).GetCollisionEnabledAttr().Set(False)
    orange = A.mat("CapOrange", (.95, .42, .05), .45)
    A.prism(path + "/Vis/Body", (0, 0, CAP_H / 2), CAP_R, CAP_H, orange, 48)
    for kk in range(36):     # knurl ribs (visual)
        a = 2 * math.pi * kk / 36
        A.box(path + f"/Vis/Rib{kk:02d}", (CAP_R * math.cos(a), CAP_R * math.sin(a), CAP_H / 2 - 0.001), (0.0012, 0.0012, CAP_H - 0.004), orange, .0002)
    A.prism(path + "/Vis/TopDisc", (0, 0, CAP_H + 0.0002), CAP_R - 0.002, 0.0004, A.mat("CapTopOrange", (.98, .55, .15), .4), 40)
    if not visible:
        UsdGeom.Imageable(cp).MakeInvisible()     # the body itself: USD ignores it on /Vis, a prim without a type
    return cp


def add_tray(A, spec):
    b = spec["tray"]; bx, by = b["center_xy"]; ix, iy = b["inner"]; h = b["wall_h"]; w = 0.004
    col = A.mat("CapTrayGreen", (.15, .55, .35), .5, .05); pm = A.pmat("tray_pp", .5, .45)
    A.box(ROOT + "/Tray/Floor", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), col, .001)
    A.collider_box(ROOT + "/Tray/FloorCol", (bx, by, BENCH_Z + 0.002), (ix + 2 * w, iy + 2 * w, 0.004), pm)
    for nm, c, sz in (("N", (bx, by + iy / 2 + w / 2), (ix + 2 * w, w)), ("S", (bx, by - iy / 2 - w / 2), (ix + 2 * w, w)),
                      ("E", (bx + ix / 2 + w / 2, by), (w, iy)), ("W", (bx - ix / 2 - w / 2, by), (w, iy))):
        A.box(ROOT + f"/Tray/Wall{nm}", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), col, .001)
        A.collider_box(ROOT + f"/Tray/Wall{nm}Col", (c[0], c[1], BENCH_Z + 0.004 + h / 2), (sz[0], sz[1], h), pm)
    return {"tray": ROOT + "/Tray"}


def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("FillLeft", (0.8, 1.5, 1.6), (0.8, 0.6), 260., 6200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/CapLink" in p: return "cap"
    if "/Rack/" in p: return "rack"
    for node in ("BinCup", "FilterStand", "CapNest", "Rotor"):
        if "/"+node+"/" in p: return node
    if "/Tray/" in p: return "tray"
    if "/Bench/" in p: return "bench"
    return None


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _state(env):
    st = getattr(env, "_t14", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        link = SingleRigidPrim(prim_path=CAP_LINK, name="t14_cap_link"); link.initialize()
        env._t14_link = link
        y0 = _rel_yaw(env)
        st = env._t14 = {"prev": y0, "acc": 0.0, "max": 0.0, "engaged": True, "tube_prev": _yaw(env.part_state("tube")["quat_wxyz"]), "tube_acc": 0.0}
    return st


def _cap_pose(env):
    """Pose of the cap that is physically present: the link while screwed on, the free part afterwards."""
    st = getattr(env, "_t14", None)
    if st is not None and not st["engaged"]:
        s = env.part_state("cap"); return np.asarray(s["pos"], float), np.asarray(s["quat_wxyz"], float)
    link = getattr(env, "_t14_link", None)
    if link is None:
        from isaacsim.core.prims import SingleRigidPrim
        link = SingleRigidPrim(prim_path=CAP_LINK, name="t14_cap_link"); link.initialize(); env._t14_link = link
    p, q = link.get_world_pose(); return np.asarray(p, float), np.asarray(q, float)


def _rel_yaw(env):
    return _yaw(_cap_pose(env)[1]) - _yaw(env.part_state("tube")["quat_wxyz"])


def extra_state(env):
    """30 Hz: cap angle relative to the tube (loosening = +, counter-clockwise from above); tube spin; declared thread
    release at >= 540 deg."""
    st = _state(env); sg = hand_sign(env.spec)
    if st["engaged"]:
        y = _rel_yaw(env)
        st["acc"] += (y - st["prev"] + 180.0) % 360.0 - 180.0; st["prev"] = y
        st["max"] = max(st["max"], sg * st["acc"])          # loosening progress (hand-aware)
        if sg * st["acc"] >= RELEASE_DEG:
            _release(env, st)
            st["engaged"] = False
            env.event("cap_thread_released", cap_turned_deg=round(st["acc"], 1), tube_spin_deg=round(st["tube_acc"], 1),
                      label="declared: cap unscrewed 1.5 turns (thread disengaged)")
    ty = _yaw(env.part_state("tube")["quat_wxyz"])
    st["tube_acc"] += (ty - st["tube_prev"] + 180.0) % 360.0 - 180.0; st["tube_prev"] = ty
    readings = prep_state(env, st)
    return {**readings, "cap_turned_deg": round(st["acc"], 2), "cap_max_deg": round(st["max"], 2), "thread_engaged": bool(st["engaged"]),
            "tube_spin_deg": round(st["tube_acc"], 2)}


def _release(env, st):
    """Free the original cap from its thread spindle."""

    UsdPhysics.Joint(env.stage.GetPrimAtPath(COUPLE)).GetJointEnabledAttr().Set(False)
    p, _ = _cap_pose(env)
    st["release"] = {"t": round(float(env.world.current_time), 4), "cap_pos": np.round(p, 5).tolist()}


def audit_extra(env):
    st = getattr(env, "_t14", None) or {}
    changes = [{"joint":e["joint"], "enabled":e["enabled"], "t":e["t"]}
               for e in env.events if e.get("kind")=="joint_change"]
    if st.get("release"):
        changes.insert(0,{"joint":COUPLE,"enabled":False,**st["release"]})
    return {"declared_joint_changes": changes,
            "note": "The spindle sleeve, adhesive, snap, threads and rack clip change only their declared joints. The parts remain dynamic."}



def hud(env):
    try:
        st = getattr(env, "_t14", None)
        if st is None: return ""
        return (f"Measured: cap turned {st['acc']:+.0f}° vs tube · tube spun {st['tube_acc']:+.0f}° in the rack · "
                f"thread {'engaged' if st['engaged'] else 'released'} · active arm: {getattr(env, 'arm', 'right')}")
    except Exception:
        return ""


def pip_focus(env):
    r = env.spec["rack"]; hx, hy = r["holes_xy"][r["target_index"]]
    return np.array([hx, hy, SHOULDER - 0.01])


def privileged_observation(env):
    sp = env.spec; r = sp["rack"]; o = {"objects": {}, "fixtures": {}}
    for k in PARTS:
        s = env.part_state(k)
        o["objects"][k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()}
    o["objects"]["tube"].update(size_m={"body_diameter": 2 * TUBE_R, "body_length": SHOULDER - TUBE_BOT, "neck_diameter": 2 * NECK_R, "neck_height": NECK_H},
                                note="pos = centre of the tube bottom; local z = tube axis; the cap sits on the neck (its bottom at the body top)")
    o["objects"]["cap"].update(size_m={"diameter": 2 * CAP_R, "height": CAP_H}, note="pos = centre of the cap bottom (= tube shoulder); knurled polypropylene")
    st = getattr(env, "_t14", None)
    o["fixtures"] = {
        "rack": {"row_axis": "world y", "pitch_m": PITCH, "holes_xy": [[round(v, 5) for v in h] for h in r["holes_xy"]], "target_index": r["target_index"],
                 "hole_diameter_m": 2 * HOLE_R, "guide_plate_z": [round(v, 5) for v in r["guide_z"]], "floor_z": r["floor_z"],
                 "note": "single row; the other holes hold open tubes (same body, no cap); 3 mm gaps between neighbouring tube bodies"},
        "target_tube_axis_xy": [round(v, 5) for v in r["holes_xy"][r["target_index"]]], "tube_shoulder_z": round(SHOULDER, 5),
        "cap": {"turned_deg": round((st["acc"] if st else 0.0), 1), "thread": ("engaged" if (st is None or st["engaged"]) else "released"),
                "release_after_deg": RELEASE_DEG, "tube_spin_deg": round((st["tube_acc"] if st else 0.0), 1),
                "note": "turned_deg = cap rotation relative to the tube, counter-clockwise seen from above = positive; the thread lets go after "
                        "540 deg in its loosening direction (counter-clockwise for a right-hand thread, clockwise for a left-hand one; the "
                        "thread hand is not reported); turned the tightening way the cap is at its seat (no rotation relative to the tube)"},
        "cap_tray": {"center_xy": [round(x, 5) for x in sp["tray"]["center_xy"]], "inner_size_m": sp["tray"]["inner"], "floor_z": sp["tray"]["floor_z"], "wall_height_m": sp["tray"]["wall_h"]},
        "bench_top_z": BENCH_Z,
        "arms": {"right": {"base_xyz": sp["arms"]["right"]["base"], "tool_station_center_xy": sp["station"]["center_xy"]},
                 "left": {"base_xyz": sp["arms"]["left"]["base"], "tool_station_center_xy": sp["station_left"]["center_xy"]}},
        "tool_station_top_z": sp["station"]["top_z"]}
    prep = sp["prep"]
    o["fixtures"]["prep"] = {k: prep[k] for k in ("bin_xy", "stand_xy", "cap_xy", "rotor_xyz")}
    o["fixtures"]["prep"].update(rotor_axis=AXIS.tolist(), slot_direction_local=[1,0,0],
            foil_tab_local=[.0078,0,.0045], insert_collar_z=.020, newcap_face_z=.003,
            newcap_notch_axis_local=[1,0,0], newcap_notch_radius=.012, rotor_mark_local=[-1,0,0])
    o["fixtures"]["assembly"] = {k: (st or {}).get(k, False) for k in ("peeled","home","started","crossed","tight","racked")}
    o["fixtures"]["assembly"]["filter_press_N"]=round((st or {}).get("press",0.),2)
    o["fixtures"]["assembly"]["torque_Nm"]=round((st or {}).get("moment",0.),3)
    return o


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers), on BOTH arms",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "fingertip_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector of each arm at episode start; the jaw drive pushes with up to its force limit in either direction"},
        {"id": "printer", "form": "3D printer at each arm's tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 5 prints per episode "
                                  "for both arms together; a design used on both arms is printed twice)",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, vacuum cup option, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a lab cell would have them; they do not follow the
    seed. The wrist cameras on the hands are added by the platform (wrist, wrist_left)."""
    return {
        "overview": MAIN_CAM,
        "rack": ((0.68, -0.16, SHOULDER + 0.12), (0.48, 0.0, SHOULDER - 0.02), 32.0),
        "rack_top": ((0.53, -0.04, SHOULDER + 0.30), (0.48, 0.0, SHOULDER), 34.0),
        "prep": ((.51,-.36,1.22),(.47,-.27,.82),34.),
        "rotor": ((.60,-.59,1.03),(.41,-.46,.85),39.),
        "tray": ((0.58, -0.36, BENCH_Z + 0.20), (0.40, -0.17, BENCH_Z + 0.01), 38.0),
    }



# Seal, snap fit, replacement thread and rack springs.
MECH = ROOT + "/Mech/"
AXIS = np.array([.5, 0, math.sqrt(.75)])
FOIL_Z = SHOULDER + NECK_H + .00015
FILTER_LEN = .020
CAP_BASE = FOIL_Z + .0034
FRICTION_ANCHORS = True


def quat_z(deg):
    half = math.radians(deg) / 2
    return Gf.Quatf(math.cos(half), 0, 0, math.sin(half))


def fixed(A, name, parent, part, offset, enabled, rotation=None):
    j = UsdPhysics.FixedJoint.Define(A.stage, MECH + name)
    if parent:
        j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([PARTS[part]])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float,offset)))
    j.CreateLocalRot0Attr(rotation if rotation is not None else Gf.Quatf(1,0,0,0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0))
    j.CreateLocalRot1Attr(Gf.Quatf(1,0,0,0))
    j.CreateExcludeFromArticulationAttr(True)
    j.CreateCollisionEnabledAttr(False)
    j.CreateJointEnabledAttr(enabled)
    return j


def block(A, path, center, size, mat, pm):
    A.box(path, center, size, mat, .0002)
    A.collider_box(path+"Col", center, size, pm, offset=.00012)


def visible_ring(A, path, rin, rout, z0, z1, mat, pm, sectors=24):
    for h in _ring_local(A, path, rin, rout, z0, z1, pm, sectors, .00012):
        UsdGeom.Imageable(h).MakeVisible()
        UsdShade.MaterialBindingAPI.Apply(h).Bind(mat)


def add_prep(A, spec):
    b = spec["prep"]
    r = spec["rack"]
    hx, hy = r["holes_xy"][r["target_index"]]
    yaw = spec["tube"]["start_yaw_deg"]
    tube = PARTS["tube"]
    foil, ins, cap = (PARTS[k] for k in ("foil","insert","newcap"))
    silver = A.mat("SealSilver", (.72,.78,.83), .32,.7)
    green = A.mat("FilterTeal", (.04,.64,.54), .43)
    gold = A.mat("KeyAmber", (.95,.62,.08), .48)
    plum = A.mat("ClosureViolet", (.54,.19,.69), .42)
    fixture = A.mat("FixtureIvory", (.80,.79,.69), .60)
    pm = A.pmat("fixture",.45,.4)
    grip = A.pmat("filterPP",.85,.72)
    slick = A.pmat("closure",.06,.04, "min")
    S.rigid(A, foil, (hx,hy,FOIL_Z), yaw, .006)
    _prism_hull(A, foil+"/Disc", _poly(.0102,32), 0,.0005,silver,grip,.0001)
    block(A,foil+"/Tab",(.0078,0,.0039),(.0015,.007,.007),silver,grip)
    block(A,foil+"/Hem",(.0078,0,.0071),(.0035,.007,.0014),silver,grip)
    fixed(A,"SealBond",tube,"foil",(0,0,FOIL_Z-TUBE_BOT),True)
    # Trapped beneath the old cap, the folded tab occupies the same space as
    # its simplified solid crown. Their shapes cannot meet until it is off.
    UsdPhysics.FilteredPairsAPI.Apply(A.stage.GetPrimAtPath(foil)).CreateFilteredPairsRel().SetTargets([PARTS["cap"]])
    bx, by = b["bin_xy"]
    block(A,ROOT+"/BinCup/Base",(bx,by,BENCH_Z+.002),(.067,.067,.004),fixture,pm)
    for k in range(4):
        dx,dy = ((1,0),(-1,0),(0,1),(0,-1))[k]
        block(A,ROOT+f"/BinCup/Wall{k}", (bx+.032*dx,by+.032*dy,BENCH_Z+.019),(.003 if dx else .067,.003 if dy else .067,.030),fixture,pm)
    sx,sy = b["stand_xy"]
    A.xform(ROOT+"/FilterStand",(sx,sy,BENCH_Z))
    visible_ring(A,ROOT+"/FilterStand/Wall",.0082,.021,0,.026,fixture,pm)
    fp=S.rigid(A,ins,(sx,sy,BENCH_Z+.026-FILTER_LEN+.0001),b["insert_yaw"],.012)
    UsdPhysics.MassAPI(fp).CreateDiagonalInertiaAttr(Gf.Vec3f(2e-6,2e-6,1e-6))
    visible_ring(A,ins+"/Barrel",.00345,.0047,0,FILTER_LEN,green,grip)
    _prism_hull(A,ins+"/Screen",_poly(.0035,24),0,.001,green,grip,.0001)
    visible_ring(A,ins+"/Collar",.00345,.0097,FILTER_LEN,FILTER_LEN+.003,green,grip)
    block(A,ins+"/Key",(.0057,0,.012),(.0038,.0018,.013),gold,grip)
    block(A,ins+"/Index",(.007,0,.0231),(.004,.0015,.0002),gold,grip)
    fixed(A,"FilterSnap",tube,"insert",(0,0,FOIL_Z-TUBE_BOT-FILTER_LEN),False)
    cx,cy = b["cap_xy"]
    A.xform(ROOT+"/CapNest",(cx,cy,BENCH_Z))
    visible_ring(A,ROOT+"/CapNest/Guard",.0159,.023,0,.006,fixture,pm)
    S.rigid(A,cap,(cx,cy,BENCH_Z+.0001),b["cap_yaw"],.018)
    _prism_hull(A,cap+"/Face",_poly(.015,32),0,.003,plum,slick,.0001)
    # Two radial key slots open onto the central sealing face.
    for k in range(24):
        if k in (0,12):
            continue
        mid=math.radians(k*15)
        poly=[(r*math.cos(mid+d),r*math.sin(mid+d)) for r,d in
              ((.0095,-math.pi/24),(.0149,-math.pi/24),(.0149,math.pi/24),(.0095,math.pi/24))]
        _prism_hull(A,cap+f"/Rim{k}",poly,.003,.006,plum,slick,.0001)
    # Initial thread capture preserves relative yaw. The lower stop is the seat.
    j = UsdPhysics.RevoluteJoint.Define(A.stage,MECH+"NewThread")
    j.CreateBody0Rel().SetTargets([tube]); j.CreateBody1Rel().SetTargets([cap])
    j.CreateAxisAttr("Z"); j.CreateLocalPos0Attr(Gf.Vec3f(0,0,CAP_BASE-TUBE_BOT))
    j.CreateLocalPos1Attr(Gf.Vec3f(0,0,0)); j.CreateLocalRot1Attr(Gf.Quatf(1,0,0,0))
    j.CreateLocalRot0Attr(Gf.Quatf(1,0,0,0))
    j.CreateLowerLimitAttr(-18); j.CreateUpperLimitAttr(20)
    j.CreateExcludeFromArticulationAttr(True); j.CreateJointEnabledAttr(False)
    fixed(A,"ClosureSeat",tube,"newcap",(0,0,CAP_BASE-TUBE_BOT),False)
    p = ROOT+"/Rotor"
    rp = b["rotor_xyz"]
    rotor=A.xform(p,rp)
    UsdGeom.XformCommonAPI(rotor).SetRotate(Gf.Vec3f(0,30,0))
    visible_ring(A,p+"/Guide",.0165,.023,0,.038,fixture,pm)
    _prism_hull(A,p+"/Stop",_poly(.022,32),-.003,0,fixture,pm,.00015)
    block(A,p+"/Index",(-.019,0,.039),(.005,.004,.002),gold,pm)
    fixed(A,"RotorClip",None,"tube",rp,False)


def on_contact_wants(n0, n1):
    return (n0 in PARTS or n1 in PARTS) and any(n.startswith(("robot:", "tool:")) for n in (n0,n1))


def on_contact(env, n0, n1, points, friction=()):
    part = n1 if n0.startswith(("robot:", "tool:")) else n0
    other = n1 if n0 == part else n0
    left = other.startswith(("robot:L.", "tool:L."))
    if part in ("foil","newcap"):
        st = getattr(env,"_t14",None)
        if st and ((part=="foil" and not st.get("peeled") and not st["engaged"])
                   or (part=="newcap" and st.get("started") and not st.get("tight"))):
            measure_face(env,st,part)
    active = left == (env.arm == "left")
    robot = env.robot if active else env.other("robot")
    tool = env.tool if active else env.other("tool")
    jaws = other.startswith("tool:") and (tool=="T00" or env.printed.get(tool,{}).get("mount")=="finger_pair")
    if not jaws:
        return
    hand, q = robot.end_effector.get_world_pose()
    w,x,y,z=q
    axis = np.array([2*(x*y-z*w),1-2*(x*x+z*z),2*(y*z+x*w)])
    acc = getattr(env, "_jaw_impulse", None)
    if acc is None:
        acc = env._jaw_impulse = {}
    for p,v in points:
        key=(part,left,other,jaws and (p-np.asarray(hand)) @ axis > 0)
        acc[key] = acc.get(key,np.zeros(3)) + np.asarray(v)*(1 if n0==part else -1)


def measure_face(env, st, part):
    # Contact hooks may report names in sorted order. Read actor order from
    # PhysX so opposing jaw impulses and the signed friction anchors sum on
    # the same physical body. Do this once per step and only during engagement.
    from pxr import PhysicsSchemaTools
    step=env.world.current_time_step_index
    if st.get(part+"_step")==step:
        return
    st[part+"_step"]=step
    headers,points,anchors=env.sim_if.get_full_contact_report()
    cx,cy=env.spec["rack"]["holes_xy"][env.spec["rack"]["target_index"]]
    for h in headers:
        names=[]
        for handle in (h.collider0,h.collider1):
            name=env._cname.get(handle)
            if name is None:
                name=env.name_of(str(PhysicsSchemaTools.intToSdfPath(handle)))
            names.append(name)
        if part not in names or not any(n.startswith(("tool:","robot:")) for n in names):
            continue
        sign=1 if names[0]==part else -1
        for data,offset,count in ((points,h.contact_data_offset,h.num_contact_data),
                                  (anchors,h.friction_anchors_offset,h.num_friction_anchors_data)):
            if offset < 0 or offset + count > len(data):
                continue
            for i in range(offset,offset+count):
                pos,imp=data[i].position,data[i].impulse
                if part=="foil":
                    if pos[2]>FOIL_Z+.0007:
                        force=st.setdefault("tab_impulse",np.zeros(3))
                        force+=sign*np.array([imp[0],imp[1],imp[2]])
                else:
                    m=(pos[0]-cx)*imp[1]-(pos[1]-cy)*imp[0]
                    st["impulse_m"]=st.get("impulse_m",0.)+sign*m


def angle_diff(a,b):
    return (a-b+180)%360-180


def matrix(q):
    w,x,y,z=q
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def enable(env,name,flag=True):
    UsdPhysics.Joint(env.stage.GetPrimAtPath(MECH+name)).GetJointEnabledAttr().Set(flag)
    env.event("joint_change",joint=MECH+name,enabled=flag)


def show_fracture(env, flag):
    """Leave a visible witness on the failed surface. Collision geometry stays usable."""
    if flag == "tube_cracked":
        part = "tube"
        line = [(-.015, -.008, .080), (-.015, -.002, .074),
                (-.015, -.003, .072), (-.015, .006, .066)]
        width = (0, .001, 0)
    elif flag == "foil_torn":
        part = "foil"
        line = [(.007, -.004, .0006), (.0055, -.0015, .0006),
                (.0065, .001, .0006), (.005, .004, .0006)]
        width = (.0006, 0, 0)
    else:
        part = "insert"
        line = [(-.009, 0, .02315), (-.007, -.0015, .02315),
                (-.0055, -.001, .02315), (-.0038, -.002, .02315)]
        width = (0, .0007, 0)
    pts = [np.asarray(p) + side * np.asarray(width) for p in line for side in (0,1)]
    faces = [[i,i+1,i+3,i+2] for i in range(0,len(pts)-2,2)]
    author = env.H["author"]
    author.mesh(PARTS[part]+"/Fracture",pts,faces,author.mat("FractureDark",(.20,.025,.022),.8),double=True)


def prep_state(env,st):
    b=env.spec["prep"]
    acc=getattr(env,"_jaw_impulse",{})
    env._jaw_impulse={}
    # Native contact names combine both jaws. Accumulate each jaw separately.
    # Flange tools and arm links retain the recorder's whole-body pair force.
    loads={}
    for (part,left,other,side),impulse in acc.items():
        loads[part,left,other,side]=30*float(np.linalg.norm(impulse))
    grouped={(part,other) for part,_,other,_ in loads}
    interface=np.zeros(3)
    for pair,v in env.contact_tick.items():
        first,second=pair.split("|")
        if {first,second}=={"tube","insert"}:
            interface=np.asarray(v["net"])/8*(1 if first=="insert" else -1)
        part,other=(first,second) if first in PARTS else (second,first)
        if part in PARTS and other.startswith(("tool:","robot:")) and (part,other) not in grouped:
            left=other.startswith(("tool:L.","robot:L."))
            loads[part,left,other,None]=float(np.linalg.norm(v["net"]))/8
    hands=[sum(f for (part,left,_,_),f in loads.items() if part=="tube" and left==side) for side in (False,True)]
    squeeze=sum(hands)
    filter_grip=sum(f for (part,_,_,_),f in loads.items() if part=="insert")
    def held_against(p):
        return any(part==p and f>=.4 and hands[int(not left)]>=.4
                   for (part,left,_,_),f in loads.items())
    tube=env.part_state("tube"); tp=np.asarray(tube["pos"]); rot=matrix(tube["quat_wxyz"]); ty=_yaw(tube["quat_wxyz"])
    ins=env.part_state("insert"); cap=env.part_state("newcap")
    ip=rot.T @ (np.asarray(ins["pos"])-tp)
    cp=rot.T @ (np.asarray(cap["pos"])-tp)
    mouth=FOIL_Z-TUBE_BOT
    tab_force=30*st.pop("tab_impulse",np.zeros(3))
    peel=-float(tab_force @ rot[:,0]); lift=float(tab_force @ rot[:,2])
    press=float(interface @ rot[:,2])
    st["press"]=press
    # Three consecutive 30 Hz rows represent 0.1 s. Damage survives recovery.
    raw=[squeeze,max(0,lift) if not st.get("peeled") else 0.,
         max(np.linalg.norm(interface),filter_grip)]
    history=st.setdefault("loads",[]); history.append(raw); del history[:-3]
    med=np.median(history,axis=0) if len(history)==3 else np.zeros(3)
    for k,val,limit in zip(("tube_cracked","foil_torn","filter_cracked"),med,(45,9,40)):
        if val>limit and not st.get(k):
            st[k]=True
            show_fracture(env,k)
            env.event(k,load_N=round(val,2))
    if not st["engaged"] and not st.get("peeled") and held_against("foil"):
        if (peel>=b["peel_N"] and abs(lift)<=max(1,peel)*.58) or st.get("foil_torn"):
            enable(env,"SealBond",False); st["peeled"]=True
    key_error=angle_diff(_yaw(ins["quat_wxyz"]),ty)
    if st.get("peeled") and not st.get("home") and abs(key_error)<=6 and np.linalg.norm(ip[:2])<=.002 and abs(ip[2]+FILTER_LEN-mouth)<=.0015 and press>=b["click_N"]:
        enable(env,"FilterSnap"); st["home"]=True
    tilt=math.degrees(math.acos(np.clip(rot[:,2] @ matrix(cap["quat_wxyz"])[:,2],-1,1)))
    rel=angle_diff(_yaw(cap["quat_wxyz"]),ty)
    near=np.linalg.norm(cp[:2])<=.002 and abs(cp[2]-(CAP_BASE-TUBE_BOT))<=.0018
    if st.get("home") and not st.get("started") and not st.get("tight"):
        j=UsdPhysics.RevoluteJoint(env.stage.GetPrimAtPath(MECH+"NewThread"))
        if st.get("crossed"):
            if not st.get("backed") and angle_diff(rel,st["cross_yaw"])>=10:
                enable(env,"NewThread",False); st["backed"]=True
            if st.get("backed") and cp[2]>CAP_BASE-TUBE_BOT+.004:
                st["crossed"]=False; env.event("thread_clear")
        elif near:
            if tilt>3:
                # Use the tube axis for backing off and preserve the crooked
                # cap orientation in the second body's local joint frame.
                tq=Gf.Quatd(*map(float,tube["quat_wxyz"]))
                cq=Gf.Quatd(*map(float,cap["quat_wxyz"]))
                j.GetLocalRot0Attr().Set(Gf.Quatf(1,0,0,0))
                j.GetLocalRot1Attr().Set(Gf.Quatf(cq.GetInverse()*tq))
                j.GetLocalPos0Attr().Set(Gf.Vec3f(*map(float,cp)))
                j.GetLowerLimitAttr().Set(-.1); j.GetUpperLimitAttr().Set(14.)
                enable(env,"NewThread")
                st.update(crossed=True,cross_yaw=rel,backed=False); env.event("cross_thread")
            else:
                j.GetLocalRot0Attr().Set(quat_z(rel)); j.GetLocalRot1Attr().Set(Gf.Quatf(1,0,0,0))
                j.GetLocalPos0Attr().Set(Gf.Vec3f(0,0,CAP_BASE-TUBE_BOT))
                j.GetLowerLimitAttr().Set(-18.); j.GetUpperLimitAttr().Set(20.)
                enable(env,"NewThread"); st.update(started=True,start_yaw=rel,spin0=st["tube_acc"])
    torque=-st.pop("impulse_m",0.)*30
    st["moment"]=torque
    if st.get("started") and not st.get("tight"):
        at_stop=angle_diff(rel,st["start_yaw"])<=-17.
        if not at_stop:
            st["spin0"]=st["tube_acc"]
        if at_stop and held_against("newcap") and abs(st["tube_acc"]-st["spin0"])<=5 and .40<=torque<=.70:
            st["dwell"]=st.get("dwell",0)+1
        else:
            st["dwell"]=0
        if st["dwell"]>=6:
            j=UsdPhysics.FixedJoint(env.stage.GetPrimAtPath(MECH+"ClosureSeat"))
            j.GetLocalRot0Attr().Set(quat_z(rel))
            enable(env,"ClosureSeat"); enable(env,"NewThread",False); enable(env,"RackSleeve",False)
            st["tight"]=True
    rp=np.asarray(b["rotor_xyz"]); off=tp-rp
    up=np.array([-AXIS[2],0,AXIS[0]])
    if st.get("tight") and not st.get("racked") and np.linalg.norm(off)<.0025 and rot[:,2] @ AXIS>=math.cos(math.radians(3)) and -rot[:,0] @ up>=math.cos(math.radians(10)):
        j=UsdPhysics.FixedJoint(env.stage.GetPrimAtPath(MECH+"RotorClip"))
        j.GetLocalPos0Attr().Set(Gf.Vec3f(*map(float,rp)))
        j.GetLocalRot0Attr().Set(Gf.Quatf(math.cos(math.pi/12),0,math.sin(math.pi/12),0))
        enable(env,"RotorClip"); st["racked"]=True
    return {**{k:bool(st.get(k)) for k in ("peeled","home","started","crossed","tight","racked","tube_cracked","foil_torn","filter_cracked")},
            "max_hand_contact_N":round(max(loads.values(),default=0.),3),
            "counterheld":bool(held_against("newcap")),"seat_spin_deg":round(st["tube_acc"]-st.get("spin0",st["tube_acc"]),3),
            "squeeze_N":round(squeeze,3),"foil_lift_N":round(lift,3),"peel_N":round(peel,3),"press_N":round(press,3),
            "filter_load_N":round(float(raw[2]),3),"key_error_deg":round(key_error,2),"drive_Nm":round(torque,4),
            "thread_deg":round(angle_diff(rel,st.get("start_yaw",rel)),2),"dwell_frames":st.get("dwell",0)}
