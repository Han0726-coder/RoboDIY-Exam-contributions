"""Scene module of the RoboDIY Exam task uncap-the-sample-tube (Isaac Sim 5.1, two arms): unscrew the orange cap of the
sample tube in the rack and put the cap in the cap tray; the tube must stay upright in its rack hole.

Two Franka arms stand side by side at a molecular-biology bench (right arm /World/Franka at y = -0.32, left arm
/World/Franka2 at y = +0.32, both facing +x; robodiy_sim.bimanual), each with its own tool station. In front of them a
single-row rack holds five 50 mL tubes (Ø29 mm bodies, 32 mm pitch: 3 mm gaps). Four are open; one (its hole varies)
carries an orange screw cap (Ø31 x 16 mm). Its tube stands loose in its hole: turned by the cap, it spins with it unless
it is held. A cap tray stands on the right. Hidden: the cap's thread hand (right or left) and its friction torque.

Declared mechanisms (fixed-base articulation /Mech/TubeArt; articulation drives have true torque limits):
  * tube spin: the tube is a link, revolute about its own axis in the rack hole (0.02 N.m rack friction): it cannot
    tilt or lift out (the rack holds it upright), but it spins with the cap unless it is held;
  * cap thread: the cap's turning is governed by an invisible, collision-free link of the same articulation, the
    thread link: revolute joint tube -> thread link with a Coulomb friction torque (saturated velocity-0 drive, max
    torque = the scene's hidden 1.15-1.60 N.m) and a one-sided limit at the seat in the tightening direction, whose side
    depends on the hidden thread hand (right-hand: loosens counter-clockwise seen from above; left-hand: clockwise). The
    cap itself (the graded part, a free rigid body from the start, 0.2 mm above the shoulder) is held to the thread link
    by a fixed coupling joint (/World/Cell/Mech/CapCouple). The joint alone carries it: the
    colliders of the tube's mouth (the neck and the top 3 mm of the body) are off while the cap is screwed on (a hard
    push used to wedge the skirt on the neck, and the wedge drove the tube round by itself).
    When the cap has turned >= 540 deg (1.5 turns) relative to the tube in its loosening direction the thread
    disengages: the mouth's colliders are switched on and the coupling joint is switched off (one declared joint state
    change, listed in audit.json), and the cap is free on the neck. The cap's axial travel on the thread is not modeled.
  Tube / cap inertias are raised to 2e-5 kg m2 for solver stability.
"""
from __future__ import annotations
import json, math
from pathlib import Path
import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, PhysxSchema, UsdLux

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials

TASK_ID = "uncap-the-sample-tube"
TITLE = "Uncap the sample tube with two arms"
GOAL = "Unscrew the orange cap of the sample tube in the rack and put the cap in the cap tray; the tube must stay upright in its rack hole."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service (per arm) · cap thread = declared joint (friction torque); at 1.5 turns the declared coupling lets go of the cap"
INTRO_LINE = "Two arms, open set: stock fingers + 3D printer (≤ 3 prints for both arms). Hidden: the cap's thread hand (left/right) and friction torque."
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
BENCH_Z = 0.80
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.42, -0.62, 1.42), (0.36, 0.0, 0.92), 26.0)
PIP_OFF = (0.17, -0.12, 0.10)
PIP_FOCAL = 36.0
ART = ROOT + "/Mech/TubeArt"
PARTS = {"tube": ART + "/Tube", "cap": ROOT + "/Cap"}
SEALABLE = {"tube": False, "cap": True}
DECLARED_JOINTS = [ROOT + "/Mech/"]
CAP_LINK = ART + "/CapLink"
COUPLE = ROOT + "/Mech/CapCouple"
MOUTH_H = 0.003                                    # the top of the tube under the cap: no collider until the thread lets go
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
    torque = float(rng.uniform(1.15, 1.60))
    tray_xy = [0.40 + j(0.01), -0.17 + j(0.01)]
    hand = "left" if rng.random() < 0.5 else "right"
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, -0.32, BENCH_Z + 0.012], "clear_top_z": SHOULDER + CAP_H + 0.05,
        "arms": {"right": {"base": [0.0, -0.32, BENCH_Z + 0.012], "station_key": "station"},
                 "left": {"base": [0.0, 0.32, BENCH_Z + 0.012], "station_key": "station_left"}},
        "rack": {"center_xy": [rx, ry], "row_axis": "y", "pitch": PITCH, "holes_xy": holes, "target_index": k, "hole_r": HOLE_R,
                 "guide_z": [GUIDE_Z0, GUIDE_Z1], "floor_z": TUBE_BOT},
        "tube": {"r": TUBE_R, "bottom_z": TUBE_BOT, "shoulder_z": SHOULDER, "neck_r": NECK_R, "neck_h": NECK_H, "mass": 0.045, "mu": 1.0,
                 "start_yaw_deg": start_yaw},
        "cap": {"r": CAP_R, "h": CAP_H, "skirt_r_in": SKIRT_RIN, "mass": 0.05, "mu": 1.0,
                "friction_torque_Nm": torque, "release_deg": RELEASE_DEG, "thread_hand": hand},
        "tray": {"center_xy": tray_xy, "inner": [0.075, 0.075], "wall_h": 0.018, "floor_z": BENCH_Z + 0.004},
        "station": {"center_xy": [-0.05, -0.92], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "station_left": {"center_xy": [-0.05, 0.92], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["cap.friction_torque_Nm", "cap.thread_hand"],
    }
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
    pmt = A.pmat("tube_pp", spec["tube"]["mu"], spec["tube"]["mu"] - .05)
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
    pmt = A.pmat("tube_pp", t["mu"], t["mu"] - .05)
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
    _prism_hull(A, PARTS["tube"] + "/Col/Body", _poly(TUBE_R, 32), 0.0, H - MOUTH_H, None, pmt, .0003, invisible=True)
    for h in (_prism_hull(A, PARTS["tube"] + "/Col/Shoulder", _poly(TUBE_R, 32), H - MOUTH_H, H, None, pmt, .0003, invisible=True),
              _prism_hull(A, PARTS["tube"] + "/Col/Neck", _poly(NECK_R, 24), H, H + NECK_H, None, pmt, .0003, invisible=True)):
        UsdPhysics.CollisionAPI(h).GetCollisionEnabledAttr().Set(False)      # until _release
    A.prism(PARTS["tube"] + "/Vis/Body", (0, 0, H / 2), TUBE_R, H, pp, 40)
    A.prism(PARTS["tube"] + "/Vis/Neck", (0, 0, H + NECK_H / 2), NECK_R, NECK_H, pp, 32)
    A.box(PARTS["tube"] + "/Vis/Label", (-TUBE_R - 0.0002, 0, 0.07), (0.0004, 0.018, 0.030), label, .0001)
    A.box(PARTS["tube"] + "/Vis/Stripe", (-TUBE_R - 0.0004, 0, 0.082), (0.0004, 0.012, 0.004), A.mat("LabelStripeRed", (.75, .10, .08), .6), .0001)
    js = UsdPhysics.RevoluteJoint.Define(st, ART + "/TubeSpin")
    js.CreateBody0Rel().SetTargets([ART + "/Base"]); js.CreateBody1Rel().SetTargets([PARTS["tube"]])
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
    jt.CreateBody0Rel().SetTargets([PARTS["tube"]]); jt.CreateBody1Rel().SetTargets([CAP_LINK])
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
    return {"cap_turned_deg": round(st["acc"], 2), "cap_max_deg": round(st["max"], 2), "thread_engaged": bool(st["engaged"]),
            "tube_spin_deg": round(st["tube_acc"], 2)}


def _release(env, st):
    """Declared thread release: the colliders of the tube's mouth are switched on, and the coupling joint between the
    thread link and the cap is switched off. (Filtering the pair cap/tube instead makes the episode unrepeatable.)"""
    for n in ("Shoulder", "Neck"):
        UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(PARTS["tube"] + "/Col/" + n)).GetCollisionEnabledAttr().Set(True)
    UsdPhysics.Joint(env.stage.GetPrimAtPath(COUPLE)).GetJointEnabledAttr().Set(False)
    p, _ = _cap_pose(env)
    st["release"] = {"t": round(float(env.world.current_time), 4), "cap_pos": np.round(p, 5).tolist()}


def audit_extra(env):
    st = getattr(env, "_t14", None) or {}
    return {"declared_joint_changes": [{"joint": COUPLE, "change": "jointEnabled -> False (thread released)", **(st.get("release") or {})}] if st.get("release") else [],
            "note": "the cap is a free rigid body held to the articulated thread link by a fixed coupling joint until the thread releases; "
                    "then the joint is switched off and the colliders of the tube's mouth are switched on. No pose writes to parts."}


def hud(env):
    try:
        st = getattr(env, "_t14", None)
        if st is None: return ""
        return (f"Measured: cap turned {st['acc']:+.0f}° vs tube ({'right' if hand_sign(env.spec) > 0 else 'left'}-hand thread: free at {540 * hand_sign(env.spec):+.0f}°) · tube spun {st['tube_acc']:+.0f}° in the rack · "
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
                                  "and mounts it on the ACTIVE arm (60 s charged to the episode clock per print; at most 3 prints per episode "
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
        "tray": ((0.58, -0.36, BENCH_Z + 0.20), (0.40, -0.17, BENCH_Z + 0.01), 38.0),
    }
