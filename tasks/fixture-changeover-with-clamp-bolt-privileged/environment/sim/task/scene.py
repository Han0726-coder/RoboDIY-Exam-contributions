"""Scene module of the RoboDIY Exam task fixture-changeover-with-clamp-bolt (long-running, hard).

The fixture of fixture-changeover-shim-and-pin (ground shim into the ~3 mm locator slot; dowel pin SET to 12.0 mm above a counterbore floor
whose depth is hidden) with a CLAMP BOLT in front of and after the shim stage: the locator's spring pressure pad is
locked by a clamp (draw bar) driven by a 13 mm hex bolt at the bottom of a deep pocket (the pocket of loosen-recessed-hex-bolt).
  - while the clamp bolt is at its seat the pad is LOCKED (it does not yield: the slot is 2.25 mm wide at the pad, the
    shim 2.5 mm, so the shim stops on the pad);
  - loosened >= 1 full turn (360 deg, in its own opening direction) the pad is FREE (spring-loaded);
  - turned back to within 30 deg of its seat the pad is LOCKED again in its current position (clamping the shim).
The clamp bolt's thread hand is hidden (stated as existing, not reported); its tightening direction is a dead stop at
the seat. Chain: clamp bolt open -> shim seated -> clamp bolt back to the seat (shim clamped) -> dowel pin set to height.

Coordinates: metres, Z up, robot base on the setup bench (top z = 0.86). Everything a part can touch is a PhysX
collider; room, machine and props are visual only.
Declared mechanisms (fixture hardware, fixed-base articulations whose drives give true forces):
  - spring pressure pad in the shim slot (prismatic, spring preload F_pad) + its clamp lock (the same joint's drive
    switched to a stiff hold at its current position while the clamp bolt is tight);
  - spring pressure shoe in the dowel-pin bore wall (prismatic, preload F_shoe), 7-19 mm below the bore mouth;
  - clamp bolt thread (revolute, Coulomb friction torque via a saturated damping drive, seat stop; no axial travel).
"""
import math

import numpy as np
from pxr import Gf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

ROOT = S.ROOT                                 # every task prim lives under /World/Cell
TASK_ID = "fixture-changeover-with-clamp-bolt"
TITLE = "Fixture changeover with a clamp bolt"
GOAL = ("Change over the fixture: loosen the clamp bolt at the bottom of its pocket so the locator's pressure pad is free, push the ground shim "
        "into the slot of the locator block, tighten the clamp bolt back to its seat so the shim is clamped, and set the dowel pin into its hole "
        "in the locating boss so that it sticks out 12 mm above the counterbore floor.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · slot pad + clamp lock, bore shoe, bolt thread = declared mechanisms"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 4 prints). Hidden: the clamp bolt's thread hand, the counterbore depth, the slot width, spring forces, torques and shim register."
BENCH_Z = 0.86
PLATE_T = 0.030
PT = BENCH_Z + PLATE_T          # fixture plate top
PIN_PROTRUSION = 0.012          # pin top above the counterbore floor
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.50, 0.40, 1.27), (0.40, 0.0, 0.96), 24.0)
PIP_OFF = (0.20, 0.17, 0.12)
PIP_FOCAL = 40.0
PARTS = {"shim": ROOT + "/Shim", "pin": ROOT + "/DowelPin"}
SEALABLE = {"shim": True, "pin": False}
DECLARED_JOINTS = [ROOT + "/Mech/Pad", ROOT + "/Mech/Plunger", ROOT + "/Mech/Clamp"]   # pad (+ clamp lock), bore shoe, bolt thread; none references a part
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
PIN_L, PIN_R, PIN_CH = 0.050, 0.0040, 0.0005
SHIM = (0.050, 0.0025, 0.026)   # x (length), y (thickness), z (height)
# ---- clamp bolt (the recessed-hex-bolt pocket geometry) on the slot axis, +x of the locator, linked to the pad by a draw bar
CMECH = ROOT + "/Mech/Clamp"
BOLT_AF, BOLT_HEAD_H, BOLT_HEAD_GAP = 0.013, 0.0055, 0.0010
BOSS_R, POCKET_R = 0.026, 0.014
RIM_ABOVE_PLATE = 0.075
SLOT_DIR_DEG, SLOT_HALF_DEG = 25.0, 18.75     # inspection slot in the boss wall, toward the main camera
BOLT_OPEN_DEG, BOLT_TIGHT_DEG = 360.0, 30.0
BOLT_DAMPING = 100.0
PAD_LOCK_K, PAD_LOCK_FMAX = 2.0e6, 4000.0      # locked pad: stiff position hold (N/m, N)
PAD_LOCK_ADVANCE = 0.0015                      # the clamp drives the locked pad 1.5 mm past its free stop into the slot


def make_spec(seed, variant=None):
    """The scene of a seed: the fixture from rng(2000 + seed) (slot width, preloads hidden), the counterbore depth from
    rng(9200 + seed) (hidden), the clamp bolt from rng(32900 + seed) (thread hand and torque hidden)."""
    rng = np.random.default_rng(2000 + int(seed))
    j = lambda s_: float(rng.uniform(-s_, s_))
    w = float(rng.uniform(0.0029, 0.0032))
    blk_c = [0.47 + j(0.015), -0.075 + j(0.012)]
    boss_c = [0.585 + j(0.015), 0.105 + j(0.012)]
    blk_top = PT + 0.040
    slot_floor = blk_top - 0.030
    boss_top = PT + 0.045
    depth = float(rng.uniform(0.038, 0.042))
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012], "clear_top_z": PT + RIM_ABOVE_PLATE + 0.01,
        "plate": {"center_xy": [0.50, 0.0], "size": [0.40, 0.32, PLATE_T], "top_z": PT},
        "locator": {"center_xy": blk_c, "size": [0.090, 0.060, 0.040], "top_z": blk_top, "slot_width": w, "slot_length": 0.068,
                    "slot_floor_z": slot_floor, "pad": {"x_len": 0.038, "z0": slot_floor + 0.002, "z1": slot_floor + 0.018, "gap_at_stop": 0.00225,
                                                        "preload_N": float(rng.uniform(14.0, 20.0)), "k_N_per_m": 20000.0, "travel": 0.0025,
                                                        "lock_advance": PAD_LOCK_ADVANCE}},
        "boss": {"center_xy": boss_c, "r": 0.025, "top_z": boss_top, "cb_r": 0.012, "cb_floor_z": boss_top - 0.024, "bore_r": 0.00405, "mouth_chamfer": 0.0010,
                 "bore_depth": depth, "plunger": {"depth_below_mouth": 0.013, "shoe_h": 0.012, "shoe_w": 0.002, "shoe_t": 0.002, "protrusion": 0.0006,
                                                  "preload_N": float(rng.uniform(18.0, 26.0)), "k_N_per_m": 10000.0, "travel": 0.0025}},
        "shim": {"size": list(SHIM), "mass": 0.0255, "mu": 0.30, "stand_xy": [0.365 + j(0.008), -0.120 + j(0.008)], "yaw_deg": j(8.0)},
        "pin": {"d": 2 * PIN_R, "length": PIN_L, "chamfer": PIN_CH, "mass": 0.0197, "mu": 0.30, "stand_xy": [0.415 + j(0.008), 0.095 + j(0.008)]},
        "station": {"center_xy": [0.12, -0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["clamp.thread_hand", "clamp.thread_friction_torque_Nm", "locator.slot_width", "locator.pad.preload_N", "boss.cb_depth (counterbore depth)",
                   "boss.plunger.preload_N (shoe)"],
    }
    # the FREE pad is fixture-changeover-shim-and-pin's (stop gap 2.25 mm, 1 mm lead-in chamfer); its spring is stiff around the stop (target = the
    # stop, k = (preload + 5 N) / 0.25 mm) so a seated shim is clamped with the free pad's force (preload + 5 N). The LOCK (clamp bolt at
    # its seat) drives the pad 1.5 mm further into the slot (gap 0.75 mm) and holds it stiffly: a shim then lands on the pad's
    # flat top, a hard stop. (v2-v4 kept the pad at its stop when locked: a 0.25-0.75 mm interference on the chamfer slope was
    # not a reliable stop in PhysX - stock pushes of 40 N slid the shim past the stiff-held pad on seeds 4/11.)
    spec["locator"]["pad"]["k_N_per_m"] = round((spec["locator"]["pad"]["preload_N"] + 5.0) / 0.00025, 1)
    # the pin is SET to 12.0 +- 0.3 mm above a counterbore floor of hidden depth
    cbd = float(np.random.default_rng(9200 + int(seed)).uniform(0.020, 0.026))
    cbf = boss_top - cbd
    spec["boss"]["cb_floor_z"] = cbf; spec["boss"]["cb_depth"] = cbd
    spec["boss"]["bore_depth"] = round(min(0.045, cbf - BENCH_Z - 0.004), 5)
    spec["pin"]["target_protrusion"] = PIN_PROTRUSION
    # ---- the clamp bolt (own rng): the recessed-hex-bolt pocket at (0.60, -0.05) +- 8/6 mm, inside the socket's validated wrist
    # window; clear of the gauge hand over the dowel boss and of the blade hand over the slot
    cr = np.random.default_rng(32900 + int(seed))
    ax_, ay_ = 0.600 + float(cr.uniform(-0.008, 0.008)), -0.050 + float(cr.uniform(-0.006, 0.006))
    rim = PT + RIM_ABOVE_PLATE
    pdepth = float(cr.uniform(0.055, 0.065))
    head_top = rim - pdepth; washer_t = 0.0016
    spec["clamp"] = {"axis_xy": [ax_, ay_], "boss_r": BOSS_R, "pocket_r": POCKET_R, "rim_z": rim, "pocket_depth_m": pdepth,
                     "slot_dir_deg": SLOT_DIR_DEG, "slot_half_deg": SLOT_HALF_DEG,
                     "af_m": BOLT_AF, "head_h_m": BOLT_HEAD_H, "head_top_z": head_top, "hex_yaw_deg": float(cr.uniform(0, 60)),
                     "washer_d_m": min(1.7 * BOLT_AF * 1000, 26.0) / 1000.0, "washer_t_m": washer_t,
                     "pocket_floor_z": head_top - BOLT_HEAD_H - BOLT_HEAD_GAP - washer_t, "mass_kg": 0.05, "mu": 0.4,
                     "thread_friction_torque_Nm": float(cr.uniform(1.6, 3.0)),
                     "thread_hand": "left" if cr.random() < 0.5 else "right",
                     "open_deg": BOLT_OPEN_DEG, "tight_deg": BOLT_TIGHT_DEG,
                     "draw_bar": {"p0": [blk_c[0] + 0.045, blk_c[1]], "p1": [ax_, ay_], "w": 0.018, "h": 0.012}}
    # The replaceable cross-key and its exposed witness are ground on the same datum.
    spec["locator"]["key_offset"] = float(np.random.default_rng(61300 + int(seed)).choice([-.006, -.002, .002, .006]))
    spec["hidden"].append("locator.key_offset")
    spec["derived"] = {"shim_seated_bottom_z": slot_floor, "pin_mouth_z": cbf, "pin_seated_bottom_z": cbf - spec["boss"]["bore_depth"],
                       "pin_target_top_z": cbf + PIN_PROTRUSION}
    return spec


def bolt_sign(spec):
    """+1: right-hand clamp bolt (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["clamp"]["thread_hand"] == "left" else 1.0


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.80], "z": [BENCH_Z, BENCH_Z + 0.70]}


# ------------------------------------------------------------------------------------------------ authoring helpers
def _poly(r, n, phase=0.0):
    return [[r * math.cos(2 * math.pi * k / n + phase), r * math.sin(2 * math.pi * k / n + phase)] for k in range(n)]


def _polyprism(A, path, poly, z0, z1, mat, pm=None, offset=.0004):
    h = A.hull(path, [[p[0], p[1], z] for z in (z0, z1) for p in poly], mat)
    if pm is not None:
        A.make_collider(h, pm, offset)
    return h


def _fixed_base_articulation(A, path, base_pos):
    st = A.stage
    root = UsdGeom.Xform.Define(st, path)
    UsdPhysics.ArticulationRootAPI.Apply(root.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(root.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(48); pa.CreateSolverVelocityIterationCountAttr(4)
    base = A.xform(path + "/Base", base_pos).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, path + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([path + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, base_pos))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    return path + "/Base"


def _spring_slider(A, path, base, link, axis_world, travel, preload, k, link_pos):
    """Prismatic joint base->link along axis_world (unit, one of +-x/+-y) with coordinate s = retraction (0 = stop,
    s > 0 pushes the link back by s). Drive: stiffness k, target -preload/k -> force at the stop = preload."""
    st = A.stage
    j = UsdPhysics.PrismaticJoint.Define(st, path)
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link])
    ax = {(1, 0): "X", (-1, 0): "X", (0, 1): "Y", (0, -1): "Y"}[(int(round(axis_world[0])), int(round(axis_world[1])))]
    sign = axis_world[0] + axis_world[1]           # +1: retraction along +axis, -1: along -axis
    j.CreateAxisAttr(ax)
    bp = np.asarray(A.stage.GetPrimAtPath(base).GetAttribute("xformOp:translate").Get(), float)
    lp = np.asarray(link_pos, float)
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, lp - bp))); j.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    lo, hi = (0.0, travel) if sign > 0 else (-travel, 0.0)
    j.CreateLowerLimitAttr(lo); j.CreateUpperLimitAttr(hi)
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(60.0)
    d.CreateTargetPositionAttr(float(-sign * preload / k)); d.CreateMaxForceAttr(500.0)
    return path


def _pad_drive(stage, k, target, fmax):
    """Set the slot pad's prismatic drive (USD attributes; PhysX picks them up at runtime). Joint coordinate s = pad
    displacement along +y from its stop (retraction = negative s)."""
    d = UsdPhysics.DriveAPI(stage.GetPrimAtPath(ROOT + "/Mech/Pad/Spring"), "linear")
    d.GetStiffnessAttr().Set(float(k)); d.GetTargetPositionAttr().Set(float(target)); d.GetMaxForceAttr().Set(float(fmax))


def add_backdrop(A, spec):
    """Visual-only tool room: grey epoxy floor, light walls, a blue CNC machining centre with a window behind the
    cell, tall SimReady storage cabinets, a tool trolley. No task collision."""
    P = "/World/Room"; info = {"props": []}
    floor = A.mat("EpoxyFloor", (.42, .45, .47), .35, .05)
    A.box(P + "/Floor", (0.4, 0.0, -0.006), (6.0, 6.0, 0.012), floor, .001, 2.0)
    wall = S.textured(A, "ToolroomWall", S.GENERATED + "/wall_paint.png", rough=0.8, tint=(1.0, 1.0, 1.04))
    X0 = -1.45
    A.box(P + "/BackWall", (X0 - 0.06, 0.0, 1.6), (0.12, 6.0, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWallL", (0.4, 2.2, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/SideWallR", (0.4, -2.2, 1.6), (6.0, 0.12, 3.2), wall, .002, 3.0)
    A.box(P + "/Skirt", (X0 + 0.006, 0.0, 0.05), (0.012, 6.0, 0.10), A.mat("SkirtGrey", (.25, .27, .3), .6), .001)
    # CNC machining centre (visual): enclosure, window, control pendant, chip conveyor
    blue = A.mat("MachineBlue", (.06, .20, .42), .45, .2); grey = A.mat("MachineGrey", (.62, .64, .66), .4, .3)
    glass = A.mat("MachineGlass", (.25, .30, .33), .05, .0, opacity=0.35)
    mx, my = -0.95, 1.15
    A.box(P + "/CNC/Body", (mx, my, 1.05), (1.0, 1.6, 2.1), grey, .02)
    A.box(P + "/CNC/BlueBand", (mx + 0.502, my, 1.55), (0.01, 1.6, 0.25), blue, .003)
    A.box(P + "/CNC/Door", (mx + 0.505, my - 0.2, 1.0), (0.02, 0.9, 1.0), blue, .006)
    A.box(P + "/CNC/Window", (mx + 0.518, my - 0.2, 1.08), (0.006, 0.55, 0.55), glass, .002)
    A.box(P + "/CNC/Pendant", (mx + 0.56, my + 0.62, 1.35), (0.08, 0.30, 0.42), A.mat("PendantBlack", (.05, .05, .06), .5), .01)
    A.box(P + "/CNC/Screen", (mx + 0.602, my + 0.62, 1.42), (0.004, 0.24, 0.16), A.mat("ScreenGlow", (.1, .2, .3), .2, 0, emissive=(0.4, 1.2, 2.0)), .001)
    A.box(P + "/CNC/Conveyor", (mx + 0.25, my - 0.95, 0.35), (0.5, 0.3, 0.7), grey, .01)
    # tool trolley with tool holders (visual)
    tro = A.mat("TrolleyRed", (.6, .08, .06), .45, .2); chrome = A.mat("Chrome", (.8, .8, .82), .15, 1.)
    tx, ty = 1.15, 1.05
    A.box(P + "/Trolley/Body", (tx, ty, 0.45), (0.5, 0.8, 0.8), tro, .01)
    A.box(P + "/Trolley/Top", (tx, ty, 0.86), (0.52, 0.82, 0.02), A.mat("RubberTop", (.05, .05, .05), .9), .003)
    for k in range(6):
        A.prism(P + f"/Trolley/Holder{k}", (tx - 0.12 + 0.05 * (k % 3), ty - 0.2 + 0.25 * (k // 3), 0.93), 0.022, 0.12, A.mat("HolderBlack", (.06, .06, .07), .4, .5), 24)
    # SimReady cabinets / shelving (visual)
    for name, asset, xy, yaw in [("Shelving", "industrialsteelshelving_a08", (X0 + 0.35, -0.75), 90.0), ("ToteA", "tote_b02", (0.95, -1.85), 0.0),
                                 ("ToteB", "tote_b02", (1.30, -1.85), 0.0), ("Drum", "steeldrum_a03", (1.55, -1.45), 0.0)]:
        try:
            info["props"].append({name: S.add_ref_prop(A, P + "/" + name, f"{S.SIMREADY}/{asset}/{asset}.usd", xy, yaw)})
        except Exception as e:
            info["props"].append({name: f"skipped: {e}"})
    lamp = A.mat("PanelGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.3, 0.9):
        A.box(P + f"/Panel{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.0, 3.05), (0.6, 0.6, 0.03), lamp, .003)
    return info


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("ShopFloor", (.42, .45, .47), .4), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    # setup bench: steel frame, beech worktop, robot riser
    beech = A.mat("Beech", (.62, .45, .28), .55)
    frame = A.mat("BenchFrame", (.22, .24, .27), .45, .5)
    x0, x1, y0, y1 = -0.30, 0.90, -0.48, 0.48
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), beech, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, 0, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Shelf", ((x0 + x1) / 2, 0, 0.18), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.02), frame, .002)
    A.box(ROOT + "/Bench/Drawer", (x1 - 0.30, y0 + 0.03, BENCH_Z - 0.10), (0.45, 0.02, 0.12), frame, .003)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.70, .72, .74), stripe=(.10, .35, .80), cabinet=True)
    info["fixture"] = add_fixture(A, spec)
    info["clamp"] = add_clamp(A, spec)
    info["parts"] = add_parts(A, spec)
    lc, ck, bo = spec["locator"], spec["clamp"], spec["boss"]
    dark = A.mat("Fracture", (.085, .041, .015), .9)
    for name, xy, offset, z, size in [
        ("washer", ck["axis_xy"], (.008, 0), ck["pocket_floor_z"] + ck["washer_t_m"] - .0006, (.004, .0008)),
        ("lip", bo["center_xy"], (0, -.007), bo["cb_floor_z"], (.001, .005)),
        ("key", lc["center_xy"], (lc["key_offset"], .030), lc["top_z"] + .010, (.004, .0012)),
    ]:
        mark = A.box(ROOT + "/Damage/" + name, (xy[0]+offset[0], xy[1]+offset[1], z+.00008),
                     (*size, .00016), dark, .00002)
        UsdGeom.Imageable(mark).MakeInvisible()
    return info


def add_fixture(A, spec):
    st = A.stage; out = {}
    alu = S.textured(A, "ToolingPlate", S.TEX + "/ambientCG/Metal009_2K-JPG/Metal009_2K-JPG_Color.jpg", S.TEX + "/ambientCG/Metal009_2K-JPG/Metal009_2K-JPG_Roughness.jpg",
                     S.TEX + "/ambientCG/Metal009_2K-JPG/Metal009_2K-JPG_NormalGL.jpg", uv=(3, 3), tint=(.86, .87, .9))
    oxide = A.mat("BlackOxide", (.07, .07, .08), .35, .7)
    ground = A.mat("GroundSteel", (.55, .56, .58), .25, 1.)
    pm = A.pmat("fixture_steel", .30, .25)
    pl = spec["plate"]; px, py = pl["center_xy"]; Lx, Ly, Tz = pl["size"]
    bo = spec["boss"]; bx, by = bo["center_xy"]
    # tooling plate (visual) + colliders with a 60 x 60 mm opening under the boss (the pin bore runs through it)
    A.box(ROOT + "/Fixture/Plate", (px, py, BENCH_Z + Tz / 2), (Lx, Ly, Tz), alu, .002, .3)
    hx0, hx1, hy0, hy1 = bx - 0.03, bx + 0.03, by - 0.03, by + 0.03
    X0, X1, Y0, Y1 = px - Lx / 2, px + Lx / 2, py - Ly / 2, py + Ly / 2
    for n, (a0, a1, b0, b1) in {"A": (X0, hx0, Y0, Y1), "B": (hx1, X1, Y0, Y1), "C": (hx0, hx1, Y0, hy0), "D": (hx0, hx1, hy1, Y1)}.items():
        A.collider_box(ROOT + f"/Fixture/PlateCol{n}", ((a0 + a1) / 2, (b0 + b1) / 2, BENCH_Z + Tz / 2), (a1 - a0, b1 - b0, Tz), pm)
    lcx, lcy = spec["locator"]["center_xy"]
    for i in range(7):                       # tapped-hole grid (visual)
        for k in range(5):
            xx, yy = X0 + 0.03 + i * 0.056, Y0 + 0.03 + k * 0.065
            if abs(xx - bx) < 0.04 and abs(yy - by) < 0.04: continue
            cax_, cay_ = spec["clamp"]["axis_xy"]
            if math.hypot(xx - cax_, yy - cay_) < 0.04 or (lcx - 0.06 < xx < cax_ and min(lcy, cay_) - 0.03 < yy < max(lcy, cay_) + 0.03): continue
            A.prism(ROOT + f"/Fixture/Tap{i}_{k}", (xx, yy, PT + 0.0002), 0.004, 0.0006, A.mat("TapDark", (.12, .12, .13), .6), 16)
    # ---------------- locator block with the shim slot (along local x) and the spring pressure pad
    lc = spec["locator"]; cx, cy = lc["center_xy"]; bxs, bys, bzs = lc["size"]; w = lc["slot_width"]; Ls = lc["slot_length"]
    top = lc["top_z"]; fl = lc["slot_floor_z"]; pd = lc["pad"]
    P = ROOT + "/Fixture/Locator"
    A.xform(P, (cx, cy, 0.0))
    key_x = lc["key_offset"]
    brass = A.mat("KeyBrass", (.80, .56, .16), .32, .85)
    A.box(P + "/Witness", (key_x, bys / 2, top + .005), (.004, .008, .010), brass, .0002)
    A.collider_box(P + "/WitnessCol", (key_x, bys / 2, top + .005), (.004, .008, .010), pm)
    # Leave 0.8 mm of vertical clearance underneath the moving pad, beyond both contact offsets.
    A.box(P + "/CrossKey", (key_x, 0, fl + .0006), (.0012, w, .0012), brass, .0001)
    A.collider_box(P + "/CrossKeyCol", (key_x, 0, fl + .0006), (.0012, w, .0012), pm, .0002)
    def bx_(name, c, sz, vis=True):
        if vis: A.box(P + "/" + name, c, sz, oxide, .0005)
        A.collider_box(P + "/" + name + "Col", c, sz, pm, .0005)
    zc = (fl + top) / 2; hz = top - fl
    bx_("Base", (0, 0, (PT + fl) / 2), (bxs, bys, fl - PT))
    bx_("JawB", (0, (w / 2 + bys / 2) / 2, zc), (bxs, bys / 2 - w / 2, hz))                   # +y jaw (fixed)
    rec = 0.003                                                                                   # pad recess depth (y)
    yA0, yA1 = -bys / 2, -w / 2 - rec
    bx_("JawA", (0, (yA0 + yA1) / 2, zc), (bxs, yA1 - yA0, hz))
    yr = -w / 2 - rec / 2
    xp = pd["x_len"] / 2 + 0.001
    bx_("JawAStripL", (-(xp + bxs / 2) / 2, yr, zc), (bxs / 2 - xp, rec, hz))
    bx_("JawAStripR", ((xp + bxs / 2) / 2, yr, zc), (bxs / 2 - xp, rec, hz))
    bx_("JawAUnder", (0, yr, (fl + pd["z0"]) / 2), (2 * xp, rec, pd["z0"] - fl))
    bx_("JawAOver", (0, yr, (pd["z1"] + 0.001 + top) / 2), (2 * xp, rec, top - pd["z1"] - 0.001))
    for sgn in (-1, 1):                                                                           # slot end walls
        bx_(f"End{'P' if sgn > 0 else 'M'}", (sgn * (Ls / 2 + (bxs / 2 - Ls / 2) / 2), 0, zc), (bxs / 2 - Ls / 2, w, hz))
    for sgn in (-1, 1):                                                                           # ground top faces (visual)
        A.box(P + f"/Ground{'P' if sgn > 0 else 'M'}", (0, sgn * (w / 2 + (bys / 2 - w / 2) / 2), top + 0.0002), (bxs - 0.001, bys / 2 - w / 2 - 0.0005, 0.0004), ground, .0001)
    A.prism(P + "/Screw0", (-0.035, 0.022, top + 0.002), 0.0045, 0.004, oxide, 20)
    A.prism(P + "/Screw1", (0.035, 0.022, top + 0.002), 0.0045, 0.004, oxide, 20)
    # spring pad: fixed-base articulation (base under the block) + prismatic link in the recess
    base = _fixed_base_articulation(A, ROOT + "/Mech/Pad", (cx, cy - w / 2 - 0.01, PT + 0.004))
    pad_pos = (cx, cy - w / 2 + (w - pd["gap_at_stop"]) - 0.00125, (pd["z0"] + pd["z1"]) / 2)
    PL = ROOT + "/Mech/Pad/Link"
    S._rigid(A, PL, pad_pos, 0.0, 0.01)
    lo = np.array([-pd["x_len"] / 2, -0.00125, -(pd["z1"] - pd["z0"]) / 2]); hi = -lo
    bar = A.chamfered_bar(PL + "/Shoe", lo, hi, 1, 1, 0.0010, True, A.mat("PadBrass", (.62, .48, .22), .3, 1.))
    A.make_collider(bar, A.pmat("pad", .30, .25), .0004)
    _spring_slider(A, ROOT + "/Mech/Pad/Spring", base, PL, (0, -1), pd["travel"], pd["preload_N"], pd["k_N_per_m"], pad_pos)
    # the pad starts LOCKED by the clamp (clamp bolt at its seat): driven 1.5 mm past its free stop and held stiffly
    # (joint coordinate s: + = into the slot; the free stop is s = 0; the lock needs the upper limit at +1.6 mm)
    UsdPhysics.PrismaticJoint(A.stage.GetPrimAtPath(ROOT + "/Mech/Pad/Spring")).GetUpperLimitAttr().Set(float(pd["lock_advance"] + 0.0001))
    _pad_drive(A.stage, PAD_LOCK_K, pd["lock_advance"], PAD_LOCK_FMAX)
    out["pad_pos0"] = list(pad_pos)
    out["locator"] = P; out["pad"] = PL
    # ---------------- locating boss: counterbore + dowel bore + spring ball plunger
    PB = ROOT + "/Fixture/Boss"
    A.xform(PB, (bx, by, 0.0))
    n = 40
    ring = S.ring_colliders(A, PB + "/CB", (0, 0), bo["cb_r"], bo["r"], bo["cb_floor_z"], bo["top_z"], pm, n=n, visual_mat=oxide)
    pl = bo["plunger"]; pz = bo["cb_floor_z"] - pl["depth_below_mouth"]; hh = pl["shoe_h"] / 2
    zb = bo["cb_floor_z"] - bo["bore_depth"]
    win = lambda a: (a < 25.0 or a > 335.0)                        # vertical channel for the spring shoe on +x
    # the shoe channel ends at the shoe bottom on a 0.6 mm x 45 deg lead-in, not a square ledge (a pin edge pressed past
    # the shoe caught on that ledge at 20 mm depth, measured)
    lt = pz - hh
    S.ring_colliders(A, PB + "/BoreLow", (0, 0), bo["bore_r"], bo["r"], zb, lt - 0.0006, pm, n=36, visual_mat=oxide)
    S.cone_ring_colliders(A, PB + "/BoreLowLead", (0, 0), bo["bore_r"], bo["bore_r"] + 0.0006, bo["r"], lt - 0.0006, lt, pm, n=36, visual_mat=oxide)
    S.ring_colliders(A, PB + "/BoreMid", (0, 0), bo["bore_r"], bo["r"], lt, pz + hh + 0.0005, pm, n=36, skip=win, visual_mat=oxide)
    S.ring_colliders(A, PB + "/BoreHigh", (0, 0), bo["bore_r"], bo["r"], pz + hh + 0.0005, bo["cb_floor_z"] - bo["mouth_chamfer"], pm, n=36, visual_mat=oxide)
    S.cone_ring_colliders(A, PB + "/BoreMouth", (0, 0), bo["bore_r"], bo["bore_r"] + bo["mouth_chamfer"], bo["r"], bo["cb_floor_z"] - bo["mouth_chamfer"], bo["cb_floor_z"], pm, n=36, visual_mat=A.mat("LeadInBronze", (.53, .32, .13), .35, .8))
    _polyprism(A, PB + "/BoreFloor", _poly(0.0050, 24), zb - 0.003, zb, oxide, pm)
    _polyprism(A, PB + "/Under", _poly(bo["r"], 40), BENCH_Z, zb - 0.003, oxide, pm)
    rim = []
    for k in range(48):                                             # ground top face ring (visual)
        a0, a1 = 2 * math.pi * k / 48, 2 * math.pi * (k + 1) / 48
        rim.append([[bo["cb_r"] * math.cos(a0), bo["cb_r"] * math.sin(a0)], [bo["r"] * math.cos(a0), bo["r"] * math.sin(a0)],
                    [bo["r"] * math.cos(a1), bo["r"] * math.sin(a1)], [bo["cb_r"] * math.cos(a1), bo["cb_r"] * math.sin(a1)]])
    pts, faces = [], []
    for q in rim:
        i0 = len(pts); pts += [[x, y, bo["top_z"] + 0.0002] for x, y in q]; faces.append([i0, i0 + 1, i0 + 2, i0 + 3])
    A.mesh(PB + "/TopFace", pts, faces, ground, 0.05)
    A.box(PB + "/PlungerBody", (bo["r"] + 0.004, 0, pz), (0.012, 0.008, 0.014), A.mat("PlungerZinc", (.7, .7, .68), .3, 1.), .001)
    # spring pressure shoe in the bore wall (+x): flat face along the pin, 45-degree lead-in at its top
    pbase = _fixed_base_articulation(A, ROOT + "/Mech/Plunger", (bx + 0.012, by, pz))
    shoe_pos = (bx + bo["bore_r"] - pl["protrusion"] + pl["shoe_t"] / 2, by, pz)
    PBL = ROOT + "/Mech/Plunger/Shoe"
    S._rigid(A, PBL, shoe_pos, 0.0, 0.004)
    lo = np.array([-pl["shoe_t"] / 2, -pl["shoe_w"] / 2, -hh]); hi = -lo
    bar = A.chamfered_bar(PBL + "/Face", lo, hi, 0, -1, 0.0014, True, A.mat("ShoeBrass", (.62, .48, .22), .3, 1.))
    A.make_collider(bar, A.pmat("shoe", .30, .25), .0003)
    _spring_slider(A, ROOT + "/Mech/Plunger/Spring", pbase, PBL, (1, 0), pl["travel"], pl["preload_N"], pl["k_N_per_m"], shoe_pos)
    out["boss"] = PB; out["shoe"] = PBL
    # ---------------- part stands (static): shim stand with a 3.6 mm slot, pin stand with an 8.8 mm hole
    sh = spec["shim"]; sx, sy = sh["stand_xy"]
    PS = ROOT + "/Fixture/ShimStand"
    A.xform(PS, (sx, sy, 0.0), sh["yaw_deg"])
    blue = A.mat("StandBlue", (.10, .30, .62), .45, .3)
    for nme, c, sz in [("Base", (0, 0, PT + 0.003), (0.070, 0.030, 0.006)), ("L", (0, -0.0018 - 0.0066, PT + 0.006 + 0.006), (0.070, 0.0132, 0.012)),
                       ("R", (0, 0.0018 + 0.0066, PT + 0.006 + 0.006), (0.070, 0.0132, 0.012))]:
        A.box(PS + "/" + nme, c, sz, blue, .001); A.collider_box(PS + "/" + nme + "Col", c, sz, pm, .0005)
    pn = spec["pin"]; qx, qy = pn["stand_xy"]
    PP = ROOT + "/Fixture/PinStand"
    A.xform(PP, (qx, qy, 0.0))
    S.ring_colliders(A, PP + "/Ring", (0, 0), 0.0044, 0.014, PT, PT + 0.015, pm, n=24, visual_mat=blue)
    return out


# ------------------------------------------------------------------------------------------------ clamp bolt (declared)
def _hex12(af, e_ratio=0.99):
    """Hex outline with slightly truncated corners: 12 points CCW; flats perpendicular to local x."""
    Rr = af / math.sqrt(3); rho = Rr * e_ratio
    t = math.sqrt(max(rho ** 2 - (af / 2) ** 2, 0.0))
    pts = []
    for k in range(6):
        ph = math.radians(60 * k); n = np.array([math.cos(ph), math.sin(ph)]); tp = np.array([-n[1], n[0]])
        pts.append(af / 2 * n - t * tp); pts.append(af / 2 * n + t * tp)
    return pts


def add_clamp(A, spec):
    """Clamp boss on the slot axis (+x of the locator) with a deep pocket (the recessed-hex-bolt geometry: Ø28 pocket, inspection slot,
    washer), a draw bar to the locator, and the clamp bolt: a 13 mm hex bolt, link of a fixed-base articulation; revolute
    joint (axis z), angular drive stiffness 0, damping, max torque = thread friction torque (Coulomb friction), one-sided
    stop at the seat (the tightening direction)."""
    st = A.stage; ck = spec["clamp"]
    ax, ay = ck["axis_xy"]; zf = ck["pocket_floor_z"]; zt = ck["rim_z"]
    oxide = A.mat("BlackOxide", (.07, .07, .08), .35, .7); mach = A.mat("BossMachined", (.62, .64, .66), .22, 1.)
    zinc = A.mat("BoltZinc", (.72, .72, .70), .55, .15)     # dull zinc: a mirror-like head shows black between its edges in the dark pocket
    pm = A.pmat("clamp_steel", .4, .35)
    P = ROOT + "/ClampBoss"; A.xform(P)
    n = 40
    circ = [[BOSS_R * math.cos(2 * math.pi * k / n), BOSS_R * math.sin(2 * math.pi * k / n)] for k in range(n)]
    A.xform(P + "/Boss", (ax, ay, 0.0))
    _polyprism(A, P + "/Boss/Solid", circ, PT - 0.001, zf, oxide, pm)
    slot_c = ck["slot_dir_deg"] % 360.0
    slot_top = ck["head_top_z"] + 0.022
    def in_slot(adeg):
        d = (adeg - slot_c + 180.0) % 360.0 - 180.0
        return abs(d) < ck["slot_half_deg"]
    S.ring_colliders(A, P + "/Boss/Wall", (0, 0), POCKET_R, BOSS_R, zf, zt, pm, n=n, skip=in_slot, visual_mat=oxide)
    S.ring_colliders(A, P + "/Boss/WallAboveSlot", (0, 0), POCKET_R, BOSS_R, slot_top, zt, pm, n=n, skip=lambda a: not in_slot(a), visual_mat=oxide)
    pts, faces = [], []
    for k in range(n):
        a0, a1 = 2 * math.pi * k / n, 2 * math.pi * (k + 1) / n
        q = ([POCKET_R * math.cos(a0), POCKET_R * math.sin(a0)], [BOSS_R * math.cos(a0), BOSS_R * math.sin(a0)],
             [BOSS_R * math.cos(a1), BOSS_R * math.sin(a1)], [POCKET_R * math.cos(a1), POCKET_R * math.sin(a1)])
        i = len(pts); pts += [[x, y, zt + 0.0003] for x, y in q]; faces.append([i, i + 1, i + 2, i + 3])
    A.mesh(P + "/Boss/RimFace", pts, faces, mach, 0.05)
    _polyprism(A, P + "/Boss/Floor", _poly(0.0139, 32), zf - 0.003, zf, A.mat("PocketDark", (.10, .11, .11), .7, .2), pm)
    wr = ck["washer_d_m"] / 2
    _polyprism(A, P + "/Boss/Washer", _poly(wr, 40), zf, zf + ck["washer_t_m"], zinc, pm)
    # The backing supports the flattened washer after its raised crown yields.
    _polyprism(A, P + "/Boss/WasherBacking", _poly(wr, 40), zf, zf + ck["washer_t_m"] - .0006, zinc, pm)
    # draw bar between the locator's +x end and the boss (the clamp's wedge rod; static, collider) + a yellow "CLAMP" tag
    db = ck["draw_bar"]; p0 = np.array(db["p0"], float); p1 = np.array(db["p1"], float); dv = p1 - p0; L_ = float(np.linalg.norm(dv))
    u_ = dv / L_; n_ = np.array([-u_[1], u_[0]]) * db["w"] / 2; e_ = p0 + u_ * (L_ - BOSS_R + 0.002)
    bar = [[*(q_), z_] for q_ in (p0 - n_, p0 + n_, e_ + n_, e_ - n_) for z_ in (PT, PT + db["h"])]
    A.make_collider(A.hull(P + "/DrawBar", bar, oxide), pm, .0005)
    A.box(P + "/Tag", (ax, ay - BOSS_R - 0.0006, zt - 0.018), (0.022, 0.001, 0.010), A.mat("TagYellow", (.85, .65, .05), .5), .0003)
    # ---- the clamp bolt (the recessed-hex-bolt mechanism). Origin = centre of the head's top face.
    k_ = ck["head_h_m"]; PM = CMECH; PB = CMECH + "/Bolt"
    mech = UsdGeom.Xform.Define(st, PM)
    UsdPhysics.ArticulationRootAPI.Apply(mech.GetPrim())
    pa = PhysxSchema.PhysxArticulationAPI.Apply(mech.GetPrim()); pa.CreateEnabledSelfCollisionsAttr(False)
    pa.CreateSolverPositionIterationCountAttr(64); pa.CreateSolverVelocityIterationCountAttr(4)
    zb = ck["head_top_z"] - k_ - 0.004
    base = A.xform(PM + "/Base", (ax, ay, zb), 0.0).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mb = UsdPhysics.MassAPI.Apply(base); mb.CreateMassAttr(0.5); mb.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-4, 1e-4, 1e-4))
    fj = UsdPhysics.FixedJoint.Define(st, PM + "/FixToWorld")
    fj.CreateBody1Rel().SetTargets([PM + "/Base"])
    fj.CreateLocalPos0Attr().Set(Gf.Vec3f(float(ax), float(ay), float(zb))); fj.CreateLocalRot0Attr().Set(Gf.Quatf(1, 0, 0, 0))
    fj.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); fj.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    S._rigid(A, PB, (ax, ay, ck["head_top_z"]), ck["hex_yaw_deg"], ck["mass_kg"])
    pmb = A.pmat("clamp_bolt_steel", ck["mu"], ck["mu"] - .05)
    poly = _hex12(ck["af_m"])
    _polyprism(A, PB + "/Head", poly, -k_, 0.0, zinc, pmb)
    _polyprism(A, PB + "/TopChamfer", [[0.93 * x, 0.93 * y] for x, y in poly], -0.0003, 0.0002, zinc)
    A.prism(PB + "/WasherFace", (0, 0, -k_ - BOLT_HEAD_GAP / 2), ck["af_m"] * 0.46, BOLT_HEAD_GAP, zinc, 32)
    for i, (dx, dy) in enumerate([(-0.0022, 0.0), (0.0022, 0.0)]):
        A.box(PB + f"/Mark{i}", (dx, dy, 0.00022), (0.0012, 0.0025, 0.0001), A.mat("MarkDark", (.25, .25, .25), .6), .00003)
    j = UsdPhysics.RevoluteJoint.Define(st, PM + "/Thread")
    j.CreateBody0Rel().SetTargets([PM + "/Base"]); j.CreateBody1Rel().SetTargets([PB])
    j.CreateAxisAttr("Z")
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(0.0, 0.0, float(k_ + 0.004)))
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), ck["hex_yaw_deg"]).GetQuat()
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))
    j.CreateCollisionEnabledAttr(False)
    drv = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "angular")
    drv.CreateTypeAttr("force"); drv.CreateStiffnessAttr(0.0); drv.CreateDampingAttr(BOLT_DAMPING)
    drv.CreateMaxForceAttr(float(ck["thread_friction_torque_Nm"])); drv.CreateTargetVelocityAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(j.GetPrim()).CreateMaxJointVelocityAttr(720.0)
    lo, hi = (-0.3, 7200.0) if ck["thread_hand"] == "right" else (-7200.0, 0.3)
    j.CreateLowerLimitAttr(float(lo)); j.CreateUpperLimitAttr(float(hi))       # seated: no turning in the tightening direction
    return {"boss": P, "bolt": PB, "thread_joint": PM + "/Thread",
            "thread_model": f"fixed-base articulation; revolute joint (bolt axis), angular drive stiffness 0, damping {BOLT_DAMPING} N*m*s/deg, max torque {ck['thread_friction_torque_Nm']:.3f} N*m (Coulomb friction), seat stop; no axial travel modeled",
            "pad_lock": "the pad's prismatic drive: free = stiff spring to its stop (k = (preload + 5 N) / 0.25 mm) while the bolt is open >= 360 deg; locked = driven 1.5 mm past the stop (start) or held at its current position (re-lock, spring force kept), 2 MN/m, 4 kN cap, while the bolt is within 30 deg of its seat"}



def add_parts(A, spec):
    sh = spec["shim"]; Lx, Ty, Hz = sh["size"]; sx, sy = sh["stand_xy"]
    PS = PARTS["shim"]
    S._rigid(A, PS, (sx, sy, PT + 0.006 + Hz / 2), sh["yaw_deg"], sh["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PS)).CreateEnableSpeculativeCCDAttr(True)
    c = 0.0005   # bottom edge chamfers (thickness direction)
    pts = []
    for x in (-Lx / 2, Lx / 2):
        for y in (-Ty / 2, Ty / 2):
            pts.append([x, y, Hz / 2])
            pts.append([x, y, -Hz / 2 + c])
        for y in (-Ty / 2 + c, Ty / 2 - c):
            pts.append([x, y, -Hz / 2])
    steel = A.mat("ShimSteel", (.70, .71, .73), .22, 1.)
    # A through notch at the centre of either long edge clears the floor key.
    e = .0002
    pm = A.pmat("shim", sh["mu"], sh["mu"] - .05)
    for i, (lo, hi) in enumerate([(-Lx / 2, -.0024), (-.0024, .0024), (.0024, Lx / 2)]):
        if i == 1:
            H = Hz - .007
            section = [(y, z) for y in (-Ty/2, Ty/2) for z in (-H/2, H/2)]
            core = [(y, z) for y in (-Ty/2+e, Ty/2-e) for z in (-H/2+e, H/2-e)]
        else:
            section = [(y, z) for x, y, z in pts if x < 0]
            core = [(sign*y, z) for sign in (-1, 1) for y, z in (
                (Ty/2-e, Hz/2-e), (Ty/2-e, -Hz/2+c+.4142*e), (Ty/2-c-.4142*e, -Hz/2+e))]
        A.hull(PS + f"/Body{i}", [[x,y,z] for x in (lo,hi) for y,z in section], steel)
        k = A.hull(PS + f"/Col{i}", [[x,y,z] for x in (lo+e,hi-e) for y,z in core], None)
        S.exact_hull(UsdGeom.Mesh(k)); UsdGeom.Imageable(k).MakeInvisible()
        A.make_collider(k, pm, .0006); PhysxSchema.PhysxCollisionAPI(k).GetRestOffsetAttr().Set(e)
    A.box(PS + "/Etch", (0.010, -Ty / 2 - 0.00005, 0.004), (0.016, 0.0001, 0.004), A.mat("Etch", (.35, .35, .36), .5, .8), .00002)
    pn = spec["pin"]; qx, qy = pn["stand_xy"]
    PP = PARTS["pin"]
    S._rigid(A, PP, (qx, qy, PT + 0.0005 + PIN_L / 2), 0.0, pn["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PP)).CreateEnableSpeculativeCCDAttr(True)
    n = 32; prof = []
    for z, r in [(-PIN_L / 2, PIN_R - PIN_CH), (-PIN_L / 2 + PIN_CH, PIN_R), (PIN_L / 2 - PIN_CH, PIN_R), (PIN_L / 2, PIN_R - PIN_CH)]:
        prof += [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n)]
    hp = A.hull(PP + "/Body", prof, A.mat("PinSteel", (.78, .79, .81), .18, 1.))
    A.make_collider(hp, A.pmat("pin", pn["mu"], pn["mu"] - .05), .0004)
    return {"shim": PS, "pin": PP}


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.0, 2.9), (1.2, 0.6), 1600., 6200.), ("PanelB", (0.9, 0.0, 2.9), (1.2, 0.6), 1600., 6200.),
             ("KeyFront", (2.0, 0.9, 1.9), (1.2, 0.9), 700., 5600.), ("FillRight", (1.2, -1.6, 1.6), (0.9, 0.7), 350., 6500.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.95), dome=(HDRI, 600., 200.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Clamp/Bolt" in p: return "clamp_bolt"
    if "/ClampBoss/Boss/Washer" in p: return "clamp_washer"      # the bolt's washer and the draw bar are not the boss: the
    if "/ClampBoss/DrawBar" in p: return "draw_bar"              # force limit holds for the boss alone (clamp_pocket_undamaged)
    if "/Mech/Clamp" in p or "/ClampBoss" in p: return "clamp_boss"
    if "/Fixture/Locator/CrossKey" in p: return "register_key"
    if "/Fixture/Boss/BoreMouth" in p: return "bore_lip"
    if "/Fixture/Locator" in p or "/Mech/Pad" in p: return "locator"
    if "/Fixture/Boss" in p or "/Mech/Plunger" in p: return "boss"
    if "/Fixture/ShimStand" in p or "/Fixture/PinStand" in p: return "stand"
    if "/Fixture/" in p: return "plate"
    if "/Bench/" in p: return "bench"
    return None


def _quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _state(env):
    st = getattr(env, "_clampst", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        bh = SingleRigidPrim(prim_path=CMECH + "/Bolt", name="clamp_bolt"); bh.initialize()
        ph = SingleRigidPrim(prim_path=ROOT + "/Mech/Pad/Link", name="clamp_pad"); ph.initialize()
        y0 = _yaw(np.asarray(bh.get_world_pose()[1], float))
        lc = env.spec["locator"]; pd = lc["pad"]
        pad_y0 = lc["center_xy"][1] - lc["slot_width"] / 2 + (lc["slot_width"] - pd["gap_at_stop"]) - 0.00125      # pad origin at its free stop (s = 0)
        st = env._clampst = {"bolt": bh, "pad": ph, "pad_y0": float(pad_y0), "prev": y0, "acc": 0.0, "max": 0.0,
                         "locked": True, "released_once": False, "n_lock": 0, "lock_shim": None}
    return st


def shim_seated_now(env, spec=None):
    """Same test as the verifier's shim_seated (bottom within 0.6 mm of the slot floor, inside the slot to 1 mm, tilt < 3 deg,
    either long edge down)."""
    sp = spec or env.spec; lc = sp["locator"]; Lx, Ty, Hz = SHIM
    s = env.part_state("shim"); p = np.array(s["pos"]); Rm = _quat_R(s["quat_wxyz"])
    down = -1.0 if Rm[2, 2] >= 0 else 1.0
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, down * Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    dz = (min(c[2] for c in corners) - lc["slot_floor_z"]) * 1000
    cx, cy = lc["center_xy"]
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + 1e-3 and abs(c[1] - cy) <= lc["slot_width"] / 2 + 1e-3 for c in corners)
    tilt = math.degrees(math.acos(min(1., abs(Rm[2, 2]))))
    return bool(-1.0 <= dz <= 0.6 and inside and tilt < 3.0), {"bottom_above_floor_mm": round(dz, 3), "inside": bool(inside), "tilt_deg": round(tilt, 3)}


def bolt_angle(env):
    """Clamp bolt loosening (deg, hand-aware: >= 360 = open, <= 30 = at its seat); st["acc"] = raw head rotation
    (counter-clockwise from above positive), which is what observe() reports."""
    st = _state(env)
    y = _yaw(np.asarray(st["bolt"].get_world_pose()[1], float))
    st["acc"] += (y - st["prev"] + 180.0) % 360.0 - 180.0; st["prev"] = y
    a = bolt_sign(env.spec) * st["acc"]; st["max"] = max(st["max"], a)
    return a


def pad_s(env):
    st = _state(env)
    return float(np.asarray(st["pad"].get_world_pose()[0], float)[1]) - st["pad_y0"]


# These are material failures of contacts, not joints or tool-command predicates.
LOAD_LIMITS = {"washer": 95., "key": 22., "lip": 9.}
LIP_TILT = 4.


def fracture_state(env, st):
    contacts = {k: env._contact_row(v)["N"] for k, v in env.contact_tick.items()}
    def tool_load(part):
        return sum(n for k,n in contacts.items() if part in k.split("|")
                   and any(body.startswith(("tool:", "robot:")) for body in k.split("|")))
    tilt = math.degrees(math.acos(min(1., abs(_quat_R(env.part_state("pin")["quat_wxyz"])[2,2]))))
    loads = {"washer": tool_load("clamp_washer"), "key": contacts.get("register_key|shim", 0.),
             "lip": contacts.get("bore_lip|pin", 0.)}
    damaged = st.setdefault("damage", set())
    history = st.setdefault("load_samples", [])
    scores = {k: n / LOAD_LIMITS[k] for k,n in loads.items()}
    scores["lip"] = min(scores["lip"], tilt / LIP_TILT) if tool_load("pin") >= .19 else 0.
    history.append(scores)
    del history[:-3]
    for k in LOAD_LIMITS:
        if k in damaged or len(history) < 3 or sorted(row[k] for row in history)[1] <= 1:
            continue
        damaged.add(k)
        UsdGeom.Imageable(env.stage.GetPrimAtPath(ROOT + "/Damage/" + k)).MakeVisible()
        if k == "key":
            path = ROOT + "/Fixture/Locator/CrossKey"
            UsdGeom.Imageable(env.stage.GetPrimAtPath(path)).MakeInvisible()
            UsdPhysics.CollisionAPI(env.stage.GetPrimAtPath(path+"Col")).GetCollisionEnabledAttr().Set(False)
        if k == "washer":
            crown = env.stage.GetPrimAtPath(ROOT + "/ClampBoss/Boss/Washer")
            UsdGeom.Imageable(crown).MakeInvisible()
            UsdPhysics.CollisionAPI(crown).GetCollisionEnabledAttr().Set(False)
        env.event("material_failure", component=k)
    return {"damaged": sorted(damaged)}


def extra_state(env):
    """30 Hz: clamp bolt angle; declared pad lock: released when the bolt is open >= 360 deg, re-engaged (at the pad's
    current position, keeping its spring force) when the bolt is back within 30 deg of its seat."""
    st = _state(env); a = bolt_angle(env); sp = env.spec; pd = sp["locator"]["pad"]
    s_ = pad_s(env)
    if st["locked"] and a >= BOLT_OPEN_DEG:
        _pad_drive(env.stage, pd["k_N_per_m"], 0.0, 500.0)
        st["locked"] = False; st["released_once"] = True
        env.event("pad_lock_released", bolt_deg=round(a, 1), pad_s_mm=round(1000 * s_, 3),
                  label="declared: clamp bolt open >= 1 turn -> the slot's pressure pad is free (spring-loaded)")
    elif (not st["locked"]) and st["released_once"] and a <= BOLT_TIGHT_DEG:
        f_spring = pd["k_N_per_m"] * (0.0 - s_)                  # the free spring's force at the moment of locking (kept)
        _pad_drive(env.stage, PAD_LOCK_K, s_ + f_spring / PAD_LOCK_K, PAD_LOCK_FMAX)
        ok, d = shim_seated_now(env)
        st["locked"] = True; st["n_lock"] += 1; st["lock_shim"] = {"seated": ok, **d, "t": round(float(env.world.current_time), 3)}
        env.event("pad_lock_engaged", bolt_deg=round(a, 1), pad_s_mm=round(1000 * s_, 3), pad_force_N=round(f_spring, 2),
                  label="declared: clamp bolt back at its seat -> the pad is locked at its current position")   # (no seated verdict: events reach dry-run reports)
    return {**fracture_state(env, st), "bolt_deg": round(a, 2), "bolt_raw_deg": round(st["acc"], 2), "bolt_max_deg": round(st["max"], 2), "pad_locked": bool(st["locked"]),
            "pad_released_once": bool(st["released_once"]), "pad_s_mm": round(1000 * s_, 4), "n_lock": st["n_lock"],
            "lock_shim_seated": (None if st["lock_shim"] is None else bool(st["lock_shim"]["seated"]))}


def hud(env):
    try:
        st = getattr(env, "_clampst", None)
        sp = env.spec; s = env.part_state("shim"); p = env.part_state("pin")
        Rs = _quat_R(s["quat_wxyz"]); sb = (np.array(s["pos"]) + Rs @ np.array([0, 0, -SHIM[2] / 2]))[2]
        Rp = _quat_R(p["quat_wxyz"]); pt = (np.array(p["pos"]) + Rp @ np.array([0, 0, PIN_L / 2]))[2]
        bh = ""
        if st is not None:
            a = bolt_sign(sp) * st["acc"]
            bh = (f"clamp bolt {a:+.0f}° ({sp['clamp']['thread_hand'][0].upper()}-hand; open ≥ 360°, tight ≤ 30°) · pad {'LOCKED' if st['locked'] else 'free'} · ")
        return (f"Measured: {bh}shim bottom {1000 * (sb - sp['locator']['slot_floor_z']):+.1f} mm above the slot floor (≤ 0.6) · "
                f"pin top {1000 * (pt - sp['boss']['cb_floor_z']):.2f} mm above the counterbore floor (12.0 ± 0.3)")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; o = {"objects": {}, "fixtures": {}}
    for k in PARTS:
        st_ = env.part_state(k)
        o["objects"][k] = {"pos": np.round(st_["pos"], 5).tolist(), "quat_wxyz": np.round(st_["quat_wxyz"], 5).tolist()}
    o["objects"]["shim"]["size_m"] = list(SHIM); o["objects"]["shim"]["note"] = "pos = centre; local x = length (50 mm), y = thickness (2.5 mm), z = height (26 mm)"
    o["objects"]["pin"]["size_m"] = [2 * PIN_R, PIN_L]; o["objects"]["pin"]["note"] = "pos = centre; local z = pin axis; 0.5 mm x 45 deg chamfer at both ends"
    lc = sp["locator"]; bo = sp["boss"]; ck = sp["clamp"]
    st = getattr(env, "_clampst", None)
    if st is not None:
        p, q = st["bolt"].get_world_pose(); p = np.asarray(p, float); q = np.asarray(q, float); turned = st["acc"]; locked = st["locked"]
    else:
        p = np.array([ck["axis_xy"][0], ck["axis_xy"][1], ck["head_top_z"]]); h_ = math.radians(ck["hex_yaw_deg"] / 2)
        q = np.array([math.cos(h_), 0, 0, math.sin(h_)]); turned = 0.0; locked = True
    o["fixtures"] = {
        "locator_slot": {"center_xy": [round(v, 5) for v in lc["center_xy"]], "long_axis": "world x", "length_m": lc["slot_length"],
                         "top_z": round(lc["top_z"], 5), "floor_z": round(lc["slot_floor_z"], 5),
                         "pressure_pad": ("locked" if locked else "free"),
                         "note": ("slot width ~3 mm (not reported exactly); a spring pressure pad in the -y slot wall (2-18 mm above the slot floor) clamps the shim. "
                                  "The pad is LOCKED by the clamp while the clamp bolt is at its seat (it does not yield); it is free (spring-loaded) while the clamp "
                                  "bolt is loosened >= 360 deg; turning the clamp bolt back to within 30 deg of its seat locks the pad again where it is")},
        "clamp_bolt": {"pocket_axis_xy": [round(x, 5) for x in ck["axis_xy"]], "pocket_rim_z": round(ck["rim_z"], 5),
                       "pocket_diameter_m": 2 * POCKET_R, "boss_outer_diameter_m": 2 * BOSS_R,
                       "inspection_slot_direction_deg": round(ck["slot_dir_deg"] % 360.0, 2),
                       "head_top_center_xyz": np.round(p, 5).tolist(), "head_quat_wxyz": np.round(q, 5).tolist(),
                       "hex_yaw_deg": round(_yaw(q), 2), "across_flats_m": BOLT_AF, "head_height_m": BOLT_HEAD_H,
                       "turned_deg": round(turned, 1),
                       "note": "13 mm hex head at the bottom of the pocket; two flats are perpendicular to the head's local x axis (hex_yaw_deg; repeats every 60 deg); "
                               "turned_deg = head rotation since the start, counter-clockwise seen from above positive; the thread hand "
                               "(right: loosens counter-clockwise, left: clockwise) is not reported; turned the tightening way the bolt is at its seat"},
        "dowel_bore": {"axis_xy": [round(v, 5) for v in bo["center_xy"]], "boss_top_z": round(bo["top_z"], 5), "counterbore_diameter_m": 2 * bo["cb_r"],
                       "bore_diameter_m": round(2 * bo["bore_r"], 5), "pin_target_protrusion_m": PIN_PROTRUSION,
                       "note": ("counterbore depth below the boss top 20-26 mm (not reported: find it by contact); the bore below it is deeper "
                                "than the pin needs (the pin does not bottom); spring pressure shoe in the bore wall 7-19 mm below the bore mouth")},
        "shim_stand_xy": [round(v, 5) for v in sp["shim"]["stand_xy"]], "pin_stand_xy": [round(v, 5) for v in sp["pin"]["stand_xy"]],
        "fixture_plate_top_z": PT, "worktop_z": BENCH_Z, "robot_base_xyz": sp["robot_base"],
        "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}
    return o


def pip_focus(env):
    lc = env.spec["locator"]; return np.array([lc["center_xy"][0] + 0.05, lc["center_xy"][1], lc["top_z"]])


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 46, "finger_width": 18, "finger_thickness": 15, "fingertip_below_flange": 112,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 4 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def _clamp_cam(spec):
    ck = spec["clamp"]; ax, ay = ck["axis_xy"]; a = math.radians(ck["slot_dir_deg"])
    return ((ax + 0.13 * math.cos(a), ay + 0.13 * math.sin(a), ck["head_top_z"] + 0.03), (ax, ay, ck["head_top_z"]))


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a setup bench would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "fixture": ((0.77, -0.37, 1.15), (0.53, -0.035, 0.93), 30.0),
        "slot": ((0.56, -0.21, 1.03), (0.47, -0.075, 0.92), 42.0),
        "bore": ((0.68, 0.20, 1.06), (0.585, 0.105, 0.91), 42.0),
        "clamp": ((0.72, 0.006, 0.935), (0.60, -0.05, 0.905), 38.0),     # level with the inspection slot of the clamp pocket
    }
