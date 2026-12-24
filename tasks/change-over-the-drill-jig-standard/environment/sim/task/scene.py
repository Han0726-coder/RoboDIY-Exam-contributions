"""Scene module of the RoboDIY Exam task change-over-the-drill-jig (long-running, hard).

A drill jig on a setup bench is changed over to another part. One clamp bolt at the bottom of a deep pocket holds two
things: the pressure pad in the slot of the locator block, and the drill bushing in its bore. The chain:
  clamp bolt open -> worn bushing out of its bore (into the scrap bin) -> new bushing pressed onto its shoulder -> ground
  shim pushed past the free pad to the slot floor -> clamp bolt back to its seat -> locating pin set to height.
The clamp bolt, the locator slot with its pad, the shim and the pin's bore are those of fixture-changeover-with-clamp-bolt;
the bushing bore's spring shoes are those of press-bearing-into-covered-housing; the worn bushing's breakable hold is that
of bushing-out-of-the-bore.

Coordinates: metres, Z up, robot base on the setup bench (top z = 0.86). Everything a part can touch is a PhysX
collider; room, machine and props are visual only.
Declared mechanisms (DECLARED_JOINTS):
  - /Mech/Pad: spring pressure pad in the shim slot (prismatic, preload hidden) + its clamp lock (the same drive switched
    to a stiff hold while the clamp bolt is tight);
  - /Mech/Plunger: spring pressure shoe in the locating pin's bore (prismatic, preload hidden);
  - /Mech/Clamp: clamp bolt thread (revolute, Coulomb friction torque, one-sided seat stop, thread hand hidden);
  - /Mech/BushShoe0-3: four spring shoes in the bushing bore (radial prismatic, preload hidden): the press fit. The worn
    bushing is worn 0.3 mm smaller in radius and slides between them;
  - /Mech/BushHold: what holds a bushing in the bore. press_fit: a breakable D6 joint that resists only lifting the worn
    bushing (gummed in; pull-out force hidden). clamp_*: the clamp's grip on a bushing, there only while the clamp is closed.
"""
import math

import numpy as np
from pxr import Gf, Usd, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

ROOT = S.ROOT                                 # every task prim lives under /World/Cell
TASK_ID = "change-over-the-drill-jig"
TITLE = "Drill jig changeover: bushing, shim, clamp and pin"
GOAL = ("Change over the drill jig: open the clamp bolt at the bottom of its pocket, pull the worn drill bushing out of its bore and drop it into "
        "the scrap bin, press the new bushing down onto its shoulder, push the ground shim down to the floor of its slot, tighten the clamp bolt "
        "back to its seat, and set the locating pin so that it stands 12 mm above the floor of its counterbore.")
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · slot pad, bore shoes, bolt thread, clamp grip = declared mechanisms"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 6 prints). Hidden: the clamp bolt's thread hand and torque, the bushing forces, the counterbore depth, the slot width."
BENCH_Z = 0.86
PLATE_T = 0.030
PT = BENCH_Z + PLATE_T          # jig plate top
PIN_PROTRUSION = 0.012          # pin top above the counterbore floor
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.42, 0.62, 1.38), (0.42, 0.06, 0.94), 26.0)
PIP_OFF = (0.20, 0.17, 0.12)
PIP_FOCAL = 40.0
IK_SMOOTH = True
FAST_CONTACTS = True                     # the default contact path reads every contact point in Python (20 times slower here)
PARTS = {"worn_bushing": ROOT + "/WornBushing", "new_bushing": ROOT + "/NewBushing", "shim": ROOT + "/Shim", "pin": ROOT + "/LocatingPin"}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Mech/Pad", ROOT + "/Mech/Plunger", ROOT + "/Mech/Clamp", ROOT + "/Mech/BushShoe", ROOT + "/Mech/BushHold"]
HDRI = S.SKIES + "/Indoor/ZetoCG_com_WarehouseInterior2b.hdr"
PIN_L, PIN_R, PIN_CH = 0.050, 0.0040, 0.0005
SHIM = (0.050, 0.0025, 0.026)   # x (length), y (thickness), z (height)
# ---- clamp bolt (the recessed-hex-bolt pocket geometry), linked by draw bars to the slot's pad and to the bushing bore
CMECH = ROOT + "/Mech/Clamp"
BOLT_AF, BOLT_HEAD_H, BOLT_HEAD_GAP = 0.013, 0.0055, 0.0010
BOSS_R, POCKET_R = 0.026, 0.014
RIM_ABOVE_PLATE = 0.075
SLOT_DIR_DEG, SLOT_HALF_DEG = 25.0, 18.75     # inspection slot in the boss wall, toward the main camera
BOLT_OPEN_DEG, BOLT_TIGHT_DEG = 360.0, 30.0
BOLT_DAMPING = 100.0
PAD_LOCK_K, PAD_LOCK_FMAX = 2.0e6, 4000.0      # locked pad: stiff position hold (N/m, N)
PAD_LOCK_ADVANCE = 0.0015                      # the clamp drives the locked pad 1.5 mm past its free stop into the slot
# ---- drill bushings: thin steel tubes at the bottom of a guide well. The well (23.8 mm) stops the closed fingertips
# (26 x 18 mm); the hole through a bushing (18.8 mm) is narrower than one fingertip
HOLD = ROOT + "/Mech/BushHold"
BUSH_RO, BUSH_RI, WORN_RO = 0.0113, 0.0094, 0.0110
WELL_R, BORE_R, THROUGH_R, BB_R = 0.0119, 0.01155, 0.0085, 0.030
STEEL = 7850.0
SHOE_Z0, SHOE_Z1 = 0.0012, 0.0045              # the shoes end this far above the shoulder and below the bore mouth
BIN = (0.120, 0.100, 0.050)
BIN_WALL, BIN_FLOOR = 0.004, 0.004


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(41000 + seed), drawn in this order."""
    rng = np.random.default_rng(41000 + int(seed))
    u = lambda a, b: float(rng.uniform(a, b))
    j = lambda s: u(-s, s)
    # ---- the locator block with the shim slot and the pad
    blk_c = [0.47 + j(0.012), -0.075 + j(0.010)]
    blk_top = PT + 0.040; slot_floor = blk_top - 0.030
    w, pad_N = u(0.0029, 0.0032), u(14.0, 20.0)
    # ---- the locating boss: counterbore of hidden depth, pin bore below it
    boss_c = [0.585 + j(0.012), 0.105 + j(0.010)]
    boss_top = PT + 0.045; cbd = u(0.020, 0.026); cbf = boss_top - cbd
    # ---- the bushing boss: guide well, a step, the bore, its shoulder
    bb_c = [0.46 + j(0.012), 0.200 + j(0.008)]
    bush_L = u(0.020, 0.024); well_d = u(0.032, 0.035); bb_top = PT + 0.066
    step_z = bb_top - well_d; shoulder_z = step_z - bush_L
    shoe_N, pull_N = u(48.0, 64.0), u(12.0, 20.0)
    m = lambda ro: round(STEEL * math.pi * (ro ** 2 - BUSH_RI ** 2) * bush_L, 5)
    # ---- the clamp bolt
    ax_, ay_ = 0.600 + j(0.008), -0.050 + j(0.006)
    rim = PT + RIM_ABOVE_PLATE; pdepth = u(0.055, 0.065); head_top = rim - pdepth; washer_t = 0.0016
    spec = {
        "task": TASK_ID, "seed": int(seed),
        "units": "m", "worktop_z": BENCH_Z, "robot_base": [0.0, 0.0, BENCH_Z + 0.012], "clear_top_z": PT + RIM_ABOVE_PLATE + 0.01,
        "plate": {"center_xy": [0.50, 0.05], "size": [0.40, 0.42, PLATE_T], "top_z": PT},
        "locator": {"center_xy": blk_c, "size": [0.090, 0.060, 0.040], "top_z": blk_top, "slot_width": w, "slot_length": 0.056, "slot_floor_z": slot_floor,
                    # the free pad's spring is stiff around its stop, so a seated shim is clamped with preload + 5 N
                    "pad": {"x_len": 0.038, "z0": slot_floor + 0.002, "z1": slot_floor + 0.018, "gap_at_stop": 0.00225, "preload_N": pad_N,
                            "k_N_per_m": round((pad_N + 5.0) / 0.00025, 1), "travel": 0.0025, "lock_advance": PAD_LOCK_ADVANCE}},
        "boss": {"center_xy": boss_c, "r": 0.025, "top_z": boss_top, "cb_r": 0.012, "cb_floor_z": cbf, "cb_depth": cbd, "bore_r": 0.0041, "mouth_chamfer": 0.0015,
                 "bore_depth": round(min(0.045, cbf - BENCH_Z - 0.004), 5),
                 "plunger": {"depth_below_mouth": 0.013, "shoe_h": 0.012, "shoe_w": 0.002, "shoe_t": 0.002, "protrusion": 0.0006,
                             "preload_N": u(12.0, 18.0), "k_N_per_m": 10000.0, "travel": 0.0025}},
        "bushing_boss": {"center_xy": bb_c, "r": BB_R, "top_z": bb_top, "well_r": WELL_R, "step_z": step_z, "bore_r": BORE_R, "shoulder_z": shoulder_z, "through_r": THROUGH_R,
                         "shoes": {"angles_deg": [45.0, 135.0, 225.0, 315.0], "preload_N": shoe_N, "k_N_per_m": 20000.0, "protrusion": 0.0004, "lead_deg": 15.0, "lead_depth": 0.0012,
                                   "width": 0.005, "thick": 0.003, "travel": 0.002, "mu": 0.30},
                         "pull_out_force_N": pull_N},
        "bushing": {"length": bush_L, "r_in": BUSH_RI, "r_out_new": BUSH_RO, "r_out_worn": WORN_RO, "mass_new": m(BUSH_RO), "mass_worn": m(WORN_RO), "mu": 0.5,
                    "stand_xy": [0.350 + j(0.008), 0.205 + j(0.008)]},
        "bin": {"center_xy": [0.45 + j(0.015), 0.370 + j(0.008)], "yaw_deg": j(8.0), "size": list(BIN), "wall": BIN_WALL, "floor_z": BENCH_Z + BIN_FLOOR},
        "shim": {"size": list(SHIM), "mass": 0.0255, "mu": 0.30, "stand_xy": [0.365 + j(0.008), -0.120 + j(0.008)], "yaw_deg": j(8.0)},
        "pin": {"d": 2 * PIN_R, "length": PIN_L, "chamfer": PIN_CH, "mass": 0.0197, "mu": 0.30, "stand_xy": [0.400 + j(0.008), 0.080 + j(0.008)],
                "stand_hole_r": 0.0042, "stand_well_r": 0.008, "stand_well_floor_z": PT + 0.030, "stand_top_z": PT + 0.0505, "target_protrusion": PIN_PROTRUSION},
        "clamp": {"axis_xy": [ax_, ay_], "boss_r": BOSS_R, "pocket_r": POCKET_R, "rim_z": rim, "pocket_depth_m": pdepth, "slot_dir_deg": SLOT_DIR_DEG, "slot_half_deg": SLOT_HALF_DEG,
                  "af_m": BOLT_AF, "head_h_m": BOLT_HEAD_H, "head_top_z": head_top, "hex_yaw_deg": u(0.0, 60.0), "washer_d_m": min(1.7 * BOLT_AF * 1000, 26.0) / 1000.0,
                  "washer_t_m": washer_t, "pocket_floor_z": head_top - BOLT_HEAD_H - BOLT_HEAD_GAP - washer_t, "mass_kg": 0.05, "mu": 0.4,
                  "thread_friction_torque_Nm": u(1.6, 3.0), "thread_hand": "left" if rng.random() < 0.5 else "right", "open_deg": BOLT_OPEN_DEG, "tight_deg": BOLT_TIGHT_DEG,
                  "draw_bars": [{"p0": [blk_c[0] + 0.045, blk_c[1]], "p1": [ax_, ay_], "w": 0.018, "h": 0.012}, {"p0": bb_c, "p1": [ax_, ay_], "w": 0.016, "h": 0.012}]},
        "station": {"center_xy": [0.12, -0.60], "top_z": BENCH_Z + 0.30, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["clamp.thread_hand", "clamp.thread_friction_torque_Nm", "locator.slot_width", "locator.pad.preload_N", "boss.cb_depth (counterbore depth)", "boss.plunger.preload_N",
                   "bushing_boss.pull_out_force_N (worn bushing)", "bushing_boss.shoes.preload_N (press-in force)"],
    }
    bar = spec["clamp"]["draw_bars"][1]; dx, dy = ax_ - bb_c[0], ay_ - bb_c[1]; dl = math.hypot(dx, dy)       # this bar ends in the bushing boss's wall
    bar["p0"] = [bb_c[0] + dx / dl * (BB_R - 0.003), bb_c[1] + dy / dl * (BB_R - 0.003)]
    spec["derived"] = {"shim_seated_bottom_z": slot_floor, "pin_mouth_z": cbf, "pin_seated_bottom_z": cbf - spec["boss"]["bore_depth"], "pin_target_top_z": cbf + PIN_PROTRUSION}
    return spec


def bolt_sign(spec):
    """+1: right-hand clamp bolt (loosens counter-clockwise from above = + head yaw), -1: left-hand."""
    return -1.0 if spec["clamp"]["thread_hand"] == "left" else 1.0


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [BENCH_Z, BENCH_Z + 0.70]}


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



def _covered(spec, x, y):
    """Is plate point (x, y) under a block, a stand or a draw bar (no tapped hole drawn there)?"""
    lx, ly = spec["locator"]["center_xy"]
    if abs(x - lx) < 0.055 and abs(y - ly) < 0.04: return True
    if any(math.hypot(x - c[0], y - c[1]) < 0.04 for c in (spec["boss"]["center_xy"], spec["bushing_boss"]["center_xy"], spec["clamp"]["axis_xy"],
                                                         spec["bushing"]["stand_xy"], spec["pin"]["stand_xy"], spec["shim"]["stand_xy"])): return True
    for b in spec["clamp"]["draw_bars"]:
        p0, p1 = np.array(b["p0"]), np.array(b["p1"]); d = p1 - p0
        t = min(1.0, max(0.0, float((np.array([x, y]) - p0) @ d / (d @ d))))
        if np.linalg.norm(p0 + t * d - [x, y]) < 0.016: return True
    return False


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
    x0, x1, y0, y1 = -0.30, 0.90, -0.48, 0.50
    ym = (y0 + y1) / 2
    A.box(ROOT + "/Bench/Top", ((x0 + x1) / 2, ym, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), beech, .003, .5)
    A.collider_box(ROOT + "/Bench/TopCol", ((x0 + x1) / 2, ym, BENCH_Z - 0.02), (x1 - x0, y1 - y0, 0.04), A.pmat("bench", .5, .45))
    for x in (x0 + 0.04, x1 - 0.04):
        for y in (y0 + 0.04, y1 - 0.04):
            A.box(ROOT + f"/Bench/Leg_{x:.2f}_{y:.2f}".replace(".", "p").replace("-", "m"), (x, y, (BENCH_Z - 0.04) / 2), (0.05, 0.05, BENCH_Z - 0.04), frame, .003)
    A.box(ROOT + "/Bench/Shelf", ((x0 + x1) / 2, ym, 0.18), (x1 - x0 - 0.08, y1 - y0 - 0.08, 0.02), frame, .002)
    A.box(ROOT + "/Bench/Riser", (0, 0, BENCH_Z + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    info["station"] = S.add_station(A, spec, floor_z=0.0, base_color=(.70, .72, .74), stripe=(.10, .35, .80), cabinet=True)
    info["fixture"] = add_fixture(A, spec)
    info["bushing_boss"] = add_bushing_boss(A, spec)
    info["clamp"] = add_clamp(A, spec)
    info["parts"] = add_parts(A, spec)
    info["bushings"] = add_bushings(A, spec)
    info["bin"] = add_bin(A, spec)
    return info


# ------------------------------------------------------------------------------------------------ bushing bore and bushings
def _radial_spring(A, path, base, link, base_pos, link_pos, ang_deg, travel, preload, k):
    """Prismatic joint along the radial unit vector (outward = retraction), joint frame rotated by ang about z.
    Drive: stiffness k, target -preload/k (inward, beyond the stop) -> force at the stop = preload."""
    j = UsdPhysics.PrismaticJoint.Define(A.stage, path)
    j.CreateBody0Rel().SetTargets([base]); j.CreateBody1Rel().SetTargets([link])
    j.CreateAxisAttr("X")
    q = Gf.Rotation(Gf.Vec3d(0, 0, 1), float(ang_deg)).GetQuat()
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, np.asarray(link_pos) - np.asarray(base_pos))))
    j.CreateLocalRot0Attr().Set(Gf.Quatf(float(q.GetReal()), *map(float, q.GetImaginary())))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0))   # link already rotated by ang
    j.CreateLowerLimitAttr(0.0); j.CreateUpperLimitAttr(float(travel))
    j.CreateCollisionEnabledAttr(False)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force"); d.CreateStiffnessAttr(float(k)); d.CreateDampingAttr(80.0)
    d.CreateTargetPositionAttr(float(-preload / k)); d.CreateMaxForceAttr(1000.0)


def _shoe(A, path, t2, w2, hh, lead, run, mat, pm):
    """A spring shoe: pressing face at x = -t2, at its top a lead-in `lead` deep and `run` long. One hull (a part sliding down
    caught on the seam of two), and a deep lead-in (PhysX's hull cooking dropped the edge below a 0.5 mm one, measured)."""
    pts = [[t2, y, z] for y in (-w2, w2) for z in (-hh, hh)] + [[-t2, y, z] for y in (-w2, w2) for z in (-hh, hh - run)] + [[-t2 + lead, y, hh] for y in (-w2, w2)]
    A.make_collider(A.hull(path, pts, mat), pm, .0003)


def _top_ring(A, path, r0, r1, z, mat, n=48):
    """Visual machined face: the flat ring r0..r1 at height z."""
    pts, faces = [], []
    for k in range(n):
        a = 2 * math.pi * k / n
        pts += [[r0 * math.cos(a), r0 * math.sin(a), z], [r1 * math.cos(a), r1 * math.sin(a), z]]
    for k in range(n):
        q = (k + 1) % n
        faces.append([2 * k, 2 * k + 1, 2 * q + 1, 2 * q])
    A.mesh(path, pts, faces, mat, 0.05)


def add_bushing_boss(A, spec):
    """Static boss: a guide well (23.8 mm) down to a small step, below it the bushing's clearance bore (23.1 mm) with four
    spring shoes, and the shoulder the bushing seats on; a smaller hole goes on below the shoulder."""
    b = spec["bushing_boss"]; sh = b["shoes"]; hx, hy = b["center_xy"]; R = b["r"]
    zs, zm, zt = b["shoulder_z"], b["step_z"], b["top_z"]
    oxide = A.mat("BlackOxide", (.07, .07, .08), .35, .7); ground = A.mat("GroundSteel", (.55, .56, .58), .25, 1.)
    pm = A.pmat("bushing_boss_steel", .30, .25); po = A.pmat("bore_oiled", .12, .10)
    P = ROOT + "/BushingBoss"; A.xform(P, (hx, hy, 0.0))
    _polyprism(A, P + "/Floor", _poly(R, 40), PT - 0.001, PT + 0.002, oxide, pm)
    S.ring_colliders(A, P + "/Below", (0, 0), b["through_r"], R, PT + 0.002, zs, pm, n=8, visual_mat=oxide)
    za, zb = zs + SHOE_Z0, zm - SHOE_Z1; ch = 0.002      # the step is a 2 mm long taper (PhysX thickens hulls under 1 mm)
    # few, wide sectors with a small contact offset: a bushing in the bore stays in contact with them all episode long (speed)
    # the bore wall: four seamless 56-degree strips from the shoulder to the step (a bushing caught on the seams of stacked
    # rings), and between them, above and below the shoes, pieces set back 0.4 mm; few, wide sectors for speed
    c = lambda r, d: (r * math.cos(math.radians(d)), r * math.sin(math.radians(d))); walls = []
    sector = lambda name, r, a, half, z0, z1: _polyprism(A, P + "/" + name, [c(r / math.cos(math.radians(half)), a - half)] + [c(R, a + half * q) for q in (-1, -.5, 0, .5, 1)] +
                                                         [c(r / math.cos(math.radians(half)), a + half)], z0, z1, oxide, po)
    for k in range(4):
        walls += [sector(f"Bore{k}", b["bore_r"], 90.0 * k, 28.0, zs, zm - ch), sector(f"Low{k}", b["bore_r"] + 0.0004, 90.0 * k + 45.0, 17.0, zs, za),
                  sector(f"High{k}", b["bore_r"] + 0.0004, 90.0 * k + 45.0, 17.0, zb, zm - ch)]
    walls += S.cone_ring_colliders(A, P + "/Step", (0, 0), b["bore_r"], b["well_r"], R, zm - ch, zm, po, n=12, visual_mat=oxide)
    for h in walls:
        PhysxSchema.PhysxCollisionAPI(h if isinstance(h, Usd.Prim) else h.GetPrim()).CreateContactOffsetAttr(0.0002)
    S.ring_colliders(A, P + "/Well", (0, 0), b["well_r"], R, zm, zt - 0.0015, pm, n=24, visual_mat=oxide)
    S.cone_ring_colliders(A, P + "/Mouth", (0, 0), b["well_r"], b["well_r"] + 0.0015, R, zt - 0.0015, zt, pm, n=36, visual_mat=oxide)
    _top_ring(A, P + "/TopFace", b["well_r"] + 0.0015, R, zt + 0.0002, ground)
    for i, ad in enumerate(sh["angles_deg"]):
        a = math.radians(ad); ur = np.array([math.cos(a), math.sin(a), 0.0]); zc, hh = (za + zb) / 2, (zb - za) / 2 - 0.0010
        base_pos = np.array([hx, hy, zc]) + 0.022 * ur
        link_pos = np.array([hx, hy, zc]) + (b["bore_r"] - sh["protrusion"] + sh["thick"] / 2) * ur
        M = ROOT + f"/Mech/BushShoe{i}"; base = _fixed_base_articulation(A, M, base_pos)
        S._rigid(A, M + "/Link", link_pos, ad, 0.01)
        lead = sh["lead_depth"]
        _shoe(A, M + "/Link/Face", sh["thick"] / 2, sh["width"] / 2, hh, lead, lead / math.tan(math.radians(sh["lead_deg"])), A.mat("ShoeBronze", (.62, .45, .22), .3, 1.),
              A.pmat("bush_shoe", sh["mu"], sh["mu"] - .05, "min"))
        _radial_spring(A, M + "/Spring", base, M + "/Link", base_pos, link_pos, ad, sh["travel"], sh["preload_N"], sh["k_N_per_m"])
    return {"boss": P}


def _bushing(A, name, xy, z, r_out, mass, mu, L, mat, bright):
    """A drill bushing: a steel tube as 24 convex sectors with one flat outer face each (PhysX's hull cooking flattened an arc
    of several facets, measured), its corners 0.05 mm proud and its flats 0.05 mm shy of r_out; 0.5 mm chamfers on its outer
    edges. Origin = centre of its underside."""
    P = PARTS[name]; prim = S._rigid(A, P, (xy[0], xy[1], z), 0.0, mass)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(1e-5, 1e-5, 1e-5))      # raised for solver stability
    rb = PhysxSchema.PhysxRigidBodyAPI(prim); rb.CreateEnableSpeculativeCCDAttr(True); rb.GetSolverPositionIterationCountAttr().Set(64)
    n, c = 24, 0.0005; half = math.pi / n; pm = A.pmat("bushing_steel", mu, mu - .1); ri = BUSH_RI / math.cos(half); ro = r_out + 0.00005
    for k in range(n):
        a = 2 * math.pi * k / n
        pts = [[r * math.cos(a + da), r * math.sin(a + da), zz] for da in (-half, half)
               for r, zz in ((ri, 0.0), (ri, L), (ro - c, 0.0), (ro, c), (ro, L - c), (ro - c, L))]
        A.make_collider(A.hull(P + f"/Seg{k:02d}", pts, mat), pm, .0003)
    _top_ring(A, P + "/Face", BUSH_RI + 0.0001, r_out - c, L + 0.00005, bright)


def _grip_joint(stage, path, part, pos, quat):
    """The clamp's grip: a bushing fixed to the world where it is."""
    j = UsdPhysics.FixedJoint.Define(stage, path); j.CreateBody1Rel().SetTargets([PARTS[part]])
    j.CreateLocalPos0Attr().Set(Gf.Vec3f(*map(float, pos))); j.CreateLocalRot0Attr().Set(Gf.Quatf(*map(float, quat)))
    j.CreateLocalPos1Attr().Set(Gf.Vec3f(0, 0, 0)); j.CreateLocalRot1Attr().Set(Gf.Quatf(1, 0, 0, 0)); j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)


def add_bushings(A, spec):
    """The worn bushing (dark) in the bore, held by its gummed-in fit and by the clamp's grip; the new one (brass-coloured) in its stand."""
    b = spec["bushing"]; bb = spec["bushing_boss"]; L = b["length"]; st = A.stage
    dark = A.mat("WornSteel", (.16, .11, .08), .6, .6); tin = A.mat("BushingTiN", (.83, .62, .20), .22, 1.)
    _bushing(A, "worn_bushing", bb["center_xy"], bb["shoulder_z"], WORN_RO, b["mass_worn"], b["mu"], L, dark, A.mat("WornFace", (.34, .24, .17), .5, .7))
    _bushing(A, "new_bushing", b["stand_xy"], PT + 0.0002, BUSH_RO, b["mass_new"], b["mu"], L, tin, A.mat("BushingFace", (.93, .76, .36), .18, 1.))
    PS = ROOT + "/Fixture/BushingStand"; A.xform(PS, (*b["stand_xy"], 0.0))
    S.ring_colliders(A, PS + "/Ring", (0, 0), 0.0125, 0.020, PT, PT + 0.008, A.pmat("fixture_steel", .30, .25), n=24, visual_mat=A.mat("StandBlue", (.10, .30, .62), .45, .3))
    UsdGeom.Scope.Define(st, HOLD)
    p0 = (*bb["center_xy"], bb["shoulder_z"])
    _grip_joint(st, HOLD + "/clamp_0", "worn_bushing", p0, (1.0, 0.0, 0.0, 0.0))
    # the worn bushing's gummed-in fit resists only lifting. It takes load once the clamp's grip is gone (0.4 mm of play)
    j = UsdPhysics.Joint.Define(st, HOLD + "/press_fit"); prim = j.GetPrim()
    j.CreateBody1Rel().SetTargets([PARTS["worn_bushing"]])
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-0.001); la.CreateHighAttr(0.0004)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, p0))); j.CreateLocalRot0Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(bb["pull_out_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {k: PARTS[k] for k in ("worn_bushing", "new_bushing")}


def add_bin(A, spec):
    """Red scrap bin (static) on the bench."""
    b = spec["bin"]; P = ROOT + "/ScrapBin"; A.xform(P, (*b["center_xy"], BENCH_Z), b["yaw_deg"])
    red = A.mat("BinRed", (.62, .07, .05), .5); pm = A.pmat("bin", .5, .45); X, Y, Z = b["size"]; w = b["wall"]
    for n, c, sz in [("Floor", (0, 0, BIN_FLOOR / 2), (X, Y, BIN_FLOOR)), ("WallYn", (0, -Y / 2 + w / 2, Z / 2), (X, w, Z)), ("WallYp", (0, Y / 2 - w / 2, Z / 2), (X, w, Z)),
                     ("WallXn", (-X / 2 + w / 2, 0, Z / 2), (w, Y - 2 * w, Z)), ("WallXp", (X / 2 - w / 2, 0, Z / 2), (w, Y - 2 * w, Z))]:
        A.box(P + "/" + n, c, sz, red, .0015); A.collider_box(P + "/Col" + n, c, sz, pm)
    return P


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
    for i in range(7):                       # tapped-hole grid (visual)
        for k in range(6):
            xx, yy = X0 + 0.03 + i * 0.056, Y0 + 0.03 + k * 0.072
            if _covered(spec, xx, yy): continue
            A.prism(ROOT + f"/Fixture/Tap{i}_{k}", (xx, yy, PT + 0.0002), 0.004, 0.0006, A.mat("TapDark", (.12, .12, .13), .6), 16)
    # ---------------- locator block with the shim slot (along local x) and the spring pressure pad
    lc = spec["locator"]; cx, cy = lc["center_xy"]; bxs, bys, bzs = lc["size"]; w = lc["slot_width"]; Ls = lc["slot_length"]
    top = lc["top_z"]; fl = lc["slot_floor_z"]; pd = lc["pad"]
    P = ROOT + "/Fixture/Locator"
    A.xform(P, (cx, cy, 0.0))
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
    # the wall opposite the shoe is one seamless strip down to the bore floor, and the shoe's channel stays open below it: the
    # pin's edge caught on every seam and ledge there (measured)
    top = bo["cb_floor_z"] - bo["mouth_chamfer"]
    S.ring_colliders(A, PB + "/Bore", (0, 0), bo["bore_r"], bo["r"], zb, top, pm, n=36, skip=win, visual_mat=oxide)
    S.ring_colliders(A, PB + "/BoreHigh", (0, 0), bo["bore_r"], bo["r"], pz + hh + 0.0005, top, pm, n=36, skip=lambda a: not win(a), visual_mat=oxide)
    S.cone_ring_colliders(A, PB + "/BoreMouth", (0, 0), bo["bore_r"], bo["bore_r"] + bo["mouth_chamfer"], bo["r"], bo["cb_floor_z"] - bo["mouth_chamfer"], bo["cb_floor_z"], pm, n=36, visual_mat=oxide)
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
    # spring pressure shoe in the bore wall (+x): flat face along the pin, a gentle lead-in at its top (on a 45-degree one
    # the pin jammed under 100 N and leaned the gauge 3 mm aside, measured)
    pbase = _fixed_base_articulation(A, ROOT + "/Mech/Plunger", (bx + 0.012, by, pz))
    shoe_pos = (bx + bo["bore_r"] - pl["protrusion"] + pl["shoe_t"] / 2, by, pz)
    PBL = ROOT + "/Mech/Plunger/Shoe"
    S._rigid(A, PBL, shoe_pos, 0.0, 0.004)
    _shoe(A, PBL + "/Face", pl["shoe_t"] / 2, pl["shoe_w"] / 2, hh, 0.0014, 0.0045, A.mat("ShoeBrass", (.62, .48, .22), .3, 1.), A.pmat("shoe", .30, .25))
    _spring_slider(A, ROOT + "/Mech/Plunger/Spring", pbase, PBL, (1, 0), pl["travel"], pl["preload_N"], pl["k_N_per_m"], shoe_pos)
    out["boss"] = PB; out["shoe"] = PBL
    # ---------------- part stands (static): shim stand with a 3.6 mm slot; pin stand: the pin stands in a guide hole at the
    # bottom of a narrow well, its top level with the stand's top (only thin prongs fit between pin and well)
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
    S.ring_colliders(A, PP + "/Guide", (0, 0), pn["stand_hole_r"], 0.016, PT, pn["stand_well_floor_z"], pm, n=24, visual_mat=blue)
    S.ring_colliders(A, PP + "/Well", (0, 0), pn["stand_well_r"], 0.016, pn["stand_well_floor_z"], pn["stand_top_z"], pm, n=24, visual_mat=blue)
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
    zinc = A.mat("BoltZinc", (.72, .72, .70), .28, 1.0)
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
    # draw bars from the clamp boss to the locator and to the bushing boss (the clamp's wedge rods; static) + a yellow tag
    for i, db in enumerate(ck["draw_bars"]):
        p0 = np.array(db["p0"], float); p1 = np.array(db["p1"], float); dv = p1 - p0; L_ = float(np.linalg.norm(dv))
        u_ = dv / L_; n_ = np.array([-u_[1], u_[0]]) * db["w"] / 2; e_ = p0 + u_ * (L_ - BOSS_R + 0.002)
        bar = [[*(q_), z_] for q_ in (p0 - n_, p0 + n_, e_ + n_, e_ - n_) for z_ in (PT, PT + db["h"])]
        A.make_collider(A.hull(P + f"/DrawBar{i}", bar, oxide), pm, .0005)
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
    h = A.hull(PS + "/Body", pts, steel)
    A.make_collider(h, A.pmat("shim", sh["mu"], sh["mu"] - .05), .0004)
    A.box(PS + "/Etch", (0.010, -Ty / 2 - 0.00005, 0.004), (0.016, 0.0001, 0.004), A.mat("Etch", (.35, .35, .36), .5, .8), .00002)
    pn = spec["pin"]; qx, qy = pn["stand_xy"]
    PP = PARTS["pin"]
    S._rigid(A, PP, (qx, qy, PT + 0.0005 + PIN_L / 2), 0.0, pn["mass"])
    PhysxSchema.PhysxRigidBodyAPI(A.stage.GetPrimAtPath(PP)).CreateEnableSpeculativeCCDAttr(True)
    # two hulls of 60 vertices, joined 9 mm below the top (that seam never reaches the shoe). PhysX cooks a hull down to 64
    # vertices (as one hull of 128 the pin came out 0.3 mm thin on one side) and thickens one under 1 mm (both measured)
    n = 20; H = PIN_L / 2; seam = H - 0.009; steel = A.mat("PinSteel", (.78, .79, .81), .18, 1.); pm = A.pmat("pin", pn["mu"], pn["mu"] - .05)
    ring = lambda z, r: [[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n), z] for k in range(n)]
    for nme, pts in (("Lower", ring(-H, PIN_R - PIN_CH) + ring(-H + PIN_CH, PIN_R) + ring(seam, PIN_R)), ("Upper", ring(seam, PIN_R) + ring(H - PIN_CH, PIN_R) + ring(H, PIN_R - PIN_CH))):
        A.make_collider(A.hull(PP + "/" + nme, pts, steel), pm, .0004)
    return {"shim": PS, "pin": PP}


def add_lights(A, spec):
    rects = [("PanelA", (-0.3, 0.0, 2.9), (1.2, 0.6), 1600., 6200.), ("PanelB", (0.9, 0.0, 2.9), (1.2, 0.6), 1600., 6200.),
             ("KeyFront", (2.0, 0.9, 1.9), (1.2, 0.9), 700., 5600.), ("FillRight", (1.2, -1.6, 1.6), (0.9, 0.7), 350., 6500.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.95), dome=(HDRI, 600., 200.))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Mech/Clamp/Bolt" in p: return "clamp_bolt"
    if "/Mech/Clamp" in p or "/ClampBoss" in p: return "clamp_boss"
    if "/BushingBoss" in p or "/Mech/BushShoe" in p: return "bushing_boss"
    if "/Fixture/Locator" in p or "/Mech/Pad" in p: return "locator"
    if "/Fixture/Boss" in p or "/Mech/Plunger" in p: return "pin_boss"
    if "Stand" in p and "/Fixture/" in p: return "stand"
    if "/Fixture/" in p: return "plate"
    if "/ScrapBin" in p: return "scrap_bin"
    if "/Bench/" in p: return "bench"
    return None


def _quat_R(q):
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _yaw(q):
    w, x, y, z = q
    return math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def _tilt(R):
    return math.degrees(math.acos(max(-1., min(1., R[2, 2]))))


def _state(env):
    st = getattr(env, "_clampst", None)
    if st is None:
        from isaacsim.core.prims import SingleRigidPrim
        bh = SingleRigidPrim(prim_path=CMECH + "/Bolt", name="clamp_bolt"); bh.initialize()
        ph = SingleRigidPrim(prim_path=ROOT + "/Mech/Pad/Link", name="clamp_pad"); ph.initialize()
        lc = env.spec["locator"]
        pad_y0 = lc["center_xy"][1] + lc["slot_width"] / 2 - lc["pad"]["gap_at_stop"] - 0.00125      # pad origin at its free stop (s = 0)
        st = env._clampst = {"bolt": bh, "pad": ph, "pad_y0": float(pad_y0), "prev": _yaw(np.asarray(bh.get_world_pose()[1], float)), "acc": 0.0, "max": 0.0,
                             "locked": True, "released_once": False, "n_lock": 0, "lock": None, "grip": HOLD + "/clamp_0", "freed": False}
    return st


def shim_seated_now(env):
    """Same test as the verifier's shim_seated (bottom within 0.6 mm of the slot floor, inside the slot, tilt < 3 deg)."""
    lc = env.spec["locator"]; Lx, Ty, Hz = SHIM; s = env.part_state("shim"); p = np.array(s["pos"]); Rm = _quat_R(s["quat_wxyz"])
    corners = [p + Rm @ np.array([sx * Lx / 2, sy * Ty / 2, -Hz / 2]) for sx in (-1, 1) for sy in (-1, 1)]
    dz = (min(c[2] for c in corners) - lc["slot_floor_z"]) * 1000; cx, cy = lc["center_xy"]
    inside = all(abs(c[0] - cx) <= lc["slot_length"] / 2 + 1e-4 and abs(c[1] - cy) <= lc["slot_width"] / 2 + 3e-4 for c in corners)
    return bool(-1.0 <= dz <= 0.6 and inside and _tilt(Rm) < 3.0)


def bushing_place(env, name):
    """(underside above the shoulder mm, axis offset at the underside mm, tilt deg) of a bushing."""
    bb = env.spec["bushing_boss"]; s = env.part_state(name); p = s["pos"]
    return 1000 * (p[2] - bb["shoulder_z"]), 1000 * math.hypot(p[0] - bb["center_xy"][0], p[1] - bb["center_xy"][1]), _tilt(_quat_R(s["quat_wxyz"]))


def bushing_seated_now(env):
    """Same test as the verifier's new_bushing_seated (underside within 0.3 mm of the shoulder, axis within 0.5 mm, tilt < 1.5 deg)."""
    dz, lat, tilt = bushing_place(env, "new_bushing")
    return bool(abs(dz) <= 0.3 and lat <= 0.5 and tilt < 1.5)


def bolt_angle(env):
    """Clamp bolt loosening (deg, hand-aware: >= 360 = open, <= 30 = at its seat); st["acc"] = raw head rotation
    (counter-clockwise from above positive), which is what observe() reports."""
    st = _state(env); y = _yaw(np.asarray(st["bolt"].get_world_pose()[1], float))
    st["acc"] += (y - st["prev"] + 180.0) % 360.0 - 180.0; st["prev"] = y
    a = bolt_sign(env.spec) * st["acc"]; st["max"] = max(st["max"], a)
    return a


def _grip(env, on):
    """The clamp's grip on a bushing in the bore: a declared joint to the world that is there only while the clamp is closed."""
    st = _state(env)
    if not on:
        if st["grip"]: UsdPhysics.Joint(env.stage.GetPrimAtPath(st["grip"])).GetJointEnabledAttr().Set(False)
        st["grip"] = None
        return None
    L = 1000 * env.spec["bushing"]["length"]
    for name in ("new_bushing", "worn_bushing"):
        dz, lat, _ = bushing_place(env, name)
        if dz < 0.7 * L and lat < 2.0:
            s = env.part_state(name); path = f"{HOLD}/clamp_{st['n_lock']}"
            _grip_joint(env.stage, path, name, s["pos"], s["quat_wxyz"])
            st["grip"] = path
            return name
    return None


def extra_state(env):
    """30 Hz: clamp bolt angle; the declared clamp: open (bolt loosened >= 360 deg) the slot's pad is spring-loaded and the
    bushing is no longer gripped; closed again (bolt within 30 deg of its seat) the pad is locked at its current position
    (keeping its spring force) and the bushing in the bore is gripped where it is."""
    st = _state(env); a = bolt_angle(env); pd = env.spec["locator"]["pad"]
    s_ = float(np.asarray(st["pad"].get_world_pose()[0], float)[1]) - st["pad_y0"]
    if st["locked"] and a >= BOLT_OPEN_DEG:
        _pad_drive(env.stage, pd["k_N_per_m"], 0.0, 500.0); _grip(env, False)
        st["locked"] = False; st["released_once"] = True
        env.event("clamp_released", bolt_deg=round(a, 1), pad_s_mm=round(1000 * s_, 3), label="declared: clamp bolt open >= 1 turn -> the pad is free, the bushing is no longer gripped")
    elif not st["locked"] and a <= BOLT_TIGHT_DEG:
        f_spring = pd["k_N_per_m"] * (0.0 - s_)                  # the free spring's force at the moment of locking (kept)
        _pad_drive(env.stage, PAD_LOCK_K, s_ + f_spring / PAD_LOCK_K, PAD_LOCK_FMAX)
        st["locked"] = True; st["n_lock"] += 1; st["lock"] = (shim_seated_now(env), bushing_seated_now(env))
        env.event("clamp_engaged", bolt_deg=round(a, 1), pad_s_mm=round(1000 * s_, 3), pad_force_N=round(f_spring, 2), grips=_grip(env, True),
                  label="declared: clamp bolt back at its seat -> the pad is locked and the bushing in the bore is gripped")   # (no seated verdict: events reach dry-run reports)
    up = bushing_place(env, "worn_bushing")[0]
    if not st["freed"] and up > 0.9:
        st["freed"] = True; env.event("worn_bushing_let_go", up_mm=round(up, 2), label="declared: the worn bushing's fit let go")
    lk = st["lock"]
    return {"bolt_deg": round(a, 2), "bolt_raw_deg": round(st["acc"], 2), "bolt_max_deg": round(st["max"], 2), "clamp_closed": bool(st["locked"]), "clamp_opened_once": bool(st["released_once"]),
            "pad_s_mm": round(1000 * s_, 4), "n_lock": st["n_lock"], "lock_shim_seated": None if lk is None else lk[0], "lock_bushing_seated": None if lk is None else lk[1]}


def hud(env):
    try:
        sp = env.spec; st = env._clampst; s = env.part_state("shim"); p = env.part_state("pin")
        sb = (np.array(s["pos"]) + _quat_R(s["quat_wxyz"]) @ np.array([0, 0, -SHIM[2] / 2]))[2]; pt = (np.array(p["pos"]) + _quat_R(p["quat_wxyz"]) @ np.array([0, 0, PIN_L / 2]))[2]
        return (f"Measured: clamp bolt {bolt_sign(sp) * st['acc']:+.0f}° ({sp['clamp']['thread_hand'][0].upper()}-hand; open ≥ 360°, closed ≤ 30°) · new bushing "
                f"{bushing_place(env, 'new_bushing')[0]:+.1f} mm above its shoulder (± 0.3) · shim {1000 * (sb - sp['locator']['slot_floor_z']):+.1f} mm above the slot floor (≤ 0.6) · "
                f"pin {1000 * (pt - sp['boss']['cb_floor_z']):.2f} mm above the counterbore floor (12.0 ± 0.3)")
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; objs = {}
    for k in PARTS:
        s = env.part_state(k); objs[k] = {"pos": np.round(s["pos"], 5).tolist(), "quat_wxyz": np.round(s["quat_wxyz"], 5).tolist()}
    b = sp["bushing"]
    for k, ro in (("worn_bushing", WORN_RO), ("new_bushing", BUSH_RO)):
        objs[k].update(outer_diameter_m=2 * ro, inner_diameter_m=2 * BUSH_RI, length_m=round(b["length"], 5), note="pos = centre of the underside; local z = axis; a steel tube")
    objs["shim"].update(size_m=list(SHIM), note="pos = centre; local x = length (50 mm), y = thickness (2.5 mm), z = height (26 mm)")
    objs["pin"].update(size_m=[2 * PIN_R, PIN_L], note="pos = centre; local z = pin axis; 0.5 mm x 45 deg chamfer at both ends")
    lc = sp["locator"]; bo = sp["boss"]; ck = sp["clamp"]; bb = sp["bushing_boss"]; bn = sp["bin"]
    st = getattr(env, "_clampst", None)
    if st is not None:
        p, q = (np.asarray(v, float) for v in st["bolt"].get_world_pose()); turned = st["acc"]; closed = st["locked"]
    else:
        p = np.array([*ck["axis_xy"], ck["head_top_z"]]); h_ = math.radians(ck["hex_yaw_deg"] / 2); q = np.array([math.cos(h_), 0, 0, math.sin(h_)]); turned = 0.0; closed = True
    r5 = lambda v: [round(float(x), 5) for x in v]
    return {"objects": objs, "fixtures": {
        "clamp_bolt": {"pocket_axis_xy": r5(ck["axis_xy"]), "pocket_rim_z": round(ck["rim_z"], 5), "pocket_diameter_m": 2 * POCKET_R, "boss_outer_diameter_m": 2 * BOSS_R,
                       "inspection_slot_direction_deg": ck["slot_dir_deg"], "head_top_center_xyz": r5(p), "head_quat_wxyz": r5(q), "hex_yaw_deg": round(_yaw(q), 2),
                       "across_flats_m": BOLT_AF, "head_height_m": BOLT_HEAD_H, "turned_deg": round(turned, 1), "clamp": "closed" if closed else "open",
                       "note": "13 mm hex head at the bottom of the pocket; two flats are perpendicular to the head's local x axis (hex_yaw_deg; repeats every 60 deg); turned_deg = head rotation since "
                               "the start, counter-clockwise seen from above positive; the thread hand (right: loosens counter-clockwise, left: clockwise) is not reported; the clamp opens when the "
                               "bolt is loosened >= 360 deg and closes when it is turned back to within 30 deg of its seat"},
        "bushing_boss": {"axis_xy": r5(bb["center_xy"]), "top_z": round(bb["top_z"], 5), "well_diameter_m": 2 * WELL_R, "outer_diameter_m": 2 * BB_R,
                         "note": "the worn bushing sits on the shoulder of a bore at the bottom of the guide well, its top level with the step round the bore's mouth; four spring shoes in the bore wall grip a new bushing from about "
                                 "4.5 mm below the bore's mouth down, so it has to be pressed; the clamp grips the bushing in the bore while it is closed"},
        "locator_slot": {"center_xy": r5(lc["center_xy"]), "long_axis": "world x", "length_m": lc["slot_length"], "top_z": round(lc["top_z"], 5), "floor_z": round(lc["slot_floor_z"], 5),
                         "note": "slot width ~3 mm (not reported exactly); a pressure pad in the -y slot wall (2-18 mm above the slot floor): locked while the clamp is closed, spring-loaded while it is open"},
        "pin_bore": {"axis_xy": r5(bo["center_xy"]), "boss_top_z": round(bo["top_z"], 5), "counterbore_diameter_m": 2 * bo["cb_r"], "bore_diameter_m": round(2 * bo["bore_r"], 5),
                     "pin_target_protrusion_m": PIN_PROTRUSION,
                     "note": "counterbore depth 20-26 mm (not reported: find it by contact); the bore is deeper than the pin needs; a spring shoe in the bore wall 7-19 mm below the bore mouth"},
        "scrap_bin": {"center_xy": r5(bn["center_xy"]), "yaw_deg": round(bn["yaw_deg"], 3), "outer_size_m": list(BIN), "wall_m": BIN_WALL, "floor_z": bn["floor_z"]},
        "shim_stand_xy": r5(sp["shim"]["stand_xy"]), "bushing_stand_xy": r5(b["stand_xy"]),
        "pin_stand": {"xy": r5(sp["pin"]["stand_xy"]), "top_z": sp["pin"]["stand_top_z"], "well_diameter_m": 2 * sp["pin"]["stand_well_r"], "well_floor_z": sp["pin"]["stand_well_floor_z"]},
        "jig_plate_top_z": PT, "worktop_z": BENCH_Z, "robot_base_xyz": sp["robot_base"], "tool_station_center_xy": sp["station"]["center_xy"], "tool_station_top_z": sp["station"]["top_z"]}}


def pip_focus(env):
    return env.tcp()


def public_inventory(open_set=True):
    return [
        {"id": "T00", "form": "parallel two-finger gripper (the robot's native Franka Hand fingers)",
         "mount": "Franka Hand finger carriages (actuated)",
         "geometry_mm": {"finger_length_below_hand_face": 47, "finger_width": 26, "fingertip_thickness": 9, "fingertip_below_flange": 113,
                         "hand_body_mm": "about 200 x 63, its lower face 66 mm below the wrist flange"},
         "stroke_mm": [0, 80], "pad_material": "hard polymer pads", "friction_mu": 0.5, "mass_kg": 0.0, "grip_force_limit_N": 70,
         "payload_kg": 3.0,
         "notes": "default end effector at episode start; the jaw drive pushes with up to its force limit in either direction (closing or opening)"},
        {"id": "printer", "form": "3D printer at the tool station: request_tool('D:<name>') prints your design designs/<name>/ "
                                  "(once per design, 60 s charged to the episode clock, at most 6 prints per episode) and mounts it",
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames)"},
    ]


def CAMERAS(spec):
    """The cell's fixed cameras (640 x 480, RGB + depth), mounted where a setup bench would have them; they do not follow
    the seed. The wrist camera on the hand is added by the platform."""
    return {
        "overview": MAIN_CAM,
        "jig": ((0.80, -0.38, 1.22), (0.50, 0.03, 0.93), 28.0),
        "slot": ((0.56, -0.21, 1.03), (0.47, -0.075, 0.92), 42.0),
        "pin_bore": ((0.68, 0.20, 1.06), (0.585, 0.105, 0.91), 42.0),
        "clamp": ((0.72, 0.006, 0.935), (0.60, -0.05, 0.905), 38.0),     # level with the inspection slot of the clamp pocket
        "bushing": ((0.52, 0.24, 1.22), (0.46, 0.200, 0.94), 42.0),      # steeply from above, down the bushing boss's guide well
        "stands": ((0.24, 0.40, 1.12), (0.385, 0.16, 0.91), 34.0),
        "scrap_bin": ((0.62, 0.52, 1.16), (0.45, 0.37, 0.88), 34.0),
    }
