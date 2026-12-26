"""Scene module of the RoboDIY Exam task coverslip-off-the-slide.

Lift the coverslip off the microscope slide without breaking it, and lay it flat on the lens tissue.

A molecular-biology lab. On an epoxy bench, a microscope slide (75 x 25 x 1.0 mm glass) is clamped in a slide holder;
a square glass coverslip (22 x 22 mm, 0.5 mm thick) lies on it, stuck by a thin film of water. Next to it lies a sheet
of blue lens tissue. The coverslip cannot be pinched: the stock fingers can only squeeze its 0.5 mm edges; closed all the
way they push with far more than the glass takes, and with less they slip off the wet glass (COVER_MU). How hard the water film holds it is hidden.

Coordinates: metres, Z up; bench top z = 0.80, robot base on a riser plate at z = 0.812. Everything a part can touch is
a real PhysX collider (bench, slide holder, slide, coverslip, tissue); the lab around is visual only. The slide and its
holder are static (clamped); the slide and the tissue give a little under a push (_soft); the coverslip is a free rigid
body (its mass raised to 2 g and its inertia to 2e-7 kg m2 for solver stability), sealable for a suction cup.

Declared mechanism (DECLARED_JOINTS: /World/Cell/Retention/): the water film is a breakable D6 joint between the world
(the slide is static) and the coverslip that resists only lifting off (transZ limit 0 upwards, none downwards; the coverslip may
slide sideways on the slide); PhysX breaks it when the lift exceeds the hidden force (0.4-1.2 N).
"""
import math

import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, PhysxSchema

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "coverslip-off-the-slide"
TITLE = "Lift the coverslip off the slide"
GOAL = "Lift the coverslip off the microscope slide without breaking it, and lay it flat on the lens tissue."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell
SEED_BASE = 26000
FOOTER = "Tool change and 3D print = assumed black-box service (print time charged) · water film = declared breakable joint (lift-off force hidden)"
INTRO_LINE = "Open set: stock fingers + 3D printer (≤ 3 prints). Hidden: how hard the water film holds the coverslip."
BENCH_Z = 0.80
BT = BENCH_Z
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.20, -0.85, 1.40), (0.42, 0.0, 0.84), 30.0)
PIP_OFF = (0.12, -0.16, 0.10)
PIP_FOCAL = 50.0
PARTS = {"coverslip": ROOT + "/Coverslip"}
SEALABLE = {"coverslip": True}
DECLARED_JOINTS = [ROOT + "/Retention/"]
FILM_J = ROOT + "/Retention/water_film"
HDRI = S.SKIES + "/Indoor/surgery_4k.hdr"
FAST_CONTACTS = True

HOLDER = (0.110, 0.050, 0.008)                # slide holder block: x, y, height (the slide lies in a 1 mm recess)
SLIDE = (0.075, 0.025, 0.0010)                # microscope slide (glass)
COVER = (0.022, 0.022, 0.0005)                # coverslip
COVER_MASS, COVER_I = 0.002, 2e-7
COVER_MU = 0.05                               # wet glass: a grip on its edges within MAX_FORCE_N lifts 0.2 N, half of the weakest film
TISSUE = (0.110, 0.110, 0.0008)               # lens tissue sheet
MAX_FORCE_N = 4.0                             # the glass breaks above this push (median over 0.1 s)
SOFT_SLIDE, SOFT_TISSUE = (1000.0, 15.0), (1500.0, 5.0)       # the give of both, per contact point: N/m, N s/m
DEEP = 0.008                                  # their colliders reach this far down: a hard push drives the coverslip through thin ones


def _rot(yaw_deg, x, y):
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    return c * x - s * y, s * x + c * y


def make_spec(seed, variant=None):
    """The scene of a seed: every value below comes from np.random.default_rng(SEED_BASE + seed), drawn in this order."""
    rng = np.random.default_rng(SEED_BASE + int(seed))
    j = lambda s: float(rng.uniform(-s, s))   # noqa: E731
    hx, hy, hyaw = 0.46 + j(0.020), 0.08 + j(0.030), j(15.0)
    off = j(0.018)                            # the coverslip's place along the slide
    cyaw = j(8.0)                             # and its turn on it
    tx, ty = 0.40 + j(0.020), -0.22 + j(0.030)
    stick_N = float(rng.uniform(0.4, 1.2))    # hidden
    r5 = lambda v: [round(float(x), 5) for x in v]   # noqa: E731
    slide_top = BT + HOLDER[2]
    ox, oy = _rot(hyaw, off, 0.0)
    spec = {
        "seed": int(seed), "task": TASK_ID, "units": "m", "worktop_z": BT, "robot_base": [0.0, 0.0, BT + 0.012],
        "clear_top_z": slide_top + 0.05,
        "holder": {"center_xy": r5([hx, hy]), "yaw_deg": round(hyaw, 3), "size": list(HOLDER), "top_z": round(BT + HOLDER[2], 5)},
        "slide": {"size": list(SLIDE), "top_z": round(slide_top, 5)},
        "coverslip": {"size": list(COVER), "mass": COVER_MASS, "center_xy": r5([hx + ox, hy + oy]), "yaw_deg": round(hyaw + cyaw, 3),
                      "bottom_z": round(slide_top, 5), "mu": COVER_MU, "lift_off_force_N": round(stick_N, 4), "max_force_N": MAX_FORCE_N},
        "tissue": {"center_xy": r5([tx, ty]), "size": list(TISSUE), "top_z": round(BT + TISSUE[2], 5)},
        "station": {"center_xy": [-0.02, -0.60], "top_z": BT + 0.32, "opening": [0.25, 0.15], "depth": 0.27},
        "hidden": ["coverslip.lift_off_force_N (how hard the water film holds the coverslip)"],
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
def _soft(pm, k):
    """Lets a static surface give a little (about 0.2 mm per newton under the coverslip, which rests on 4 points): on a
    rigid one a guarded landing at the arm's slowest speed pushes with up to 9 N before the guard, asked 30 times a second,
    can stop it."""
    m = PhysxSchema.PhysxMaterialAPI.Apply(pm.GetPrim())
    m.CreateCompliantContactStiffnessAttr(k[0]); m.CreateCompliantContactDampingAttr(k[1])
    return pm


def add_task(A, spec):
    h = spec["holder"]; hx, hy = h["center_xy"]; yaw = h["yaw_deg"]
    black = A.mat("HolderBlack", (.05, .05, .06), .5)
    glass = A.mat("SlideGlass", (.86, .92, .94), .05, opacity=0.45)
    frost = A.mat("SlideFrost", (.92, .92, .90), .8)
    steel = A.mat("ClipSteel", (.70, .72, .74), .3, .9)
    pm_h = A.pmat("holder_abs", .5, .45); pm_g = _soft(A.pmat("slide_glass", .6, .5), SOFT_SLIDE)
    PH = ROOT + "/Holder"
    A.xform(PH, (hx, hy, BT), yaw)
    hz = HOLDER[2] - SLIDE[2]
    A.box(PH + "/Block", (0, 0, hz / 2), (HOLDER[0], HOLDER[1], hz), black, .002)
    A.collider_box(PH + "/BlockCol", (0, 0, hz / 2), (HOLDER[0], HOLDER[1], hz), pm_h)
    PS = ROOT + "/Slide"
    A.xform(PS, (hx, hy, BT + hz), yaw)
    A.box(PS + "/Glass", (0, 0, SLIDE[2] / 2), SLIDE, glass, .0002)
    # the frosted end lies just under the slide's face: on top of it, it would hide the sample and the coverslip's outline
    A.box(PS + "/Frost", (-SLIDE[0] / 2 + 0.011, 0, SLIDE[2] - 0.0001), (0.020, SLIDE[1] - 0.001, 0.0001), frost, .00005)
    A.collider_box(PS + "/GlassCol", (0, 0, SLIDE[2] - DEEP / 2), (SLIDE[0], SLIDE[1], DEEP), pm_g, .0002)
    for s in (-1, 1):                                               # the two spring clips on the slide's ends
        c = (s * (SLIDE[0] / 2 - 0.004), 0, SLIDE[2] + 0.0006); sz = (0.006, 0.032, 0.0012)
        A.box(PS + f"/Clip{'N' if s < 0 else 'P'}", c, sz, steel, .0003)
        A.collider_box(PS + f"/Clip{'N' if s < 0 else 'P'}Col", c, sz, pm_h, .0002)
    # the coverslip: a free body on the slide, stuck by the declared water film (post_build)
    c = spec["coverslip"]; cx, cy = c["center_xy"]
    prim = S.rigid(A, PARTS["coverslip"], (cx, cy, c["bottom_z"]), c["yaw_deg"], COVER_MASS)
    UsdPhysics.MassAPI(prim).CreateDiagonalInertiaAttr(Gf.Vec3f(COVER_I, COVER_I, COVER_I))
    A.box(PARTS["coverslip"] + "/Glass", (0, 0, COVER[2] / 2), COVER, A.mat("CoverGlass", (.80, .90, .95), .03, opacity=0.35), .0001)
    A.box(PARTS["coverslip"] + "/Sample", (0, 0, 0.00003), (0.012, 0.010, 0.00004), A.mat("SampleStain", (.55, .20, .55), .7), .00001)
    A.collider_box(PARTS["coverslip"] + "/GlassCol", (0, 0, COVER[2] / 2), COVER, A.pmat("cover_glass", c["mu"], c["mu"]), .0002)
    # the lens tissue (static, flat on the bench)
    t = spec["tissue"]; tx, ty = t["center_xy"]
    A.box(ROOT + "/Tissue", (tx, ty, BT + TISSUE[2] / 2), TISSUE, A.mat("LensTissueBlue", (.45, .62, .85), .9), .0003)
    A.collider_box(ROOT + "/TissueCol", (tx, ty, BT + TISSUE[2] - DEEP / 2), (TISSUE[0], TISSUE[1], DEEP), _soft(A.pmat("tissue", .7, .6), SOFT_TISSUE), .0002)
    return {"holder": PH, "slide": PS, "coverslip": PARTS["coverslip"], "tissue": ROOT + "/Tissue"}


def post_build(H, spec):
    """Declared mechanism: the water film = a breakable D6 joint between the world (the slide is static) and the
    coverslip at its start pose: it resists only lifting off (transZ at most 0; no lower limit, or a push down beside the slide would break it); sliding and turning on the slide are
    free; PhysX breaks it when its constraint force exceeds the hidden lift-off force."""
    stage = H["stage"]; c = spec["coverslip"]; cx, cy = c["center_xy"]; yaw = math.radians(c["yaw_deg"])
    UsdGeom.Scope.Define(stage, ROOT + "/Retention")
    j = UsdPhysics.Joint.Define(stage, FILM_J)
    j.GetBody1Rel().SetTargets([Sdf.Path(PARTS["coverslip"])])
    prim = j.GetPrim()
    la = UsdPhysics.LimitAPI.Apply(prim, "transZ"); la.CreateLowAttr(-1.0); la.CreateHighAttr(0.0)
    PhysxSchema.PhysxJointAPI.Apply(prim)
    q = Gf.Quatf(float(math.cos(yaw / 2)), 0.0, 0.0, float(math.sin(yaw / 2)))
    j.CreateLocalPos0Attr(Gf.Vec3f(float(cx), float(cy), float(c["bottom_z"]))); j.CreateLocalRot0Attr(q)
    j.CreateLocalPos1Attr(Gf.Vec3f(0.0, 0.0, 0.0)); j.CreateLocalRot1Attr(Gf.Quatf(1.0, 0.0, 0.0, 0.0))
    j.CreateBreakForceAttr(float(c["lift_off_force_N"])); j.CreateBreakTorqueAttr(1.0e4)
    j.CreateJointEnabledAttr(True); j.CreateCollisionEnabledAttr(True)
    return {"water_film": FILM_J}
def add_lights(A, spec):
    rects = [("LabA", (-0.2, -0.3, 2.9), (1.2, 0.3), 1600., 5200.), ("LabB", (1.0, 0.3, 2.9), (1.2, 0.3), 1400., 5200.),
             ("KeyFront", (1.8, -1.2, 2.0), (1.0, 0.8), 650., 5600.), ("BenchLamp", (0.45, 0.0, BT + 0.55), (0.30, 0.30), 200., 5200.)]
    return S.add_rect_lights(A, rects, (0.45, 0.0, 0.9), dome=(HDRI, 420., 60.0))


# ------------------------------------------------------------------------------------------------ runtime hooks
def name_of(p):
    if "/Holder" in p: return "slide_holder"
    if "/Slide/" in p: return "slide"
    if "/Tissue" in p: return "tissue"
    if "/Bench/" in p: return "bench"
    return None


def _lift_mm(env):
    return 1000.0 * (float(env.part_state("coverslip")["pos"][2]) - env.spec["coverslip"]["bottom_z"])


def extra_state(env):
    """30 Hz: how far the coverslip's underside has risen off the slide (cover_lift_mm); the first rise > 0.5 mm means the
    declared water film let go (event coverslip_lifted)."""
    st = getattr(env, "_cs", None)
    if st is None:
        st = env._cs = {"lifted": False}
    lift = _lift_mm(env)
    if not st["lifted"] and lift > 0.5:
        st["lifted"] = True
        env.event("coverslip_lifted", lift_mm=round(lift, 2), label="declared: the water film let go of the coverslip")
    return {"cover_lift_mm": round(lift, 2), "cover_lifted": bool(st["lifted"])}


def hud(env):
    try:
        return f"Measured: coverslip {_lift_mm(env):+.1f} mm above the slide"
    except Exception:
        return ""


def privileged_observation(env):
    sp = env.spec; c = sp["coverslip"]; h = sp["holder"]; t = sp["tissue"]
    st = env.part_state("coverslip")
    objs = {"coverslip": {"pos": np.round(st["pos"], 5).tolist(), "quat_wxyz": np.round(st["quat_wxyz"], 5).tolist(), "size_m": list(COVER),
                          "note": "pos = the centre of the coverslip's underside; a 22 x 22 mm glass square, 0.5 mm thick; it breaks "
                                  "if pressed or squeezed with more than 4 N"}}
    fx = {"slide": {"center_xy": h["center_xy"], "yaw_deg": h["yaw_deg"], "top_z": sp["slide"]["top_z"], "size_m": list(SLIDE),
                    "note": "clamped in its holder (it does not move); spring clips over its two ends"},
          "tissue": {"center_xy": t["center_xy"], "size_m": list(TISSUE), "top_z": t["top_z"]},
          "film": {"note": "a water film holds the coverslip on the slide: lifted straight off it lets go above a force that is "
                           "not reported; it does not hold the coverslip sideways"},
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
         "spec": "see printer.md (mounts finger_pair / flange_tool, materials PA12 / TPU95A, checks, frames, vacuum_cup)"},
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
        "slide": ((0.62, -0.06, BT + 0.30), (0.46, 0.08, BT + 0.005), 22.0),      # from above onto the slide holder
        "bench": ((0.70, -0.30, BT + 0.40), (0.42, -0.10, BT), 24.0),            # the slide and the lens tissue
    }
