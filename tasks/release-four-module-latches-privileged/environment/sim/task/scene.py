"""A removable module under four independent spring-return pivoting hooks.
Bay, bench, lighting, arm and station layout adapted from RoboDIY Exam's
pull-bushing-with-two-arms (CC BY 4.0). No release logic runs in the scene.
"""
import numpy as np
from robodiy_sim import author as S

TASK_ID = "release-four-module-latches"
TITLE = "Release four module latches"
GOAL = "Release the four latches together, lift the ivory electronics module out of its socket and leave it upright on the green pad."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
BT = .80
Q0 = [0., -.45, 0., -2.25, 0., 1.85, .785, .03, .03]
Q0_LEFT = list(Q0)
BIMANUAL = True
MAIN_CAM = ((1.14, -.53, 1.62), (.40, -.09, .91), 35.)
PIP_OFF = (.16, -.16, .24)
PIP_FOCAL = 35.
HDRI = S.TEX + "/polyhaven/empty_warehouse_01_2k.hdr"
FAST_CONTACTS = True
INTRO_LINE = "Electronics module in a four-latch socket"
FOOTER = "Four independent return springs and a free module"
KEYS = ("blue", "amber", "purple", "red")
PARTS = {k: ROOT + "/Moving/" + k for k in ("module", *KEYS)}
SEALABLE = {k: False for k in PARTS}
DECLARED_JOINTS = [ROOT + "/Rockers/" + k for k in KEYS]


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))

    def sample(lo, hi):
        return round(float(rng.uniform(lo, hi)), 6)

    cx, cy, deck = sample(.375, .414), sample(-.012, .012), BT + .040
    # Give each side one shallow face and one deep face. Opposite diagonals
    # come from separated height bands to prevent a single tilted plane fitting.
    parity = int(rng.choice([-1, 1]))
    shallow = list(rng.permutation([.073, .082]))
    deep = list(rng.permutation([.048, .058]))
    latches = []
    for k, (side, row) in zip(KEYS, [(-1, -1), (-1, 1), (1, -1), (1, 1)]):
        height = (shallow if side * row == parity else deep).pop()
        x, y = side * sample(.068, .077), row * sample(.021, .030)
        z = round(float(height) + sample(-.001, .001), 6)
        latches.append(dict(name=k, side=side, pivot=[cx + side*.102, cy + y, deck + .068],
                            button=[cx + x, cy + y, deck + z], open_deg=7., stop_deg=11.))
    return dict(task=TASK_ID, seed=int(seed), units="m", worktop_z=BT, origin=[cx, cy, deck],
                module=[cx, cy, deck + .0002], deck=deck, rim_height=.098,
                pad=[cx + sample(-.035, .035), cy - sample(.204, .244), deck + .026],
                pad_size=[.132, .128], latches=latches, clear_top_z=BT + .215,
                robot_base=[0., -.32, BT + .012],
                arms={a: dict(base=[0., y, BT + .012], station_key=t) for a, y, t in
                      [("right", -.32, "station"), ("left", .32, "station_left")]},
                station=dict(center_xy=[-.05, -.92], top_z=BT + .30, opening=[.25, .25], depth=.27),
                station_left=dict(center_xy=[-.05, .92], top_z=BT + .30, opening=[.25, .25], depth=.27),
                spring_Nm_per_deg=[sample(.0036, .0054) for _ in KEYS], hidden=["spring_Nm_per_deg"])


def workspace(spec):
    return {"x": [-0.40, 0.95], "y": [-1.10, 1.10], "z": [BT - 0.005, BT + 0.75]}


def build_scene(A, spec, backdrop=True):
    info = {}
    if backdrop:
        info["backdrop"] = add_backdrop(A, spec)
    else:
        A.box(ROOT + "/FloorSlab", (0.3, 0.0, -0.005), (5.0, 4.0, 0.01), A.mat("BayFloor", (.45, .45, .44), .5), .001, 1.0)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (20, 20, 0.05), A.pmat("floor", .6, .5))
    info["bench"] = add_bench(A, spec)
    info["station"] = S.add_station(A, spec)
    saved_root = S.ROOT
    try:   # second station (left arm): same builder under its own prim path
        S.ROOT = ROOT + "/Left"
        info["station_left"] = S.add_station(A, {"station": spec["station_left"]})
    finally:
        S.ROOT = saved_root
    info["task"] = add_task(A, spec)
    return info


# ------------------------------------------------------------------------------------------------------------ the bay
def add_backdrop(A, spec):
    """Visual-only maintenance bay in a warehouse: concrete floor with yellow aisle markings, a painted block wall, steel
    shelving with totes and drums, a rack of spare gearboxes, high-bay lamp panels. No task collision."""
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
    # rack of spare gearbox housings (visual)
    rack = A.mat("RackOrange", (.80, .36, .06), .45, .3); grey = A.mat("RackDeck", (.50, .52, .53), .5, .4)
    cast = A.mat("CastIronGreen", (.20, .28, .25), .55, .3)
    rx, ry = 1.30, 0.95
    for sy in (-1, 1):
        A.box(P + f"/Rack/Post{'N' if sy < 0 else 'P'}", (rx, ry + sy * 0.54, 0.75), (0.06, 0.06, 1.50), rack, .004)
    for k in range(3):
        A.box(P + f"/Rack/Deck{k}", (rx, ry, 0.30 + 0.50 * k), (0.50, 1.10, 0.03), grey, .002)
        for m in range(2):
            A.box(P + f"/Rack/Gearbox{k}_{m}", (rx - 0.02, ry - 0.25 + 0.50 * m, 0.30 + 0.50 * k + 0.075), (0.26, 0.30, 0.12), cast, .008)
    lamp = A.mat("HighBayGlow", (.95, .95, .95), .3, 0, emissive=(8., 8., 8.5))
    for x in (-0.4, 1.0):
        A.box(P + f"/HighBay{x:+.1f}".replace(".", "p").replace("+", "P").replace("-", "M"), (x, 0.1, 3.6), (1.2, 0.35, 0.04), lamp, .003)
    return info


def add_bench(A, spec):
    """Steel fitter's bench (x -0.34..0.80, y -0.78..0.78; the two tool stations stand beyond its ends): a 40 mm steel-
    plated top on welded square legs, a lower shelf, a bench vice at its far corner (visual), the arms on riser plates."""
    P = ROOT + "/Bench"
    top = A.mat("BenchSteelTop", (.36, .38, .40), .38, .85)
    frame = A.mat("BenchFrameGrey", (.20, .30, .38), .5, .4)
    x0, x1, y0, y1 = -0.34, 0.80, -0.78, 0.78
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2; W, D = x1 - x0, y1 - y0
    A.box(P + "/Top", (cx, cy, BT - 0.02), (W, D, 0.04), top, .003, .5)
    A.collider_box(P + "/TopCol", (cx, cy, BT - 0.02), (W, D, 0.04), A.pmat("bench_steel", .5, .45))

    def nm(s, *v):
        return P + "/" + s + "_".join(f"{x:.2f}".replace(".", "p").replace("-", "m") for x in v)
    for x in [x0 + .04, x1 - .04]:
        for y in [y0 + .04, 0.0, y1 - .04]:
            A.box(nm("Leg_", x, y), (x, y, (BT - 0.04) / 2), (0.05, 0.05, BT - 0.04), frame, .003)
    A.box(P + "/Shelf", (cx, cy, 0.16), (W - 0.06, D - 0.06, 0.02), frame, .002)
    for nm_, by in (("RiserR", -0.32), ("RiserL", 0.32)):
        A.box(P + "/" + nm_, (0.0, by, BT + 0.006), (0.24, 0.24, 0.012), A.mat("RiserBlack", (.05, .05, .06), .4, .5), .002)
    # bench vice at the far +y corner (visual only)
    V = P + "/Vice"; vx, vy = 0.64, 0.62
    blue = A.mat("ViceBlue", (.08, .20, .45), .45, .5); jaw = A.mat("ViceJaw", (.55, .56, .58), .35, .9)
    A.box(V + "/Base", (vx, vy, BT + 0.02), (0.16, 0.12, 0.04), blue, .006)
    A.box(V + "/Body", (vx, vy, BT + 0.07), (0.20, 0.08, 0.06), blue, .006)
    A.box(V + "/JawA", (vx + 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.box(V + "/JawB", (vx - 0.03, vy, BT + 0.115), (0.012, 0.10, 0.03), jaw, .002)
    A.prism(V + "/Screw", (vx - 0.13, vy, BT + 0.07), 0.008, 0.10, jaw, 16, axis="X")
    return {"bench_xy": [x0, x1, y0, y1]}


# --------------------------------------------------------------------------------------------------- the task parts
def add_lights(A, spec):
    return S.add_rect_lights(A, [("HighBay", (0.3, 0.1, 3.2), (1.8, 0.5), 1500., 6200.),
                                 ("KeyFront", (1.9, -1.2, 2.0), (1.2, 0.9), 550., 5600.),
                                 ("RimBack", (-0.9, 0.9, 1.9), (1.0, 0.6), 400., 4300.),
                                 ("TaskLamp", (0.52, -0.10, 1.45), (0.30, 0.20), 300., 5000.)],
                             (0.3, 0.0, 0.9), dome=(HDRI, 380., 110.))


def add_task(A, spec):
    from pxr import PhysxSchema
    cx, cy, deck = spec["origin"]
    steel = A.mat("RockerAlloy", (.50, .59, .65), .34, .65)
    casing = A.mat("Socket", (.065, .106, .145), .52, .45)
    cap = A.mat("Face", (.20, .32, .40), .43, .45)
    shell = A.mat("Module", (.94, .87, .69), .46, .1)
    handle = A.mat("Handle", (.09, .14, .20), .56, .1)
    green = A.mat("Landing", (.04, .55, .22), .65)
    colors = [(.04, .51, .98), (.98, .62, .03), (.60, .15, .99), (.98, .10, .09)]
    slide = A.pmat("LowDrag", .23, .16)
    grip = A.pmat("Grip", .79, .65)

    def box(path, pos, size, visual, material=slide):
        A.box(path, pos, size, visual, .00025)
        A.collider_box(path + "Col", pos, size, material, .00015)

    p = PARTS["module"]
    S.rigid(A, p, spec["module"], 0., .185)
    box(p + "/Flange", (0., 0., .004), (.088, .080, .008), steel)
    box(p + "/Shell", (0., 0., .050), (.064, .058, .084), shell, grip)
    box(p + "/Handle", (0., 0., .114), (.046, .023, .044), handle, grip)

    foot = ROOT + "/Socket"
    box(foot + "/Base", (cx, cy, (deck + BT)/2), (.248, .112, deck - BT), casing)
    pad = spec["pad"]
    box(ROOT + "/Pad", (*pad[:2], (BT + pad[2])/2), (*spec["pad_size"], pad[2] - BT), green, grip)
    top = spec["rim_height"]
    for sign, tag in ((-1, "Neg"), (1, "Pos")):
        # The side rails guide the flange and mask the rocker arms from the outside.
        box(foot + "/End" + tag, (cx, cy + sign*.049, deck + top/2), (.248, .012, top), casing)
        box(foot + "/Outer" + tag, (cx + sign*.121, cy, deck + top/2), (.006, .086, top), casing)
        box(foot + "/Divider" + tag, (cx + sign*.082, cy, deck + top/2), (.072, .020, top), casing)

    for i, q in enumerate(spec["latches"]):
        sign, name = q["side"], q["name"]
        px, py, pz = q["pivot"]
        bx, by, bz = q["button"]
        key = A.mat("Button" + name, colors[i], .4, .12)
        lever = PARTS[name]
        S.rigid(A, lever, q["pivot"], 0., .023)
        # Local coordinates are relative to the fixed pivot. A rising flange
        # pushes the catch toward the closed stop. Pressing the button does the opposite.
        box(lever + "/Hook", (-sign*.031, 0., -.048), (.062, .010, .004), steel)
        box(lever + "/Arm", (0., 0., -.021), (.008, .010, .050), steel)
        box(lever + "/Stem", (bx-px, 0., (bz + deck + .018)/2-pz),
            (.006, .008, bz-deck-.026), steel)
        # The button's collider is .5 mm smaller all round, with a rest offset of .5 mm: it is felt where it is drawn. A flat
        # tool tip then never enters the box; when it did, the solver threw the tool sideways with 15 to 40 N.
        at, size = (bx-px, 0., bz-pz-.002), (.016, .014, .004)
        A.box(lever + "/Button", at, size, key, .00025)
        face = A.collider_box(lever + "/ButtonCol", at, [v - .001 for v in size], slide, .0015)
        PhysxSchema.PhysxCollisionAPI(face).GetRestOffsetAttr().Set(.0005)
        # A continuous raised face around a rectangular port. The inner lip
        # ends just above the moving hook, leaving the hook slot in the socket.
        path = foot + "/" + name
        r = abs(bx-cx)
        lo, hi = ((.010, .043) if by > cy else (-.043, -.010))
        for part, a, b in (("Inner", .046, r-.012), ("Outer", r+.012, .118)):
            box(path + "/" + part, (cx + sign*(a+b)/2, cy + (lo+hi)/2, deck + top-.003),
                (b-a, hi-lo, .006), cap)
        for part, a, b in (("Front", lo, by-cy-.009), ("Back", by-cy+.009, hi)):
            box(path + "/" + part, (bx, cy + (a+b)/2, deck + top-.003),
                (.024, b-a, .006), cap)
        box(path + "/Curtain", (cx + sign*.048, cy + (lo+hi)/2, deck + .059),
            (.004, hi-lo, .066), casing)
    return {"moving": list(PARTS)}


def post_build(H, spec):
    from robodiy_sim import bimanual
    from pxr import Gf, Sdf, UsdPhysics, PhysxSchema
    info = dict(bimanual.add_second_arm(H, spec, None))
    for i, q in enumerate(spec["latches"]):
        joint = UsdPhysics.RevoluteJoint.Define(H["stage"], DECLARED_JOINTS[i])
        joint.CreateBody1Rel().SetTargets([Sdf.Path(PARTS[q["name"]])])
        joint.CreateLocalPos0Attr(Gf.Vec3f(*q["pivot"]))
        joint.CreateLocalPos1Attr(Gf.Vec3f(0., 0., 0.))
        joint.CreateLocalRot0Attr(Gf.Quatf(1., 0., 0., 0.))
        joint.CreateLocalRot1Attr(Gf.Quatf(1., 0., 0., 0.))
        joint.CreateAxisAttr("Y")
        stop = -q["side"] * q["stop_deg"]
        joint.CreateLowerLimitAttr(min(0., stop))
        joint.CreateUpperLimitAttr(max(0., stop))
        motor = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        motor.CreateTypeAttr("force")
        motor.CreateTargetPositionAttr(4. * q["side"])
        motor.CreateStiffnessAttr(spec["spring_Nm_per_deg"][i])
        motor.CreateDampingAttr(.00012)
        PhysxSchema.PhysxJointAPI.Apply(joint.GetPrim())
    return info


def name_of(p):
    if p.startswith(ROOT + "/Pad"):
        return "green_pad"
    if "/Socket/" in p:
        return "socket"
    if "/Bench/" in p:
        return "bench"
    return None


def extra_state(env):
    return {}


def privileged_observation(env):
    s = env.spec
    parts = {}
    for k in PARTS:
        state = env.part_state(k)
        parts[k] = dict(pos=list(state["pos"]), quat_wxyz=list(state["quat_wxyz"]))
    parts["module"].update(flange_size=[.088, .080, .008], shell_size=[.064, .058, .084],
                           handle_size=[.046, .023, .044], handle_offset=[0., 0., .114])
    fixed = {k: s[k] for k in ("origin", "module", "deck", "rim_height", "latches", "pad", "pad_size",
                              "arms", "station", "station_left", "robot_base", "worktop_z")}
    fixed.update(port_xy=[.024, .018], button_size=[.016, .014, .004], axis=[0., 1., 0.],
                 flange_corridor_xy=[.092, .086], hook_width=.010, home_tip_radius=.040,
                 home_hook_height=[.018, .022])
    return {"objects": parts, "fixtures": fixed}


def public_inventory(open_set=True):
    return [dict(id="T00", name="stock fingers", kind="parallel_jaw", notes="0 to 80 mm, both arms")]


def CAMERAS(spec):
    return dict(overview=MAIN_CAM, overhead=((.4, 0., 1.49), (.4, .001, .87), 43.),
                west=((.22, -.22, 1.47), (.33, 0., .904), 44.),
                east=((.59, .18, 1.48), (.47, 0., .904), 44.),
                pad=((.76, -.45, 1.23), (.4, -.205, .869), 34.))
