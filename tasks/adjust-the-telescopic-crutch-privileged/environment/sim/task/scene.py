"""Hospital maintenance bench for a two-button telescoping crutch. SI units in USD."""

from math import acos, cos, sin, sqrt, tau
import numpy as np
from pxr import Gf, UsdPhysics, PhysxSchema
from robodiy_sim import author as S

TASK_ID = "adjust-the-telescopic-crutch"
TITLE = "Adjust the telescopic crutch"
GOAL = "Extend the crutch by one setting and leave both buttons locked under the test load."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
RIG = ROOT + "/Service"
JOINTS = RIG + "/Slides"
PARTS = {
    n: RIG + "/" + n for n in ("shaft", "buttonA", "buttonB", "pinA", "pinB", "plate")
}
SEALABLE = {n: False for n in PARTS}
LEG_GUIDE = RIG + "/LegGuide"
PIN_GUIDE = RIG + "/PusherGuide"
DECLARED_JOINTS = [JOINTS, LEG_GUIDE, PIN_GUIDE]
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.92, -0.84, 1.56), (0.39, 0.0, 0.96), 35.0)
PIP_OFF = (0.045, -0.16, 0.14)
PIP_FOCAL = 45.0
SIDES = (("A", 1), ("B", -1))
MM = 0.001
BT = 0.864
# Millimetres along the tube from the first pair of holes.
GUIDE_START = 120
GUIDE_END = 170
GUIDE_BORE_RADIUS = 13.5
GUIDE_OUTER_RADIUS = 23
GUIDE_SEGMENTS = 24
# Fixed lug on the sleeve end. It keeps the palm of a tilted hand off the bare leg while the fingers hold the caps in.
LUG_START = 29
LUG_END = 45
LUG_WIDTH = 16
LUG_TOP = 40


def make_spec(seed, variant=None):
    rng = np.random.default_rng(int(seed))
    return dict(
        seed=int(seed),
        task=TASK_ID,
        units="m",
        clear_top_z=BT + 0.165,
        robot_base=[0.0, 0.0, BT + 0.008],
        station={
            "center_xy": [-0.02, -0.60],
            "top_z": BT + 0.32,
            "opening": [0.25, 0.15],
            "depth": 0.27,
        },
        origin=[
            round(float(rng.uniform(0.366, 0.40)), 5),
            round(float(rng.uniform(0.015, 0.065)), 5),
            BT + 0.115,
        ],
        preload_N=round(float(rng.uniform(10, 14)), 3),
        hidden=["preload_N"],
    )


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [0.86, 1.56]}


def metres(vec):
    return tuple(float(x) * MM for x in vec)


def add_guide(A, path, origin):
    """Anchor a group of prismatic slides without free transverse motion."""
    art = A.xform(path).GetPrim()
    UsdPhysics.ArticulationRootAPI.Apply(art)
    solver = PhysxSchema.PhysxArticulationAPI.Apply(art)
    solver.CreateEnabledSelfCollisionsAttr(False)
    solver.CreateSolverPositionIterationCountAttr(64)
    solver.CreateSolverVelocityIterationCountAttr(8)
    root = path + "/GuideBase"
    base = A.xform(root, origin).GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(base)
    mass = UsdPhysics.MassAPI.Apply(base)
    mass.CreateMassAttr(0.5)
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(0.0001))
    fixed = UsdPhysics.FixedJoint.Define(A.stage, path + "/FixtureMount")
    fixed.CreateBody1Rel().SetTargets([root])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(*origin))


def slide(A, name, axis, limits, stiffness, damping, target, *, base=None, world=None):
    j = UsdPhysics.PrismaticJoint.Define(A.stage, JOINTS + "/" + name)
    if base is not None:
        j.CreateBody0Rel().SetTargets([base])
    at = world if world is not None else (0, 0, 0)
    j.CreateBody1Rel().SetTargets([PARTS[name]])
    j.CreateLocalPos0Attr(Gf.Vec3f(*at))
    j.CreateLocalPos1Attr(Gf.Vec3f(0))
    j.CreateAxisAttr(axis)
    j.CreateLowerLimitAttr(limits[0] * MM)
    j.CreateUpperLimitAttr(limits[1] * MM)
    j.CreateCollisionEnabledAttr(False)
    drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(float(stiffness))
    drive.CreateDampingAttr(float(damping))
    drive.CreateTargetPositionAttr(float(target) * MM)


def shell(A, path, radii, start, end, holes, h, mat, pm):
    """Split at circular window boundaries. The bore and holes remain empty."""
    colliders = []

    def hull(name, pts):
        prim = A.hull(path + "/" + name, [metres(v) for v in pts], mat)
        A.make_collider(prim, pm, 0.00012)
        colliders.append(prim.GetPath())

    def spans(z):
        dx = sqrt(max(0.0, h * h - z * z))
        return list(
            zip([start] + [x + dx for x in holes], [x - dx for x in holes] + [end])
        )

    cuts = np.linspace(-h, h, 13)
    for label, side in SIDES:
        for j, (a, b) in enumerate(zip(cuts, cuts[1:])):
            for k, (left, right) in enumerate(zip(spans(a), spans(b))):
                hull(
                    f"lip{label}_{j}_{k}",
                    [
                        (x, side * sqrt(r * r - z * z), z)
                        for z, span in ((a, left), (b, right))
                        for x in span
                        for r in radii
                    ],
                )
        for j in range(14):
            hull(
                f"wall{label}_{j}",
                [
                    (x, r * sin(t * acos(h / r)), side * r * cos(t * acos(h / r)))
                    for r in radii
                    for t in (j / 7 - 1, (j + 1) / 7 - 1)
                    for x in (start, end)
                ],
            )

    return colliders


def add_support_bearing(A, path):
    """Build a hollow guide on the fixed fixture at the loaded end of the leg."""
    A.xform(path)
    colour = A.mat("BearingBlock", (0.12, 0.31, 0.36), 0.4, 0.42)
    material = A.pmat("BearingHousing", 0.35, 0.28)
    # Separate convex sectors keep the bore open. The shaft runs on its slide.
    for i in range(GUIDE_SEGMENTS):
        vertices = [
            metres((x, r * cos(t), r * sin(t)))
            for x in (GUIDE_START, GUIDE_END)
            for t in (tau * i / GUIDE_SEGMENTS, tau * (i + 1) / GUIDE_SEGMENTS)
            for r in (GUIDE_BORE_RADIUS, GUIDE_OUTER_RADIUS)
        ]
        arc = A.hull(path + f"/Arc{i}", vertices, colour)
        A.make_collider(arc, material, 0.00012)
    center = metres(((GUIDE_START + GUIDE_END) / 2, 0, -59))
    size = metres((GUIDE_END - GUIDE_START, 36, 76))
    A.box(path + "/Foot", center, size, colour, 0.00035)
    A.collider_box(path + "/FootCol", center, size, material, 0.00012)


def build_scene(A, spec, backdrop=True):
    origin = spec["origin"]
    steel = A.mat("Sleeve", (0.26, 0.35, 0.44), 0.31, 0.60)
    metal = A.mat("Aluminium", (0.66, 0.76, 0.82), 0.35, 0.55)
    brass = A.mat("Button", (0.95, 0.60, 0.13), 0.28, 0.5)
    orange = A.mat("Pusher", (0.91, 0.21, 0.055), 0.42, 0.08)
    ink = A.mat("BenchFixture", (0.045, 0.11, 0.17), 0.48, 0.15)
    table = A.mat("Worktop", (0.53, 0.61, 0.64), 0.5)
    floor = A.mat("Floor", (0.23, 0.27, 0.3), 0.65)
    pm = A.pmat("Frame", 0.35, 0.28)
    glide = A.pmat("Guide", 0.20, 0.15)
    grip = A.pmat("Shaft", 0.40, 0.35)

    def box(path, xyz, size, mat, phys=pm):
        A.box(path, metres(xyz), metres(size), mat, 0.00035)
        if phys:
            A.collider_box(path + "Col", metres(xyz), metres(size), phys, 0.00012)

    def rod(path, xyz, r, length, axis, mat, phys):
        g = A.prism(path, metres(xyz), r * MM, length * MM, mat, n=48, axis=axis)
        A.make_collider(g, phys, 0.00012)

    def body(name, mass):
        prim = S.rigid(A, PARTS[name], origin, 0.0, mass)
        # Slides are referenced to the first pair of holes, not the body's COM.
        PhysxSchema.PhysxRigidBodyAPI.Apply(
            prim
        ).CreateSolverPositionIterationCountAttr(64)
        return prim

    box(ROOT + "/Bench/Top", (230, 0, 839), (1230, 1520, 50), table)
    box(ROOT + "/Floor", (0, 0, -25), (6000, 6000, 50), floor)
    fixed = RIG + "/Fixture"
    A.xform(fixed, origin)
    box(fixed + "/Base", (90, 0, -106), (364, 130, 18), ink)
    box(fixed + "/Support", (-47, 0, -56), (20, 52, 82), ink)
    box(fixed + "/EndTower", (253, 0, -35), (12, 54, 124), ink)
    bore = shell(A, fixed + "/Barrel", (13, 15), -65, 39, [0, 25], 5, steel, glide)
    # The nose overhangs the leg by 6 mm: a lug that ends with the sleeve leaves room for the palm at a tilt of 60 to 70 deg.
    box(fixed + "/LugFoot", (34, 0, 16.5), (10, 10, 5), steel)
    box(fixed + "/Lug", ((LUG_START + LUG_END) / 2, 0, (18 + LUG_TOP) / 2), (LUG_END - LUG_START, LUG_WIDTH, LUG_TOP - 18), steel)
    shaft = body("shaft", 0.21)
    # The slide enforces concentricity. Only the latch heads can touch the bore
    # across the 0.5 mm radial gap between the two guided tube surfaces.
    UsdPhysics.FilteredPairsAPI.Apply(shaft).CreateFilteredPairsRel().SetTargets(bore)
    shell(A, PARTS["shaft"] + "/Insert", (10.5, 12.5), -12, 12, [0], 4.2, metal, grip)
    rod(PARTS["shaft"] + "/Tail", (-33.5, 0, 0), 12.5, 43, "X", metal, grip)
    rod(PARTS["shaft"] + "/Leg", (93.5, 0, 0), 12.5, 163, "X", metal, grip)
    # The leg and the pushers must collide, so use independent roots.
    add_guide(A, LEG_GUIDE, origin)
    add_guide(A, PIN_GUIDE, origin)
    slide(A, "shaft", "X", (0, 62), 0, 5, 0, base=LEG_GUIDE + "/GuideBase")
    for label, s in SIDES:
        pin = "pin" + label
        key = "button" + label
        box(fixed + "/Stand" + label, (2.25, 23.5 * s, -52), (13, 9, 90), ink)
        for i, x in enumerate((-2.0, 6.5)):
            box(fixed + f"/Guide{label}{i}", (x, 23.5 * s, 0), (5.0, 9, 14), ink)
        body(pin, 0.005)
        rod(
            PARTS[pin] + "/Pushrod",
            (2.25, 26.25 * s, 0),
            1.25,
            18.5,
            "Y",
            orange,
            glide,
        )
        box(
            PARTS[pin] + "/Cap",
            (2.25, 37 * s, 0),
            (8, 3, 11),
            orange,
            A.pmat("Cap", 0.25, 0.20),
        )
        limits = (-7.25, 0) if s == 1 else (0, 7.25)
        slide(A, pin, "Y", limits, 120, 3, s * 9.2, base=PIN_GUIDE + "/GuideBase")
        body(key, 0.005)
        rod(PARTS[key] + "/Head", (0, 12.5 * s, 0), 4, 9, "Y", brass, glide)
        slide(A, key, "Y", limits, 720, 30, s * 3.5, base=PARTS["shaft"])
    # A spring follower bears against the bare end. No joint ties the follower to the leg.
    body("plate", 0.035)
    rod(PARTS["plate"] + "/Disk", (178, 0, 0), 18, 6, "X", orange, glide)
    rod(PARTS["plate"] + "/Stem", (185, 0, 0), 4, 8, "X", metal, glide)
    # The guided piston telescopes inside the housing. The plate is its working face.
    A.prism(
        PARTS["plate"] + "/Piston",
        metres((205, 0, 0)),
        0.004,
        0.032,
        metal,
        n=32,
        axis="X",
    )
    rod(fixed + "/SpringHousing", (233, 0, 0), 9, 28, "X", ink, pm)
    slide(
        A,
        "plate",
        "X",
        (-12, 60),
        160,
        2,
        -spec["preload_N"] * 1000 / 160,
        world=origin,
    )
    station = S.add_station(A, spec)
    add_support_bearing(A, fixed + "/SupportBearing")
    return {"station": station, "mechanism": RIG}


def add_lights(A, spec):
    return S.add_rect_lights(
        A,
        [
            ("High", (0.3, 0.1, 3.2), (1.8, 0.5), 1500.0, 6200.0),
            ("Key", (1.9, -1.2, 2.0), (1.2, 0.9), 550.0, 5600.0),
            ("Fill", (-0.9, 0.9, 1.9), (1.0, 0.6), 400.0, 4300.0),
        ],
        (0.4, 0.0, 0.95),
    )


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "top": ((0.46, 0.041, 1.51), (0.46, 0.04, 0.97), 36.0),
        "lock": ((0.43, -0.27, 1.12), (0.4, 0.04, 0.98), 60.0),
    }


def name_of(path):
    if "/Fixture/" in path:
        return "fixture"
    if "/Bench/" in path:
        return "bench"
    return None


def extra_state(env):
    center = np.array(env.spec["origin"])
    p = {
        k: (np.asarray(v.get_world_pose()[0]) - center) * 1000
        for k, v in env.parts.items()
    }
    values = {"extension_mm": p["shaft"][0], "plate_mm": p["plate"][0]}
    for lab, s in SIDES:
        values["pin" + lab + "_mm"] = -s * p["pin" + lab][1]
        values["button" + lab + "_mm"] = -s * (p["button" + lab][1] - p["shaft"][1])
    return {k: round(float(v), 5) for k, v in values.items()}


def privileged_observation(env):
    return {
        "objects": {k: env.part_state(k) for k in PARTS},
        "fixtures": {
            "first_hole_center": env.spec["origin"],
            "pitch_m": 0.025,
            "tube_radius_m": 0.0125,
            "cap_center_x_from_hole_m": 0.00225,
            "cap_width_m": 0.008,
            "cap_face_radius_m": 0.0385,
            "shaft_end_x_m": 0.175,
            "outer_radius_m": 0.015,
            "outer_end_x_m": 0.039,
            "lug_start_x_m": LUG_START * MM,
            "lug_end_x_m": LUG_END * MM,
            "lug_width_m": LUG_WIDTH * MM,
            "lug_top_z_m": LUG_TOP * MM,
            "guide_start_x_m": GUIDE_START * MM,
            "guide_end_x_m": GUIDE_END * MM,
            "guide_bore_radius_m": GUIDE_BORE_RADIUS * MM,
            "guide_outer_radius_m": GUIDE_OUTER_RADIUS * MM,
            "station": env.spec["station"],
        },
    }


def public_inventory(open_set=True):
    return [
        {
            "id": "T00",
            "name": "stock fingers",
            "kind": "parallel_jaw",
            "notes": "Franka Hand, 0-80 mm opening",
        }
    ]
