TASK_ID = "separate-the-top-kidney-dish"
TITLE = "Separate the top kidney dish"
GOAL = "Move just the top dish of the nested stack to the empty stand."
LEVEL = "easy"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.86
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.96, -1.06, 1.66), (0.3, 0.025, 1.21), 25)
PIP_OFF = (0.18, -0.18, 0.135)
PIP_FOCAL = 32
FAST_CONTACTS = True
IK_SMOOTH = True


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.8, 0.8], "z": [TABLE_Z, TABLE_Z + 0.7]}


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "detail": ((0.49, -0.34, TABLE_Z + 0.39), (0.42, -0.08, TABLE_Z + 0.02), 37),
        "overhead": ((0.46, 0.015, TABLE_Z + 0.68), (0.46, 0, TABLE_Z), 27),
    }


def add_lights(A, spec):
    return S.add_rect_lights(
        A,
        [
            ("Main", (0.4, -0.4, 2), (0.9, 0.7), 1700.0, 5800.0),
            ("Fill", (1, 0.7, 1.6), (0.6, 0.6), 800.0, 5800.0),
        ],
        (0.47, -0.06, 0.86),
    )


def name_of(path):
    if path.endswith("/RackCollider"):
        return "rack"
    if "/Bench" in path:
        return "bench"
    if "/Fixtures/" in path:
        return "fixture"
    if path.startswith(ROOT + "/TrayWall"):
        return "tray"
    return None


def public_inventory(open_set=True):
    return [
        {
            "id": "T00",
            "name": "stock fingers",
            "kind": "parallel_jaw",
            "notes": "Franka Hand, 0-80 mm opening",
        },
        {"id": "printer", "form": "open-set 3D printer"},
    ]


def extra_state(env):
    return {}


def pip_focus(env):
    if env.tool == "T00" and env.tcp()[2] < TABLE_Z + 0.065:
        return env.tcp()
    return np.array(env.part_state(MAIN)["pos"]) + [0, 0, 0.019]


def privileged_observation(env):
    s = env.spec
    fixtures = {
        "source_xy": s["source_xy"],
        "fixture_yaw": s["fixture_yaw"],
        "worktop_z": TABLE_Z,
        "tray_half": s["tray_half"],
    }
    objects = {n: env.part_state(n) for n in PARTS}
    fixtures["dock_sites"] = s["dock_sites"]
    fixtures.update(s["dimensions"])
    return {"objects": objects, "fixtures": fixtures}


from scipy.spatial import ConvexHull

N = 32
HEIGHT = 0.03
RIM_T = 0.0015
PITCH = 0.0065
MASS = 0.075
NAMES = ("bottom", "middle", "top")
TABLE_Z = 0.86
STACK_XY = (0.43, -0.12)
RACK_SIZE = (0.175, 0.095, 0.012)
RACK_Z = TABLE_Z + RACK_SIZE[2]


def outline():
    angle = np.arange(N) * 2 * np.pi / N
    x = np.cos(angle)
    y = np.sin(angle) - 0.64 * np.exp(-((x / 0.4) ** 2))
    y = (y - (y.min() + y.max()) / 2) / np.ptp(y)
    return np.column_stack((0.075 * x, 0.07 * y))


def cells(wall_factor=1.0):
    """One radial sector at a time. Only the floor spans the centre."""
    xy = outline()

    def ring(pair, scale, z):
        return [[*scale * p, z] for p in pair]

    for i in range(N):
        pair = xy[[i, (i + 1) % N]]
        base = ring(pair, 0.67, 0)
        inside = ring(pair, 0.67 - 0.036 * wall_factor, 0.0008)
        shoulder = ring(pair, 0.94, HEIGHT - RIM_T)
        inner_scale = 0.94 - 0.04 * wall_factor
        inner_lip = ring(pair, inner_scale, HEIGHT - RIM_T)
        yield ("Floor", i, np.array([[0, 0, 0], *base, [0, 0, 0.0008], *inside]))
        yield ("Wall", i, np.array([*base, *inside, *shoulder, *inner_lip]))
        yield (
            "Rim",
            i,
            np.array(
                [
                    *inner_lip,
                    *ring(pair, 1, HEIGHT - RIM_T),
                    *ring(pair, inner_scale, HEIGHT),
                    *ring(pair, 1, HEIGHT),
                ]
            ),
        )


def triangles(vertices):
    hull = ConvexHull(vertices)
    faces = hull.simplices.copy()
    for face, normal in zip(faces, hull.equations[:, :3]):
        a, b, c = vertices[face]
        if np.dot(np.cross(b - a, c - a), normal) < 0:
            face[1], face[2] = (face[2], face[1])
    return faces


def author_dish(stage, path, position):
    from pxr import Gf, UsdGeom, UsdPhysics, Vt

    dish = UsdGeom.Xform.Define(stage, path)
    dish.AddTranslateOp().Set(Gf.Vec3d(*position))
    body = dish.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(body)
    UsdPhysics.MassAPI.Apply(body).CreateMassAttr(MASS)
    for kind, index, vertices in cells():
        mesh = UsdGeom.Mesh.Define(stage, f"{path}/{kind}{index:02}")
        faces = triangles(vertices)
        mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(vertices.astype("float32")))
        mesh.CreateFaceVertexCountsAttr([3] * len(faces))
        mesh.CreateFaceVertexIndicesAttr(faces.flatten().tolist())
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateDisplayColorAttr([(0.56, 0.61, 0.65)])
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr("convexHull")
    return body


PARTS = {n: f"{ROOT}/{n.title()}Dish" for n in NAMES}
SEALABLE = dict.fromkeys(PARTS, True)
MAIN = "top"
DECLARED_JOINTS = []


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = (np.array(STACK_XY) + rng.uniform(-0.026, 0.026, 2)).tolist()
    s = dict(
        seed=int(seed),
        robot_base=[0, 0, TABLE_Z + 0.012],
        worktop_z=TABLE_Z,
        station=dict(center_xy=[0.12, -0.6], top_z=TABLE_Z + 0.3, opening=[0.25, 0.15], depth=0.27),
        clear_top_z=TABLE_Z + 0.11,
        source_xy=xy,
        stack_xy=xy,
        rack_top_z=RACK_Z,
        tray_half=[0.0875, 0.0475],
        friction=float(rng.uniform(0.22, 0.28)),
        mass_scale=float(rng.uniform(0.9, 1.1)),
        dimensions=dict(
            rack_top_z=RACK_Z, rack_size=RACK_SIZE, dish_size=[0.15, 0.07, 0.03], rim_thickness=RIM_T
        ),
        part_names=list(PARTS),
    )
    s["fixture_yaw"] = math.radians(float(rng.uniform(-14, 14)))
    s["hidden"] = ["stand_index", "mass_scale", "friction"]
    s["stand_index"] = int(rng.integers(2))
    sites = [[0.05, 0.26 + sign * 0.06] for sign in (-1, 1)]
    s["dock_sites"] = [world_xy(s, p) for p in sites]
    s["destination_local"] = sites[s["stand_index"]]
    s["destination_xy"] = s["dock_sites"][s["stand_index"]]
    return s


def author_stack(A, spec):
    from pxr import PhysxSchema, UsdShade, UsdPhysics

    support = A.pmat("support", 0.5, 0.4)
    steel = A.pmat("dish_contact", spec["friction"] * 4 / 3, spec["friction"])
    for name, center, size, color in [
        ("Bench", (0.3, 0, TABLE_Z - 0.02), (1.2, 0.94, 0.04), (0.42, 0.44, 0.46)),
        ("Rack", (*spec["rack_xy"], RACK_Z - RACK_SIZE[2] / 2), RACK_SIZE, (0.14, 0.43, 0.47)),
    ]:
        A.box(f"{ROOT}/{name}", center, size, A.mat(name, color), 0.001)
        A.collider_box(f"{ROOT}/{name}Collider", center, size, support, offset=0.00015)
    A.collider_box(ROOT + "/Ground", (0, 0, -0.025), (8, 8, 0.05), support)
    # A dispenser holds the stack between side cheeks with a central access
    # slot on each side. The raised guides are static, independent of the dishes.
    x, y = spec["stack_xy"]
    guide = A.mat("Dispenser", (0.15, 0.35, 0.38))
    for end in (-1, 1):
        for side in (-1, 1):
            name = f"{ROOT}/Guide{end+1}_{side+1}"
            centre = (x + end * 0.0435, y + side * 0.043, TABLE_Z + 0.031)
            size = (0.073, 0.010, 0.062)
            A.box(name, centre, size, guide, 0.0006)
            A.collider_box(name + "Collider", centre, size, support, offset=0.00015)
    for i, name in enumerate(NAMES):
        prim = author_dish(A.stage, PARTS[name], (*spec["stack_xy"], TABLE_Z + 0.0001 + i * PITCH))
        UsdPhysics.MassAPI(prim).GetMassAttr().Set(MASS * spec["mass_scale"])
        PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)
        rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
        rb.CreateSolverPositionIterationCountAttr(32)
        rb.CreateSolverVelocityIterationCountAttr(8)
        rb.CreateSleepThresholdAttr(0.0)
        for child in prim.GetChildren():
            px = PhysxSchema.PhysxCollisionAPI.Apply(child)
            px.CreateContactOffsetAttr(0.00012)
            px.CreateRestOffsetAttr(0.0)
            UsdShade.MaterialBindingAPI.Apply(child).Bind(steel, materialPurpose="physics")


def world_xy(s, offset):
    """Convert drawing coordinates on the fixture to the robot's world axes."""
    a = s["fixture_yaw"]
    c, t = math.cos(a), math.sin(a)
    x, y = s["source_xy"]
    u, v = offset
    return [x + c * u - t * v, y + t * u + c * v]


def orient_fixture(stage, s):
    """Rotate each free root and each world attachment once, before reset."""
    angle = math.degrees(s["fixture_yaw"])
    rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), angle)
    pivot = Gf.Vec3d(*s["source_xy"], 0)
    turn = Gf.Matrix4d(1).SetRotate(rotation)
    turn.SetTranslateOnly(pivot - rotation.TransformDir(pivot))
    # The bench, station and robot stay fixed. Local child frames rotate with their bodies.
    for prim in stage.GetPrimAtPath(ROOT).GetChildren():
        name = prim.GetName()
        if name in ("Ground", "Bench", "BenchCollider", "Looks", "Joints"):
            continue
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            tr = prim.GetAttribute("xformOp:translate")
            tr.Set(turn.Transform(tr.Get()))
            UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
        elif name == "Fixtures" or prim.IsA(UsdGeom.Gprim):
            # Static meshes may already have their own local rotation and scale.
            if name == "Fixtures":
                UsdGeom.Xform.Define(stage, prim.GetPath())
            xf = UsdGeom.Xformable(prim)
            ops = xf.GetOrderedXformOps()
            op = xf.AddTransformOp(opSuffix="fixture")
            op.Set(turn)
            xf.SetXformOpOrder([op, *ops])


def clinic(A):
    """Visual-only equipment repair room, outside the working envelope."""
    enamel = A.mat("ClinicEnamel", (0.71, 0.79, 0.79))
    teal = A.mat("ClinicTeal", (0.048, 0.30, 0.33))
    steel = A.mat("BrushedHandles", (0.33, 0.42, 0.46))
    blue = A.mat("SterilePack", (0.18, 0.54, 0.74))

    def box(name, xyz, size, mat):
        A.box("/World/Clinic/" + name, xyz, size, mat, 0.003)

    box("Floor", (0, 0, -0.005), (6, 6, 0.012), steel)
    for index, side in enumerate((-1, 1)):
        box(f"Wall{index}", (0, side * 2, 1.55), (5, 0.05, 3.1), enamel)
        box(f"Rail{index}", (0, side * 1.96, 1.16), (5, 0.03, 0.12), teal)
        box(f"End{index}", (side * 2.45, 0, 1.55), (0.05, 4, 3.1), enamel)
        for leg in (-1, 1):
            box(
                f"Leg{index}_{leg+1}",
                (0.34 + leg * 0.51, side * 0.40, (TABLE_Z - 0.04) / 2),
                (0.065, 0.065, TABLE_Z - 0.04),
                steel,
            )
    for i in range(5):
        x = (i - 2) * 0.54
        box(f"Cabinet{i}", (x, -1.67, 0.45), (0.53, 0.53, 0.9), teal)
        for j in range(3):
            h = 0.20 + j * 0.27
            box(f"Drawer{i}_{j}", (x, -1.39, h), (0.51, 0.024, 0.25), enamel)
            box(f"Handle{i}_{j}", (x, -1.36, h + 0.05), (0.18, 0.032, 0.017), steel)
        box(f"Bin{i}", (x, -1.65, 1.02), (0.38, 0.31, 0.16), blue if i % 2 else teal)
        box(f"Label{i}", (x, -1.49, 1.03), (0.16, 0.012, 0.06), enamel)
    box("Counter", (0, -1.65, 0.92), (2.76, 0.62, 0.04), steel)
    box("Top", (0, 0, 3.10), (5, 4, 0.04), enamel)


def trim(A, s):
    """Non-colliding details parented to the corresponding parts."""
    silver = A.mat("SatinSteel", (0.65, 0.72, 0.76))
    teal = A.mat("MedicalBlue", (0.03, 0.34, 0.46))
    for n in NAMES:
        for child in A.stage.GetPrimAtPath(PARTS[n]).GetChildren():
            UsdShade.MaterialBindingAPI.Apply(child).Bind(silver if "Rim" in child.GetName() else teal)
    x, y = s["rack_xy"]
    A.box(ROOT + "/StandGrip", (x, y - 0.0478, TABLE_Z + 0.006), (0.080, 0.001, 0.008), silver, 0.0004)


def build_scene(A, spec, backdrop=True):
    local = dict(spec)
    local["destination_xy"] = (np.array(spec["source_xy"]) + spec["destination_local"]).tolist()
    local["rack_xy"] = local["destination_xy"]
    author_stack(A, local)
    trim(A, local)
    orient_fixture(A.stage, spec)
    S.add_station(A, spec, cabinet=True)
    if backdrop:
        clinic(A)
    return {"seed": spec["seed"]}
