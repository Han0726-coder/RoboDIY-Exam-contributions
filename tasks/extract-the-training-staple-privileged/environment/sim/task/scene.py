TASK_ID = "extract-the-training-staple"
TITLE = "Extract the training staple"
GOAL = (
    "Remove the staple from the practice pad and deposit it in the collection tray without lifting the pads."
)
LEVEL = "hard"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.8
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.97, 1.07, 1.62), (0.28, -0.055, 1.15), 27)
PIP_OFF = (0.071, -0.068, 0.046)
PIP_FOCAL = 42
FAST_CONTACTS = True
IK_SMOOTH = True


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.8, 0.8], "z": [TABLE_Z, TABLE_Z + 0.7]}


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "detail": ((0.49, -0.34, TABLE_Z + 0.39), (0.42, -0.08, TABLE_Z + 0.02), 47),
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
    return np.array(env.part_state(MAIN)["pos"]) + [0, 0, 0.003]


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


def physx(prim, schema, attrs):
    prim.AddAppliedSchema(schema)
    for name, (typ, value) in attrs.items():
        prim.CreateAttribute(name, typ, custom=False).Set(value)


def body(stage, path, pos, mass):
    x = UsdGeom.Xform.Define(stage, path)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    p = x.GetPrim()
    UsdPhysics.RigidBodyAPI.Apply(p).CreateRigidBodyEnabledAttr(True)
    UsdPhysics.RigidBodyAPI(p).CreateKinematicEnabledAttr(False)
    UsdPhysics.MassAPI.Apply(p).CreateMassAttr(mass)
    physx(
        p,
        "PhysxRigidBodyAPI",
        {
            "physxRigidBody:angularDamping": (Sdf.ValueTypeNames.Float, 2.0),
            "physxRigidBody:disableGravity": (Sdf.ValueTypeNames.Bool, False),
            "physxRigidBody:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 32),
            "physxRigidBody:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 8),
        },
    )
    physx(p, "PhysxContactReportAPI", {"physxContactReport:threshold": (Sdf.ValueTypeNames.Float, 0.0)})
    return p


def material(stage, name, mu):
    m = UsdShade.Material.Define(stage, ROOT + "/Looks/" + name)
    p = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
    p.CreateStaticFrictionAttr(mu)
    p.CreateDynamicFrictionAttr(mu)
    p.CreateRestitutionAttr(0.0)
    return m


def shape(stage, path, pos, size, mat, kind="box", yaw=0.0, axis="Z", color=(0.15, 0.55, 0.75)):
    if kind == "box":
        s = UsdGeom.Cube.Define(stage, path)
        s.CreateSizeAttr(1.0)
    elif kind in ("cylinder", "capsule"):
        s = (UsdGeom.Cylinder if kind == "cylinder" else UsdGeom.Capsule).Define(stage, path)
        s.CreateRadiusAttr(float(size[0]))
        s.CreateHeightAttr(float(size[1]))
        s.CreateAxisAttr(axis)
    else:
        raise ValueError(kind)
    x = UsdGeom.Xformable(s)
    x.AddTranslateOp().Set(Gf.Vec3d(*map(float, pos)))
    if yaw:
        x.AddRotateZOp().Set(float(yaw))
    if kind == "box":
        x.AddScaleOp().Set(Gf.Vec3f(*map(float, size)))
    s.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    p = s.GetPrim()
    UsdPhysics.CollisionAPI.Apply(p).CreateCollisionEnabledAttr(True)
    physx(
        p,
        "PhysxCollisionAPI",
        {
            "physxCollision:contactOffset": (Sdf.ValueTypeNames.Float, 0.0001),
            "physxCollision:restOffset": (Sdf.ValueTypeNames.Float, 0.0),
        },
    )
    UsdShade.MaterialBindingAPI.Apply(p).Bind(mat, materialPurpose="physics")
    return p


def bench(stage, spec):
    m = material(stage, "Support", 0.5)
    shape(stage, ROOT + "/Bench", [0.35, 0, TABLE_Z - 0.02], [1.2, 0.94, 0.04], m, color=(0.55, 0.57, 0.59))
    shape(stage, ROOT + "/Ground", [0, 0, -0.025], [8, 8, 0.05], m)
    x, y = spec["destination_xy"]
    hx, hy = spec["tray_half"]
    # An integral mounting lug locates the receiver on the indexing rail.
    shape(
        stage,
        ROOT + "/DockLug",
        [x, y - hy - 0.012, TABLE_Z + 0.009],
        [0.026, 0.021, 0.018],
        m,
        color=(0.10, 0.31, 0.34),
    )
    for i, (pos, size) in enumerate(
        [
            ([x - hx, y, TABLE_Z + 0.003], [0.004, 2 * hy, 0.006]),
            ([x + hx, y, TABLE_Z + 0.003], [0.004, 2 * hy, 0.006]),
            ([x, y - hy, TABLE_Z + 0.003], [2 * hx, 0.004, 0.006]),
            ([x, y + hy, TABLE_Z + 0.003], [2 * hx, 0.004, 0.006]),
        ]
    ):
        shape(stage, ROOT + f"/TrayWall{i}", pos, size, m, color=(0.4, 0.5, 0.55))


class Author:

    def __init__(self, stage, spec):
        self.stage = stage
        self.spec = spec
        self.positions = {}
        self.joints = []
        self.counter = 0
        self.mat = material(stage, "Workpiece", spec["friction"])

    def world(self, p):
        return np.asarray(p, float) + [*self.spec["source_xy"], Z]

    def body(self, n, p, m):
        p = self.world(p)
        self.positions[n] = p
        return body(self.stage, ROOT + "/" + n, p, m)

    def geom(self, n, p, size, kind="box", yaw=0.0, rotation=None):
        self.counter += 1
        parent = ROOT + "/" + n if n else ROOT + "/Fixtures"
        p = np.asarray(p, float) if n else self.world(p)
        path = parent + f"/g{self.counter}"
        prim = shape(self.stage, path, p, size, self.mat, kind, yaw=yaw)
        if rotation is not None:
            UsdGeom.Xformable(prim).AddOrientOp().Set(Gf.Quatf(rotation))
        return prim

    def rod(self, n, p0, p1, r):
        a, b = (np.array(p0), np.array(p1))
        v = b - a
        q = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*v / np.linalg.norm(v))).GetQuat()
        self.geom(n, (a + b) / 2, [r, float(np.linalg.norm(v))], "capsule", rotation=q)

    def joint(
        self,
        n,
        parent,
        child,
        anchor,
        axis=(0, 1, 0),
        limits=(-2.8, 2.8),
        k=0.0,
        d=0.002,
        linear=False,
        plastic=None,
    ):
        path = ROOT + "/Joints/" + n
        cls = UsdPhysics.PrismaticJoint if linear else UsdPhysics.RevoluteJoint
        j = cls.Define(self.stage, path)
        if parent:
            j.CreateBody0Rel().SetTargets([ROOT + "/" + parent])
        j.CreateBody1Rel().SetTargets([ROOT + "/" + child])
        world = self.world(anchor)
        p0 = world - self.positions[parent] if parent else world
        j.CreateLocalPos0Attr(Gf.Vec3f(*p0))
        j.CreateLocalPos1Attr(Gf.Vec3f(*world - self.positions[child]))
        q = Gf.Quatf(Gf.Rotation(Gf.Vec3d(1, 0, 0), Gf.Vec3d(*axis)).GetQuat())
        j.CreateLocalRot0Attr(q)
        j.CreateLocalRot1Attr(q)
        j.CreateAxisAttr("X")
        factor = 1.0 if linear else 180 / math.pi
        j.CreateLowerLimitAttr(limits[0] * factor)
        j.CreateUpperLimitAttr(limits[1] * factor)
        j.CreateCollisionEnabledAttr(False)
        drive = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear" if linear else "angular")
        drive.CreateTypeAttr("force")
        drive.CreateStiffnessAttr(k / factor)
        drive.CreateDampingAttr(d / factor)
        drive.CreateTargetPositionAttr(0.0)
        drive.CreateTargetVelocityAttr(0.0)
        if plastic is not None:
            drive.CreateMaxForceAttr(float(plastic))
        self.joints.append(
            {
                "path": path,
                "parent": parent,
                "child": child,
                "axis": list(axis),
                "linear": linear,
                "k": k,
                "yield_torque": plastic,
            }
        )


MAIN = "staple3"
PARTS = {
    n: ROOT + "/" + n
    for n in ["staple0", "staple1", "staple2", "staple3", "staple4", "staple5", "skin0", "skin1", "support"]
}
SEALABLE = dict.fromkeys(PARTS, False)


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = np.array([0.42, -0.08]) + rng.uniform(-0.026, 0.026, 2)
    s = dict(
        seed=int(seed),
        source_xy=xy.tolist(),
        worktop_z=Z,
        robot_base=[0, 0, Z + 0.012],
        clear_top_z=Z + 0.25,
        station=dict(center_xy=[0.12, -0.6], top_z=Z + 0.3, opening=[0.25, 0.15], depth=0.27),
        tray_half=[0.025, 0.018],
        friction=0.35,
        part_names=list(PARTS),
        main_part=MAIN,
        physics_dt=1 / 240,
    )
    s.update(yield_torque=float(rng.uniform(0.003, 0.004)))
    s["dimensions"] = dict(crown_width=0.022, wire_radius=0.0009, pad_size=[0.005, 0.028, 0.006])
    s["mechanism_joints"] = [
        ROOT + "/Joints/" + n
        for n in ["bend1", "bend2", "bend3", "bend4", "bend5", "skin0", "skin1", "support_mount"]
    ]
    s["fixture_yaw"] = math.radians(float(rng.uniform(-15, 15)))
    s["hidden"] = ["bin_index", "yield_torque"]
    s["bin_index"] = int(rng.integers(2))
    sites = [[0.12, 0.0 + sign * 0.038] for sign in (-1, 1)]
    s["dock_sites"] = [world_xy(s, p) for p in sites]
    s["destination_local"] = sites[s["bin_index"]]
    s["destination_xy"] = s["dock_sites"][s["bin_index"]]
    return s


def build(stage, s):
    bench(stage, s)
    a = Author(stage, s)
    dx, dy = s["destination_local"]
    points = np.array(
        [
            [-0.007, 0, 0.014],
            [-0.011, 0, 0.014],
            [-0.011, 0, 0.027],
            [0, 0, 0.027],
            [0.011, 0, 0.027],
            [0.011, 0, 0.014],
            [0.007, 0, 0.014],
        ]
    )
    for i in range(6):
        n = f"staple{i}"
        a.body(n, points[i], 0.002)
        a.rod(n, [0, 0, 0], points[i + 1] - points[i], 0.0009)
        if i:
            a.joint(f"bend{i}", f"staple{i - 1}", n, points[i], k=0.025, d=0.0001, plastic=s["yield_torque"])
    # Both spring-backed pad slides share the same fixed trainer base.
    a.body("support", [0, 0, 0.0015], 0.1)
    a.geom("support", [0, 0, 0], [0.032, 0.035, 0.002])
    mount = UsdPhysics.FixedJoint.Define(stage, ROOT + "/Joints/support_mount")
    mount.CreateBody1Rel().SetTargets([ROOT + "/support"])
    mount.CreateLocalPos0Attr(Gf.Vec3f(*a.positions["support"]))
    mount.CreateLocalPos1Attr(Gf.Vec3f(0))
    UsdPhysics.ArticulationRootAPI.Apply(mount.GetPrim())
    for i, sign in enumerate((-1, 1)):
        # The practice cartridge has a longitudinal slot open at the exit.
        a.geom("support", [sign * 0.017, 0, 0.0145], [0.005, 0.035, 0.032])
        n = f"skin{i}"
        p = [sign * 0.007, 0, 0.019]
        a.body(n, p, 0.02)
        a.geom(n, [0, 0, 0], [0.005, 0.028, 0.006])
        # The two backstops register the staple at the start of the exercise.
        # They travel with their respective spring slides and leave the front open.
        a.geom(n, [-sign * 0.002, -0.00775, 0.0075], [0.009, 0.0125, 0.009])
        a.joint(n, "support", n, p, axis=(0, 0, 1), limits=(-0.002, 0.01), k=700, d=5.0, linear=True)

    # Solve the connected links in reduced coordinates while keeping the base free.
    root = stage.GetPrimAtPath(ROOT + "/staple0")
    UsdPhysics.ArticulationRootAPI.Apply(root)
    physx(
        root,
        "PhysxArticulationAPI",
        {
            "physxArticulation:enabledSelfCollisions": (Sdf.ValueTypeNames.Bool, True),
            "physxArticulation:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 64),
            "physxArticulation:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 16),
        },
    )


DECLARED_JOINTS = [ROOT + "/Joints/"]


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
    for path in s.get("mechanism_joints", []):
        joint = UsdPhysics.Joint.Get(stage, path)
        if not joint.GetBody0Rel().GetTargets():
            anchor = joint.GetLocalPos0Attr()
            anchor.Set(Gf.Vec3f(turn.Transform(Gf.Vec3d(anchor.Get()))))
            orientation = joint.GetLocalRot0Attr()
            orientation.Set(Gf.Quatf(rotation.GetQuat()) * orientation.Get())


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
    for i in range(6):
        for g in A.stage.GetPrimAtPath(PARTS[f"staple{i}"]).GetChildren():
            UsdShade.MaterialBindingAPI.Apply(g).Bind(silver)
    for i in range(2):
        A.box(ROOT + f"/skin{i}/Insert", (0, 0, 0.00305), (0.0048, 0.027, 0.0001), teal, 0.00004)


def build_scene(A, spec, backdrop=True):
    local = dict(spec)
    local["destination_xy"] = (np.array(spec["source_xy"]) + spec["destination_local"]).tolist()
    build(A.stage, local)
    trim(A, local)
    orient_fixture(A.stage, spec)
    S.add_station(A, spec, cabinet=True)
    if backdrop:
        clinic(A)
    return {"seed": spec["seed"]}
