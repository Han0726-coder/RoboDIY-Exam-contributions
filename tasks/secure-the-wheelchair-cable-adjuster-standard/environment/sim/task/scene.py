TASK_ID = "secure-the-wheelchair-cable-adjuster"
TITLE = "Secure the wheelchair cable adjuster"
GOAL = "Tighten the upper jam nut without changing the wheelchair cable adjustment."
LEVEL = "medium"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.8
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.89, -1.11, 1.59), (0.26, -0.09, 1.19), 26)
PIP_OFF = (-0.068, -0.097, 0.073)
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
    return np.mean([env.part_state(k)["pos"] for k in ("holder", "jam_nut")], axis=0) + [0, 0, 0.004]


def privileged_observation(env):
    s = env.spec
    fixtures = {
        "source_xy": s["source_xy"],
        "fixture_yaw": s["fixture_yaw"],
        "worktop_z": TABLE_Z,
    }
    objects = {n: env.part_state(n) for n in PARTS}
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


NAMES = {"locknut": ["base", "barrel", "carrier", "jam_nut", "spring_washer", "holder"]}


def make_spec(seed, variant=None):
    kind = "locknut"
    task = TASK_ID
    rng = np.random.default_rng(seed)
    xy = (np.array([0.42, -0.08]) + rng.uniform(-0.026, 0.026, 2)).tolist()
    s = {
        "task": task,
        "kind": kind,
        "seed": seed,
        "units": "m",
        "source_xy": xy,
        "worktop_z": Z,
        "robot_base": [0, 0, Z + 0.012],
        "clear_top_z": Z + 0.25,
        "station": {"center_xy": [0.12, -0.6], "top_z": Z + 0.3, "opening": [0.25, 0.15], "depth": 0.27},
        "friction": 0.35,
        "part_names": NAMES[kind],
        "main_part": "jam_nut",
        "physics_dt": 1 / 240,
        "barrel_drag_Nm": float(rng.uniform(0.008, 0.016)),
        "thread_drag_Nm": float(rng.uniform(0.028, 0.048)),
        "pitch_m_rad": 0.0004,
        "model_scope": "Wheelchair cable-adjuster training proxy, ideal native screw and bearing constraints; force-limited drag approximates static joint friction. Not manufacturer CAD.",
    }
    s["dimensions"] = dict(
        upper_flats=0.0132, lower_flats=0.018, pitch_m_rad=s["pitch_m_rad"], guide_travel=0.036
    )
    s["mechanism_joints"] = [
        ROOT + "/Joints/" + n for n in ["base_mount", "setting", "advance", "thread_turn", "washer", "guide"]
    ]
    s["fixture_yaw"] = math.radians(float(rng.uniform(-12, 12)))
    s["hidden"] = ["handle_side", "barrel_drag_Nm", "thread_drag_Nm"]
    s["handle_side"] = int(rng.choice([-1, 1]))
    return s


MAIN = "jam_nut"
PARTS = {n: ROOT + "/" + n for n in NAMES["locknut"]}
SEALABLE = dict.fromkeys(PARTS, False)


def build(stage, s):
    bench(stage, s)
    a = Author(stage, s)

    def hexagon(n, r, h):
        from scipy.spatial import ConvexHull

        pts = [
            [
                r / math.cos(math.pi / 6) * math.cos(math.pi / 6 + i * math.pi / 3),
                r / math.cos(math.pi / 6) * math.sin(math.pi / 6 + i * math.pi / 3),
                sg * h,
            ]
            for sg in [-1, 1]
            for i in range(6)
        ]
        vertices = np.asarray(pts)
        faces = ConvexHull(vertices).simplices
        g = UsdGeom.Mesh.Define(stage, ROOT + "/" + n + "/Hex")
        g.CreatePointsAttr([Gf.Vec3f(*v) for v in vertices])
        g.CreateFaceVertexCountsAttr([3] * len(faces))
        g.CreateFaceVertexIndicesAttr(faces.flatten().tolist())
        g.CreateDisplayColorAttr([Gf.Vec3f(0.65, 0.7, 0.75)])
        p = g.GetPrim()
        UsdPhysics.CollisionAPI.Apply(p)
        UsdPhysics.MeshCollisionAPI.Apply(p).CreateApproximationAttr("convexHull")
        physx(
            p,
            "PhysxCollisionAPI",
            {
                "physxCollision:contactOffset": (Sdf.ValueTypeNames.Float, 2.5e-05),
                "physxCollision:restOffset": (Sdf.ValueTypeNames.Float, 0.0),
            },
        )
        UsdShade.MaterialBindingAPI.Apply(p).Bind(a.mat, materialPurpose="physics")

    a.body("base", [0, 0, 0.007], 0.1)
    a.geom("base", [0, 0, 0], [0.006, 0.014], "cylinder")
    fixed = UsdPhysics.FixedJoint.Define(stage, ROOT + "/Joints/base_mount")
    fixed.CreateBody1Rel().SetTargets([ROOT + "/base"])
    fixed.CreateLocalPos0Attr(Gf.Vec3f(*a.positions["base"]))
    fixed.CreateLocalPos1Attr(Gf.Vec3f(0))
    a.body("barrel", [0, 0, 0.018], 0.012)
    hexagon("barrel", 0.009, 0.003)
    b = a.body("carrier", [0, 0, 0.025], 0.001)
    mass = UsdPhysics.MassAPI(b)
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(1e-07))
    mass.CreateCenterOfMassAttr(Gf.Vec3f(0))
    a.body("jam_nut", [0, 0, 0.025], 0.012)
    hexagon("jam_nut", 0.0066, 0.0026)
    a.body("spring_washer", [0, 0, 0.0216], 0.001)
    a.geom("spring_washer", [0, 0, 0], [0.0076, 0.0015], "cylinder")
    a.joint("setting", "base", "barrel", [0, 0, 0.018], axis=(0, 0, 1), limits=(-3.1, 3.1), d=0.35)
    a.joint(
        "advance",
        "barrel",
        "carrier",
        [0, 0, 0.025],
        axis=(0, 0, 1),
        limits=(-0.0006, 0.0002),
        d=0.0,
        linear=True,
    )
    a.joint("thread_turn", "carrier", "jam_nut", [0, 0, 0.025], axis=(0, 0, 1), limits=(-0.25, 1.15), d=0.9)
    a.joint(
        "washer",
        "barrel",
        "spring_washer",
        [0, 0, 0.0216],
        axis=(0, 0, 1),
        limits=(-0.0006, 0.0),
        k=4000.0,
        d=3.0,
        linear=True,
    )
    root = fixed.GetPrim()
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
    for name, drag in [("setting", s["barrel_drag_Nm"]), ("thread_turn", s["thread_drag_Nm"])]:
        UsdPhysics.DriveAPI(stage.GetPrimAtPath(ROOT + "/Joints/" + name), "angular").CreateMaxForceAttr(drag)
    j = stage.GetPrimAtPath(ROOT + "/Joints/advance")
    physx(
        j,
        "PhysxMimicJointAPI:rotX",
        {
            "physxMimicJoint:rotX:gearing": (Sdf.ValueTypeNames.Float, s["pitch_m_rad"] * math.pi / 180),
            "physxMimicJoint:rotX:offset": (Sdf.ValueTypeNames.Float, 0.0),
        },
    )
    j.CreateRelationship("physxMimicJoint:rotX:referenceJoint", custom=False).SetTargets(
        [ROOT + "/Joints/thread_turn"]
    )
    a.body("holder", [0, -0.036, 0.018], 0.06)
    for side in (-1, 1):
        # Three degrees of draft on each side gives the flats relief on withdrawal.
        a.geom("holder", [side * 0.01075, 0, 0], [0.0025, 0.024, 0.004], yaw=-side * 3.0)
    a.geom("holder", [0, -0.013, 0], [0.0234, 0.004, 0.004])
    a.geom("holder", [0, -0.014, 0.008], [0.024, 0.004, 0.016])
    a.geom("holder", [s["handle_side"] * 0.018, -0.014, 0], [0.026, 0.004, 0.004])
    a.geom("holder", [s["handle_side"] * 0.028, -0.014, 0.008], [0.006, 0.004, 0.016])
    a.joint(
        "guide", "base", "holder", [0, -0.036, 0.018], axis=(0, 1, 0), limits=(0, 0.036), linear=True, d=8.0
    )
    thread = UsdPhysics.DriveAPI(stage.GetPrimAtPath(ROOT + "/Joints/thread_turn"), "angular")
    thread.CreateTargetVelocityAttr(-0.003)
    return {}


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

    def band(path, pos, radius, width, tilt=0, yaw=0, mat=silver):
        ring = UsdGeom.Cylinder.Define(A.stage, ROOT + "/" + path)
        ring.CreateRadiusAttr(radius)
        ring.CreateHeightAttr(width)
        ring.AddTranslateOp().Set(Gf.Vec3d(*pos))
        ring.AddRotateZOp().Set(float(yaw))
        ring.AddRotateXOp().Set(float(tilt))
        UsdShade.MaterialBindingAPI.Apply(ring.GetPrim()).Bind(mat)

    band("jam_nut/Thread", (0, 0, 0.00265), 0.0038, 0.0002, mat=teal)
    band("jam_nut/Bore", (0, 0, 0.00278), 0.0028, 0.0001)
    for i in range(3):
        A.box(
            ROOT + f"/holder/Rib{i}",
            (0.028 * s["handle_side"], -0.015 + i * 0.001, 0.0161),
            (0.005, 0.0005, 0.0002),
            teal,
            0.00005,
        )


def build_scene(A, spec, backdrop=True):
    local = dict(spec)
    build(A.stage, local)
    trim(A, local)
    orient_fixture(A.stage, spec)
    S.add_station(A, spec, cabinet=True)
    if backdrop:
        clinic(A)
    return {"seed": spec["seed"]}
