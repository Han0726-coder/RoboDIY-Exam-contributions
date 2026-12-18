TASK_ID = "remove-the-segmented-vial-crimp"
TITLE = "Remove the segmented vial crimp"
GOAL = "Remove the entire crimped aluminium closure and place it in the tray with the skirt attached."
LEVEL = "hard"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.8
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.14, -0.89, 1.55), (0.3, -0.055, 1.12), 23)
PIP_OFF = (0.085, -0.081, 0.066)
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
    return np.array(env.part_state(MAIN)["pos"]) + [0, 0, 0.002]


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
            "physxRigidBody:solverPositionIterationCount": (Sdf.ValueTypeNames.Int, 64),
            "physxRigidBody:solverVelocityIterationCount": (Sdf.ValueTypeNames.Int, 48),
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


MAIN = "cap"
PARTS = {
    n: ROOT + "/" + n
    for n in [
        "cap",
        "tab0",
        "tab2",
        "tab3",
        "tab4",
        "tab5",
        "tab6",
        "tab7",
        "tab8",
        "tab9",
        "tab10",
        "tab11",
        "tab1",
    ]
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
        tray_half=[0.022, 0.022],
        friction=0.35,
        part_names=list(PARTS),
        main_part=MAIN,
        physics_dt=1 / 240,
    )
    s.update(yield_torque=float(rng.uniform(0.006, 0.008)))
    s["dimensions"] = dict(cap_radius=0.0125, neck_radius=0.009, lip_radius=0.011, skirt_height=0.008)
    s["mechanism_joints"] = [
        ROOT + "/Joints/" + n
        for n in [
            "bend0",
            "bend1",
            "bend2",
            "bend3",
            "bend4",
            "bend5",
            "bend6",
            "bend7",
            "bend8",
            "bend9",
            "bend10",
            "bend11",
        ]
    ]
    s["fixture_yaw"] = math.radians(float(rng.uniform(-16, 16)))
    s["hidden"] = ["post_index", "yield_torque"]
    s["post_index"] = int(rng.integers(2))
    sites = [[0.13, 0.025 + sign * 0.037] for sign in (-1, 1)]
    s["dock_sites"] = [world_xy(s, p) for p in sites]
    s["destination_local"] = sites[s["post_index"]]
    s["destination_xy"] = s["dock_sites"][s["post_index"]]
    return s


def build(stage, s):
    bench(stage, s)
    a = Author(stage, s)
    dx, dy = s["destination_local"]
    # Rest the cap disk on a tray boss so the crimped tabs hang free.
    a.geom(None, [dx, dy, 0.006], [0.006, 0.012], "cylinder")
    for z, r, h in [(0.017, 0.016, 0.034), (0.039, 0.009, 0.01)]:
        a.geom(None, [0, 0, z], [r, h], "cylinder")
    # A rolled glass bead has a lead-in under its rim. A sharp square
    # shoulder traps the return folds against a face with no radial slope.
    bead = UsdGeom.Mesh.Define(stage, ROOT + "/Fixtures/Bead")
    count = 48
    profile = [(0.009, 0.0415), (0.011, 0.0430), (0.011, 0.0445)]
    pts = []
    for radius, height in profile:
        for j in range(count):
            theta = 2 * math.pi * j / count
            pt = a.world([radius * math.cos(theta), radius * math.sin(theta), height])
            pts.append(Gf.Vec3f(*map(float, pt)))
    faces = [list(reversed(range(count))), list(range(2 * count, 3 * count))]
    for k in range(2):
        for j in range(count):
            lo = k * count + j
            hi = k * count + (j + 1) % count
            faces.append([lo, hi, hi + count, lo + count])
    bead.CreatePointsAttr(pts)
    bead.CreateFaceVertexCountsAttr([len(face) for face in faces])
    bead.CreateFaceVertexIndicesAttr([v for face in faces for v in face])
    bead.CreateSubdivisionSchemeAttr("none")
    bead.CreateDisplayColorAttr([Gf.Vec3f(0.15, 0.55, 0.75)])
    rim = bead.GetPrim()
    UsdPhysics.CollisionAPI.Apply(rim).CreateCollisionEnabledAttr(True)
    UsdPhysics.MeshCollisionAPI.Apply(rim).CreateApproximationAttr("convexHull")
    physx(
        rim,
        "PhysxCollisionAPI",
        {
            "physxCollision:contactOffset": (Sdf.ValueTypeNames.Float, 0.0001),
            "physxCollision:restOffset": (Sdf.ValueTypeNames.Float, 0.0),
        },
    )
    UsdShade.MaterialBindingAPI.Apply(rim).Bind(a.mat, materialPurpose="physics")
    a.body("cap", [0, 0, 0.047], 0.007)
    a.geom("cap", [0, 0, 0], [0.0125, 0.0016], "cylinder")
    for i in range(12):
        t = 2 * math.pi * i / 12
        n = f"tab{i}"
        p = [0.012 * math.cos(t), 0.012 * math.sin(t), 0.046]
        a.body(n, p, 0.0008)
        a.geom(n, [0, 0, -0.004], [0.0014, 0.0056, 0.008], yaw=math.degrees(t))
        a.geom(
            n,
            [-0.00095 * math.cos(t), -0.00095 * math.sin(t), -0.007],
            [0.0033, 0.0046, 0.0014],
            yaw=math.degrees(t),
        )
        a.joint(
            f"bend{i}",
            "cap",
            n,
            p,
            axis=(-math.sin(t), math.cos(t), 0),
            limits=(-0.9, 0.9),
            k=0.070,
            d=0.00006,
            plastic=s["yield_torque"],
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

    x, y = s["source_xy"]
    band("Fixtures/Label", (x, y, TABLE_Z + 0.016), 0.0161, 0.016)
    for k in range(3):
        band(f"Fixtures/Stripe{k}", (x, y, TABLE_Z + 0.010 + 0.003 * k), 0.0162, 0.0009, mat=teal)
    band("cap/Seal", (0, 0, 0.0009), 0.008, 0.0003, mat=teal)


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
