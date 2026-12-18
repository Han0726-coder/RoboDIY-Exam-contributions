TASK_ID = "remove-the-service-module"
TITLE = "Remove the service module"
GOAL = "Free the wheelchair service module and place it upright in the receiving tray without overloading the stops."
LEVEL = "medium"
import math
import numpy as np
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade
from robodiy_sim import author as S

ROOT = S.ROOT
Z = TABLE_Z = 0.8
TOOL_NAMES = {"T00": "stock fingers"}
Q0 = [0, -0.45, 0, -2.25, 0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.18, -0.87, 1.57), (0.29, -0.06, 1.12), 24)
PIP_OFF = (0.115, -0.078, 0.066)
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
    return np.array(env.part_state(MAIN)["pos"]) + [0, 0, 0.013]


def privileged_observation(env):
    s = env.spec
    fixtures = {
        "source_xy": s["source_xy"],
        "fixture_yaw": s["fixture_yaw"],
        "worktop_z": TABLE_Z,
        "tray_half": s["tray_half"],
    }
    objects = {n: env.part_state(n) for n in PARTS}
    fixtures["destination_xy"] = s["destination_xy"]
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
    x, y = spec["destination_xy"]
    hx, hy = spec["tray_half"]
    for i, (pos, size) in enumerate(
        [
            ([x - hx, y, TABLE_Z + 0.003], [0.004, 2 * hy, 0.006]),
            ([x + hx, y, TABLE_Z + 0.003], [0.004, 2 * hy, 0.006]),
            ([x, y - hy, TABLE_Z + 0.003], [2 * hx, 0.004, 0.006]),
            ([x, y + hy, TABLE_Z + 0.003], [2 * hx, 0.004, 0.006]),
        ]
    ):
        shape(stage, ROOT + f"/TrayWall{i}", pos, size, m, color=(0.4, 0.5, 0.55))


PARTS = {"module": ROOT + "/Module", **{f"tab{i}": ROOT + f"/Tab{i}" for i in range(4)}}
SEALABLE = dict.fromkeys(PARTS, False)
MAIN = "module"


def spring(stage, path, parent, child, offset, sign, stroke, stiffness, collisions=False, damping=0.6):
    j = UsdPhysics.PrismaticJoint.Define(stage, path)
    j.CreateBody0Rel().SetTargets([parent])
    j.CreateBody1Rel().SetTargets([child])
    j.CreateLocalPos0Attr(Gf.Vec3f(*map(float, offset)))
    j.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    j.CreateAxisAttr("Y")
    j.CreateLowerLimitAttr(-stroke if sign == 1 else 0.0)
    j.CreateUpperLimitAttr(0.0 if sign == 1 else stroke)
    j.CreateCollisionEnabledAttr(collisions)
    d = UsdPhysics.DriveAPI.Apply(j.GetPrim(), "linear")
    d.CreateTypeAttr("force")
    d.CreateTargetPositionAttr(0.0)
    d.CreateTargetVelocityAttr(0.0)
    d.CreateStiffnessAttr(float(stiffness))
    d.CreateDampingAttr(float(damping))
    return j


def author_stepped(stage, spec):
    bench(stage, spec)
    m = material(stage, "Contact", 0.35)
    x, y = spec["source_xy"]
    base = ROOT + "/Module"
    body(stage, base, [x, y, TABLE_Z + 0.006], 0.115)
    shape(stage, base + "/Floor", [0, 0, -0.004], [0.052, 0.028, 0.002], m)
    shape(stage, base + "/Centre", [0, 0, 0], [0.02, 0.028, 0.01], m)
    for s in [-1, 1]:
        shape(stage, base + f"/End{s + 1}", [s * 0.0245, 0, 0], [0.003, 0.028, 0.01], m)
        shape(stage, ROOT + f"/Rib{s + 1}", [x, y + s * 0.023, TABLE_Z + 0.018], [0.014, 0.01, 0.036], m)
    for i, t in enumerate(spec["tabs"]):
        s = t["side"]
        xx = t["end"] * spec["span"]
        stroke = t["stroke"]
        path = ROOT + f"/Tab{i}"
        # The short bridge has a full-height backing foot. The opposite
        # recessed foot leaves room for the longer latch stroke.
        height = 0.0172 if t["end"] == spec["short_end"] else 0.007
        shape(
            stage,
            ROOT + f"/Foot{i}",
            [x + xx + t["end"] * 0.0165, y + s * 0.026, TABLE_Z + height / 2],
            [0.024, 0.010, height],
            m,
            color=(0.32, 0.4, 0.43),
        )
        offset = [xx, s * 0.018, 0]
        body(stage, path, [x + xx, y + s * 0.018, TABLE_Z + 0.006], 0.007)
        shape(stage, path + "/Pad", [0, 0, 0.011], [0.006, 0.0034, 0.018], m)
        shape(stage, path + "/Grip", [0, s * 0.0022, 0.0185], [0.006, 0.0018, 0.002], m)
        shape(stage, path + "/Hook", [0, s * 0.0022, 0.005], [0.006, 0.006, 0.0036], m)
        spring(stage, ROOT + f"/Joints/Tab{i}", base, path, offset, s, stroke + 0.001, t["stiffness"], True)
        shape(
            stage,
            base + f"/Stop{i}",
            [xx, s * (0.018 - stroke - 0.0017 - 0.0005), 0.011],
            [0.006, 0.001, 0.012],
            m,
            color=(0.8, 0.45, 0.15),
        )
        shape(
            stage,
            ROOT + f"/Bridge{i}",
            [x + xx, y + s * (0.0281 - stroke), TABLE_Z + 0.0155],
            [0.0094, 0.008, 0.0034],
            m,
        )


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    xy = rng.uniform(-0.026, 0.026, 2) + [0.42, -0.08]
    spec = {
        "task": TASK_ID,
        "kind": "stepped",
        "seed": seed,
        "units": "m",
        "source_xy": xy.tolist(),
        "worktop_z": TABLE_Z,
        "robot_base": [0, 0, TABLE_Z + 0.012],
        "clear_top_z": TABLE_Z + 0.14,
        "station": {
            "center_xy": [0.12, -0.6],
            "top_z": TABLE_Z + 0.3,
            "opening": [0.25, 0.15],
            "depth": 0.27,
        },
        "main_part": "module",
        "part_names": list(PARTS),
        "mechanism_joints": [ROOT + f"/Joints/Tab{i}" for i in range(4)],
        "physics_dt": 1 / 240,
    }
    span = float(rng.uniform(0.0178, 0.0194))
    deep_end = int(rng.choice([-1, 1]))
    tabs = []
    for side in [-1, 1]:
        for end in [-1, 1]:
            stroke = float(rng.uniform(0.005, 0.006) if end == deep_end else rng.uniform(0.0023, 0.0031))
            tabs.append(
                {"side": side, "end": end, "stroke": stroke, "stiffness": float(rng.uniform(270, 510))}
            )
    spec.update(
        tray_half=[0.035, 0.032],
        span=span,
        tabs=tabs,
        position_tolerance_m=0.01,
    )
    s = spec
    s["tab_stiffness"] = [v["stiffness"] for v in tabs]
    s["dimensions"] = dict(
        half_span=s["span"],
        pad_size=[0.006, 0.0034, 0.018],
        grip_projection=0.0014,
    )
    s["fixture_yaw"] = math.radians(float(rng.uniform(-12, 12)))
    s["hidden"] = ["short_end", "tab_stiffness"]
    s["short_end"] = -deep_end
    s["destination_local"] = [0.125, 0.015]
    s["destination_xy"] = world_xy(s, s["destination_local"])
    return s


def build(stage, s):
    author_stepped(stage, s)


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
    for i in range(4):
        A.box(ROOT + f"/Tab{i}/Thumb", (0, 0, 0.0201), (0.0055, 0.003, 0.0003), teal, 0.0001)
    for k in range(4):
        A.box(
            ROOT + f"/Module/Vent{k}",
            (-0.006 + 0.004 * k, 0, 0.0051),
            (0.001, 0.018, 0.0002),
            silver,
            0.00005,
        )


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
