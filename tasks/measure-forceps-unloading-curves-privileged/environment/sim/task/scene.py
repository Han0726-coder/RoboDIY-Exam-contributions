"""A free four-body forceps on a load-cell bench. All dimensional helpers use mm."""

import math
from functools import lru_cache

import numpy as np
from pxr import Gf, PhysxSchema, PhysicsSchemaTools, UsdGeom, UsdPhysics as P, UsdShade
from scipy.spatial.transform import Rotation
from robodiy_sim import author as S

TASK_ID = "measure-forceps-unloading-curves"
TITLE = "Measure forceps unloading curves"
GOAL = "Record three complete unloading curves of the forceps on the test pin."
LEVEL = "hard"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT
TOP = 0.872
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((0.71, -0.94, 1.37), (0.27, -0.125, 1.065), 30.0)
PIP_OFF = (-0.128, -0.220, 0.09)
PIP_FOCAL = 43.5
HDRI = S.SKIES + "/Indoor/hospital_room_4k.hdr"
PARTS = {k: ROOT + "/Instrument/" + k for k in ("jawA", "armA", "jawB", "armB")}
SEALABLE = dict.fromkeys(PARTS, False)
DECLARED_JOINTS = [ROOT + "/Mechanism/"]
PROBE = ROOT + "/Sensor/Pin"
FAST_CONTACTS = True
HZ = 240
OFFSET = 0.00025
SIGNS = {"A": -1, "B": 1}


def make_spec(seed, variant=None):
    rng = np.random.default_rng(seed)
    return dict(
        seed=int(seed),
        robot_base=[0.0, 0.0, TOP + 0.008],
        clear_top_z=TOP + 0.035,
        station=dict(
            center_xy=[-0.02, -0.60], top_z=TOP + 0.32, opening=[0.25, 0.15], depth=0.27
        ),
        origin=[float(rng.uniform(0.36, 0.4)), float(rng.uniform(-0.025, 0.025)), TOP],
        yaw_deg=float(rng.uniform(-6, 6)),
        spring=float(rng.uniform(10.0, 12.0)),
        hidden=["spring"],
    )


def workspace(spec):
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [0.86, 1.56]}


def mm(v):
    return tuple(float(x) * 0.001 for x in v)


def point(spec, x, y, z):
    r = Rotation.from_euler("z", spec["yaw_deg"], degrees=True)
    return np.array(spec["origin"]) + r.apply(mm((x, y, z)))


def body(A, key, xyz, yaw, side):
    arm = key.startswith("arm")
    prim = S.rigid(A, PARTS[key], xyz, yaw, 0.014 if arm else 0.006)
    rb = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
    rb.CreateSolverPositionIterationCountAttr(128)
    mass = P.MassAPI.Apply(prim)
    mass.CreateCenterOfMassAttr(
        Gf.Vec3f(*mm((57, side * 10, 0) if arm else (-14, -side, 0)))
    )
    inertia = (
        (3.5, 11.5, 12.5)
        if arm
        else ((0.015, 1.2, 1.2) if side < 0 else (0.015, 7.2, 7.2))
    )
    mass.CreateDiagonalInertiaAttr(Gf.Vec3f(*(x * 1e-6 for x in inertia)))
    mass.CreatePrincipalAxesAttr(Gf.Quatf(1))
    return PARTS[key]


def rod(A, path, a, b, radius, material, physics):
    a, b = np.array(a), np.array(b)
    length = float(np.linalg.norm(b - a))
    g = UsdGeom.Capsule.Define(A.stage, path)
    g.CreateAxisAttr("Z")
    g.CreateRadiusAttr(radius * 0.001)
    g.CreateHeightAttr(length * 0.001)
    g.AddTranslateOp().Set(Gf.Vec3d(*mm((a + b) / 2)))
    rotation = Gf.Rotation(Gf.Vec3d(0, 0, 1), Gf.Vec3d(*map(float, b - a)))
    g.AddOrientOp().Set(Gf.Quatf(rotation.GetQuat()))
    UsdShade.MaterialBindingAPI.Apply(g.GetPrim()).Bind(material)
    A.make_collider(g.GetPrim(), physics, OFFSET)


def block(A, path, center, size, material, physics):
    A.box(path, mm(center), mm(size), material, 0.00012)
    A.collider_box(path + "Col", mm(center), mm(size), physics, OFFSET)


def rack(A, arm, s, material, physics):
    pitch = 2.5
    run = 1.8 * pitch / 2.35
    end = 0.5 * pitch + run
    block(
        A,
        arm + "/Rail",
        (55, s * (11 - end) / 2, -s * 1.185),
        (3.8, 11 + end, 0.55),
        material,
        physics,
    )
    profile = [(0, 0.91), (0, -0.49), (0.16, -0.49), (run, 0.91)]
    for i in range(3):
        start = (i - 0.5) * pitch - 0.075
        pts = [
            mm((x, s * (start - y), -s * z)) for x in (53.1, 56.9) for y, z in profile
        ]
        A.make_collider(A.hull(arm + f"/Tooth{i}", pts, material), physics, OFFSET)


def joint(A, kind, parent, child, x):
    j = kind.Define(A.stage, DECLARED_JOINTS[0] + child)
    j.CreateBody0Rel().SetTargets([PARTS[parent]])
    j.CreateBody1Rel().SetTargets([PARTS[child]])
    j.CreateLocalPos0Attr(Gf.Vec3f(x, 0, 0))
    j.CreateLocalPos1Attr(Gf.Vec3f(0))
    j.CreateLocalRot0Attr(Gf.Quatf(1))
    j.CreateLocalRot1Attr(Gf.Quatf(1))
    j.CreateCollisionEnabledAttr(False)
    return j


def drive(j, axis, k, d, limit, angle=0.0):
    api = P.DriveAPI.Apply(j.GetPrim(), axis)
    api.CreateTypeAttr("force")
    api.CreateStiffnessAttr(math.radians(k))
    api.CreateDampingAttr(math.radians(d))
    api.CreateMaxForceAttr(limit)
    api.CreateTargetPositionAttr(math.degrees(angle))


def instrument(A, spec):
    metal = A.pmat("Instrument", 0.9, 0.9, "min")
    gear = A.pmat("Catch", 0.2, 0.2, "min")
    steel = A.mat("SatinSteel", (0.56, 0.61, 0.67), 0.32, 0.58)
    brass = A.mat("Brass", (0.82, 0.47, 0.13), 0.35, 0.45)
    for label, s in SIGNS.items():
        tint = A.mat(
            "Handle" + label,
            (0.08, 0.44, 0.65) if s < 0 else (0.93, 0.40, 0.095),
            0.36,
            0.32,
        )
        angle = spec["yaw_deg"] + math.degrees(0.06 * s)
        jaw = body(A, "jaw" + label, point(spec, 0, 0, 1.5), angle, s)
        if s < 0:
            block(
                A,
                jaw + "/Pivot",
                (0, 0, 0),
                (math.sqrt(32), math.sqrt(32), 3),
                brass,
                metal,
            )
        block(A, jaw + "/Tip", (-25, -s * 1.2, 0), (34, 2.4, 2.7), steel, metal)
        rod(A, jaw + "/Neck", (-9, -1.2 * s, 0), (10, 1.7 * s, 0), 1.4, steel, metal)
        root = point(spec, 10 * math.cos(0.06), s * 10 * math.sin(0.06), 1.5)
        arm = body(A, "arm" + label, root, angle + math.degrees(0.038 * s), s)
        rod(A, arm + "/Stem", (0, s * 1.7, 0), (67.5, s * 14, 0), 1.4, tint, metal)
        angles = np.linspace(0, 2 * math.pi, 25)
        ring = [
            (78 + 10.5 * math.cos(t), 15 * s + 10.5 * math.sin(t), 0) for t in angles
        ]
        for i, (a, b) in enumerate(zip(ring, ring[1:])):
            rod(A, arm + f"/Ring{i}", a, b, 1.5, tint, metal)
        rack(A, arm, s, tint, gear)
        other = "armB" if s < 0 else "armA"
        P.FilteredPairsAPI.Apply(
            A.stage.GetPrimAtPath(jaw)
        ).CreateFilteredPairsRel().AddTarget(PARTS[other])
    hinge = joint(A, P.RevoluteJoint, "jawA", "jawB", 0.0)
    hinge.CreateAxisAttr("Z")
    hinge.CreateLowerLimitAttr(0.0)
    hinge.CreateUpperLimitAttr(math.degrees(0.65))
    drive(hinge, "angular", 0, 0.0009, 1)
    for label, s in SIGNS.items():
        link = joint(A, P.Joint, "jaw" + label, "arm" + label, 0.01)
        for axis in "XYZ":
            limit = P.LimitAPI.Apply(link.GetPrim(), "trans" + axis)
            limit.CreateLowAttr(1.0)
            limit.CreateHighAttr(-1.0)
        drive(link, "rotX", 6, 0.002, 10)
        drive(link, "rotY", 18, 0.01, 10)
        drive(link, "rotZ", spec["spring"], 0.008, 10, s * 0.038)


def build_scene(A, spec, backdrop=True):
    pad = A.mat("BenchTop", (0.16, 0.22, 0.26), 0.62)
    frame = A.mat("Frame", (0.36, 0.41, 0.46), 0.45, 0.25)
    edge = A.mat("SensorTrim", (0.08, 0.68, 0.59), 0.42, 0.1)
    bench = A.pmat("Bench", 0.28, 0.28, "min")
    block(A, ROOT + "/Bench/Deck", (260, 0, 852), (1100, 900, 40), pad, bench)
    for x in (-190, 710):
        for y in (-350, 350):
            A.box(
                ROOT + f"/Stand/Leg{x + 200}_{y + 400}",
                mm((x, y, 416)),
                (0.065, 0.065, 0.832),
                frame,
            )
    A.box(ROOT + "/Ground", (0.1, 0, -0.03), (5.0, 5.0, 0.06), frame)
    A.collider_box(ROOT + "/GroundCol", (0.1, 0, -0.03), (5.0, 5.0, 0.06), bench)
    center = point(spec, -38, 0, 0)
    A.prism(ROOT + "/Sensor/Face", center, (0.009), 0.00004, edge, n=48, axis="Z")
    pin = A.mat("LoadPin", (0.99, 0.75, 0.17), 0.3, 0.5)
    rod(
        A,
        PROBE,
        center * 1000,
        center * 1000 + [0, 0, 6.95],
        1.05,
        pin,
        A.pmat("LoadCell", 0.2, 0.2, "min"),
    )
    instrument(A, spec)
    return {"station": S.add_station(A, spec)}


def add_lights(A, spec):
    return S.add_rect_lights(
        A,
        [
            ("High", (0.3, 0.1, 3.2), (1.8, 0.5), 4200.0, 6200.0),
            ("Key", (1.9, -1.2, 2.0), (1.2, 0.9), 2100.0, 5600.0),
            ("Fill", (-0.9, 0.9, 1.9), (1.0, 0.6), 1600.0, 4800.0),
            ("Bench", (0.19, -0.45, 1.40), (0.5, 0.32), 1350.0, 5300.0),
        ],
        (0.4, 0, 0.95),
        dome=(HDRI, 650.0, 60.0),
    )


def pip_focus(env):
    # The video inset stays on the instrument while the hand moves above it.
    return point(env.spec, 46, 0, 5)


def CAMERAS(spec):
    return {
        "overview": MAIN_CAM,
        "top": ((0.41, 0.001, 1.32), (0.41, 0, TOP), 44.0),
        "catch": ((0.45, -0.24, 0.993), (0.45, 0, TOP), 49.0),
    }


def name_of(path):
    if path == PROBE:
        return "probe"
    if "/Bench/" in path:
        return "bench"
    return None


def public_inventory(open_set=True):
    return [
        dict(
            id="T00",
            name="stock fingers",
            kind="parallel_jaw",
            notes="Franka Hand, 0-80 mm opening",
        )
    ]


def poses():
    from omni.physx import get_physx_interface

    result = {}
    for name, path in PARTS.items():
        state = get_physx_interface().get_rigidbody_transformation(path)
        if not state["ret_val"]:
            raise RuntimeError("No pose for " + path)
        result[name] = (
            np.asarray(state["position"]),
            Rotation.from_quat(list(state["rotation"])).as_matrix(),
        )
    return result


def markers(state):
    out = {}
    for label, s in SIGNS.items():
        p, r = state["arm" + label]
        out["ring" + label] = p + r @ [0.078, s * 0.015, 0]
        out["rack" + label] = p + 0.055 * r[:, 0]
    return out


def privileged_observation(env):
    state = poses()
    return dict(
        objects={
            **{
                k: dict(pos=p.tolist(), rotation=r.tolist())
                for k, (p, r) in state.items()
            },
            **{k: p.tolist() for k, p in markers(state).items()},
            "ring_od": 0.024,
            "ring_id": 0.018,
            "tooth_pitch": 0.0025,
            "tooth_overlap": 0.00098,
            "jaw_length": 0.042,
        },
        fixtures=dict(
            table_z=TOP,
            base=env.spec["robot_base"],
            pin_base=point(env.spec, -38, 0, 0).tolist(),
            pin_diameter=0.0021,
            pin_height=0.008,
            station=env.spec["station"],
        ),
    )


@lru_cache(maxsize=1024)
def collider(index):
    return str(PhysicsSchemaTools.intToSdfPath(index))


def channels(env):
    # The platform hook supplies body names. Resolve individual shapes to
    # separate tooth contact from two rings touching on the same bodies.
    headers, data = env.sim_if.get_contact_report()
    forces = [0.0] * 5
    for h in headers:
        if not h.num_contact_data:
            continue
        a, b = collider(h.collider0), collider(h.collider1)
        if PROBE in (a, b):
            other = b if a == PROBE else a
            i = (
                0
                if other == PARTS["jawA"] + "/TipCol"
                else 1
                if other == PARTS["jawB"] + "/TipCol"
                else 4
            )
        elif "/Tooth" in a and "/Tooth" in b:
            i = 2
        elif ("/Franka/" in a or "/Franka/" in b) and (
            "/Instrument/" in a or "/Instrument/" in b
        ):
            i = 3
        else:
            continue
        for j in range(
            h.contact_data_offset, h.contact_data_offset + h.num_contact_data
        ):
            forces[i] += HZ * math.hypot(*data[j].impulse)
    return forces


def on_contact_wants(a, b):
    return a in PARTS or b in PARTS or "probe" in (a, b)


def on_contact(env, n0, n1, points):
    step = int(env.world.current_time_step_index)
    if not hasattr(env, "forceps_samples"):
        env.forceps_samples = {}
    if step in env.forceps_samples:
        return
    state = poses()
    mark = markers(state)
    R = state["jawA"][1]
    axis = state["jawB"][1][:, 0]
    rack = 1000 * (R[:, 1] @ (mark["rackA"] - mark["rackB"]))
    gap = 84 * math.sin(0.5 * math.atan2(R[:, 1] @ axis, R[:, 0] @ axis))
    span = 1000 * np.linalg.norm(mark["ringA"] - mark["ringB"])
    env.forceps_samples.pop(step - 8, None)
    env.forceps_samples[step] = [
        round(float(x), 6) for x in (rack, gap, span, *channels(env))
    ]


def extra_state(env):
    # A missing tick cannot contribute to a hold, a sweep or a free dwell.
    step = int(env.world.current_time_step_index)
    samples = getattr(env, "forceps_samples", {})
    window = [samples.get(i) for i in range(step - 7, step + 1)]
    return {"forceps_tick": step, "forceps_samples": window}
