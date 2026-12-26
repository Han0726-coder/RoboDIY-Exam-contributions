"""OmniGibson backend: a task whose robodiy.json says "simulator": "omnigibson" runs in a BEHAVIOR-1K house.

OmniGibson (BEHAVIOR-1K 3.9.2, in the platform image) starts the app and loads the house and the task's BEHAVIOR objects;
everything else is the Isaac runtime of every other task, unchanged: the Franka with its tools and printed designs, the
task's own parts (scene.build_scene through author.Author), Env (stepping, IK, guarded moves, jaws, suction, tool
service, wrist sensor, contacts, trace), the robot API, the cameras, the record and the replay.

Three adapters make the Isaac runtime work inside OmniGibson's simulator:
  - WorldShim: the World interface Env and the service use (step, current_time, current_time_step_index, scene.add,
    reset, play, pause, render). A physics step is one raw PhysX step (simulate + fetch_results at 1/240 s): OmniGibson's
    own step also refreshes its contact cache for its objects, which nothing here reads, at a third of the speed.
  - NP: a numpy view of an isaacsim object. OmniGibson runs isaacsim's tensor API with the torch backend, so the robot and
    the rigid prims take and return torch tensors; Env speaks numpy.
  - edits of the stage go inside og.sim.editing_usd() (OmniGibson refuses USD edits outside it).

The BEHAVIOR dataset (licence: no redistribution) is never in an image: each host downloads it once (`robodiy platform
data behavior`) and the task's sim service mounts it read-only at /opt/behavior-data (OMNIGIBSON_DATA_PATH).

A task's scene module, for this backend, also defines:
  OG_SCENE(spec) -> {"scene_model": "Beechwood_0_int", "load_room_instances": ["kitchen_0"],
                     "load_object_categories": [...] (optional), "not_load_object_categories": [...] (optional),
                     "remove_objects": [names of house objects to remove] (optional)}
  OG_OBJECTS(spec) -> [{"name", "category", "model", "position", "orientation" (xyzw), "scale", "fixed_base" (False),
                        "mass" (kg; else the dataset's density),
                        "part" (True: a workpiece the trace logs, the verifier reads; its root link is added to PARTS)}]
and, as for Isaac tasks, build_scene(A, spec, backdrop) for its own parts (station, fixtures, workpieces), add_lights
(may add nothing: the house is lit), PARTS, SEALABLE, name_of, make_spec, ...
"""
from __future__ import annotations
import os, sys
from pathlib import Path
import numpy as np

from robodiy_sim import paths

CACHE = paths.CACHE
DT = 1 / 240


# ------------------------------------------------------------------------------------------------- torch <-> numpy
def _to_np(x):
    import torch as th
    if isinstance(x, th.Tensor):
        return x.detach().cpu().numpy()
    if isinstance(x, tuple):
        return tuple(_to_np(v) for v in x)
    if isinstance(x, list):
        return [_to_np(v) for v in x]
    return x


def _to_t(x):
    import torch as th
    from isaacsim.core.utils.types import ArticulationAction
    if isinstance(x, np.ndarray):
        if x.dtype.kind in "iub":
            return th.as_tensor(x, dtype=th.long)
        return th.as_tensor(x, dtype=th.float32)
    if isinstance(x, ArticulationAction):
        return ArticulationAction(joint_positions=_to_t(x.joint_positions), joint_velocities=_to_t(x.joint_velocities),
                                  joint_efforts=_to_t(x.joint_efforts), joint_indices=_to_t(x.joint_indices))
    return x


_PLAIN = (int, float, str, bool, bytes, type(None), np.ndarray, np.generic, tuple, list, dict)


def _wrap(r):
    r = _to_np(r)
    return r if isinstance(r, _PLAIN) else NP(r)


class NP:
    """A numpy view of an isaacsim object (robot, rigid prim, articulation view, controller): arrays in, arrays out."""

    def __init__(self, obj):
        object.__setattr__(self, "_o", obj)

    def __getattr__(self, name):
        a = getattr(self._o, name)
        if callable(a) and not isinstance(a, type):
            def call(*args, **kw):
                return _wrap(a(*[_to_t(v) for v in args], **{k: _to_t(v) for k, v in kw.items()}))
            return call
        return _wrap(a)

    def __setattr__(self, name, value):
        setattr(self._o, name, value)


# ----------------------------------------------------------------------------------------------------------- world
class _SceneShim:
    def __init__(self):
        self.objects = []

    def add(self, obj):
        """Register an isaacsim prim (initialized at reset, or now if the simulation already plays); returns its numpy view."""
        import omnigibson as og
        self.objects.append(obj)
        if og.sim.is_playing():
            obj.initialize()
        return obj if isinstance(obj, NP) else NP(obj)


class WorldShim:
    """What Env and the service use of isaacsim's World, on OmniGibson's simulator."""

    def __init__(self, physics_dt=DT):
        from omni.physx import get_physx_simulation_interface
        self.dt = float(physics_dt)
        self._t = 0.0
        self._k = 0
        self._psi = get_physx_simulation_interface()
        self.scene = _SceneShim()

    @property
    def current_time(self):
        return self._t

    @property
    def current_time_step_index(self):
        return self._k

    def step(self, render=False):
        self._psi.simulate(self.dt, self._t)
        self._psi.fetch_results()
        self._t += self.dt
        self._k += 1
        if render:
            self.render()

    def render(self):
        import omnigibson as og
        before_render()
        og.sim.render()

    def reset(self):
        import omnigibson as og
        if not og.sim.is_playing():
            og.sim.play()
            after_play()
        for o in self.scene.objects:                  # (re)create the tensor views of every registered prim
            (o._o if isinstance(o, NP) else o).initialize()
        self._t = 0.0
        self._k = 0

    def play(self):
        import omnigibson as og
        og.sim.play()
        after_play()

    def pause(self):
        import omnigibson as og
        og.sim.pause()


# ------------------------------------------------------------------------------------------------------- the app
def start_app(out_dir, width=1920, height=1080):
    """Start OmniGibson's app (headless, physics and rendering at 240 Hz so that one simulator step is one physics step;
    rendering only when a camera is read), with the caches on the cache volume and the same worker-thread cap as Isaac
    tasks. Returns og.sim."""
    out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault("OMNIGIBSON_HEADLESS", "1")
    os.environ.setdefault("OMNIGIBSON_APPDATA_PATH", str(CACHE / "og_appdata"))
    if not Path(os.environ.get("OMNIGIBSON_DATA_PATH", "/opt/behavior-data"), "behavior-1k-assets").is_dir():
        raise SystemExit("the BEHAVIOR-1K dataset is not mounted (OMNIGIBSON_DATA_PATH, default /opt/behavior-data): "
                         "run `robodiy platform data behavior` once on this host and export ROBODIY_BEHAVIOR_DATA")
    import omnigibson as og
    from omnigibson.macros import gm
    with gm.unlocked():
        gm.HEADLESS = True
        gm.ENABLE_OBJECT_STATES = False
        gm.ENABLE_TRANSITION_RULES = False
        gm.USE_GPU_DYNAMICS = False
        gm.ENABLE_FLATCACHE = False
        gm.RENDER_VIEWER_CAMERA = False
    from robodiy_sim.build import PHYSICS_IN_MAIN_THREAD
    sys.argv += PHYSICS_IN_MAIN_THREAD                                 # Kit takes its settings from the command line
    og.launch(physics_dt=DT, rendering_dt=DT, sim_step_dt=DT, viewer_width=width, viewer_height=height)
    import carb
    st = carb.settings.get_settings()
    n = int(os.environ.get("ROBODIY_THREADS", "4"))
    for k, v in (("/plugins/omni.tbb.globalcontrol/maxThreadCount", n), ("/plugins/carb.tasking.plugin/threadCount", n),
                 ("/app/asyncRendering", False), ("/app/renderer/waitIdle", True),
                 ("/rtx/shaderDb/shaderCachePath", str(CACHE / "shadercache")),
                 ("/rtx/shaderDb/driverShaderCachePath", str(CACHE / "nv_shadercache"))):
        try:
            st.set(k, v)
        except Exception:
            pass
    return getattr(og, "app", None) or og.sim     # the SimulationApp (render_quality waits on app.update())


def _contact_report(stage, root):
    from pxr import Usd, UsdPhysics, PhysxSchema
    for prim in Usd.PrimRange(stage.GetPrimAtPath(root)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr(0.0)


def _loose_furniture(stage, own):
    """The bodies of a house's loose furniture of 10 kg or more: what is no wall or counter, has no doors or drawers (no joints), and is none of the task's own objects (own: their paths)."""
    from pxr import Usd, UsdPhysics
    loose = []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if not path.startswith("/World/scene_") or not prim.HasAPI(UsdPhysics.RigidBodyAPI) or "/".join(path.split("/")[:4]) in own: continue
        rb = UsdPhysics.RigidBodyAPI(prim); top = stage.GetPrimAtPath("/".join(path.split("/")[:4]))
        if rb.GetKinematicEnabledAttr().Get() or rb.GetRigidBodyEnabledAttr().Get() is False: continue
        if float(UsdPhysics.MassAPI(prim).GetMassAttr().Get() or 0.0) < 10.0 or any(p.IsA(UsdPhysics.Joint) for p in Usd.PrimRange(top)): continue
        loose.append(path)
    return loose


def _stand_still(stage, paths):
    """A prep table of 58 kg that only stands on the floor is a moving body in the dataset, and what lay on it crept by itself: a pan's lid by 0.06 mm/s, 15 mm in four minutes. So this
    furniture stands still, as the counters do, from where it has come to rest on the floor in the first second (a table came down by 15 mm). Tasks synced for 0.5.0."""
    from omni.physx import get_physx_interface
    from pxr import Gf, UsdGeom, UsdPhysics
    for path in paths:
        prim = stage.GetPrimAtPath(path); now = get_physx_interface().get_rigidbody_transformation(path)      # PhysX's own pose: the stage still has the dataset's
        if not now["ret_val"]: raise RuntimeError(f"no pose of {path}")
        x, y, z, w = now["rotation"]; T = Gf.Matrix4d(Gf.Rotation(Gf.Quatd(w, x, y, z)), Gf.Vec3d(*now["position"]))
        P = UsdGeom.XformCache().GetParentToWorldTransform(prim); at = (T * P.GetInverse()).ExtractTranslation(); r = (T * P.RemoveScaleShear().GetInverse()).ExtractRotationQuat()
        for op in UsdGeom.Xformable(prim).GetOrderedXformOps():        # the stage too: a body that stands still is drawn, and steered, from there
            if op.GetOpType() == UsdGeom.XformOp.TypeTranslate: op.Set(type(op.Get())(at))
            elif op.GetOpType() == UsdGeom.XformOp.TypeOrient: op.Set(type(op.Get())(r.GetReal(), *r.GetImaginary()))
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr().Set(True)


def _root_link(stage, obj_path):
    """The rigid body that carries an OmniGibson object's pose (its base link; for a single-body object, the object)."""
    from pxr import Usd, UsdPhysics
    for prim in Usd.PrimRange(stage.GetPrimAtPath(obj_path)):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            return str(prim.GetPath())
    return obj_path


def build_world(task, spec, backdrop=False, physics_dt=DT):
    """The BEHAVIOR house and the task's BEHAVIOR objects (OmniGibson), then the Franka, its tools and the task's own parts
    (the same code as build.build_world). Returns the same dict of handles (world = WorldShim, robot = numpy view)."""
    import omnigibson as og
    import omni.usd
    from omnigibson.scenes import InteractiveTraversableScene
    from omnigibson.objects import DatasetObject
    from isaacsim.robot.manipulators.examples.franka import Franka
    from pxr import Usd, UsdPhysics, PhysxSchema
    from robodiy_sim import author as S
    from robodiy_sim.build import robodojo_assets
    sc = dict(task.OG_SCENE(spec))
    kw = {k: sc[k] for k in ("load_room_instances", "load_object_categories", "not_load_object_categories") if sc.get(k)}
    scene = InteractiveTraversableScene(scene_model=sc["scene_model"], **kw)
    og.sim.import_scene(scene)
    og.sim._disable_usd_guard()           # the Isaac runtime edits USD anywhere (tools, printed designs, settings)
    og.sim.stop()                         # poses set while stopped are the authored ones: they survive play()
    gone = [o for o in (scene.object_registry("name", n) for n in sc.get("remove_objects", [])) if o is not None]
    if gone:                              # objects of the house the task does without (a chair in the robot's way)
        og.sim.batch_remove_objects(gone)
    import torch as th
    og_objs = {}
    for o in (task.OG_OBJECTS(spec) if hasattr(task, "OG_OBJECTS") else []):
        obj = DatasetObject(name=o["name"], category=o["category"], model=o["model"], scale=o.get("scale"),
                            fixed_base=bool(o.get("fixed_base", False)))
        scene.add_object(obj)
        obj.set_position_orientation(position=th.as_tensor(o["position"], dtype=th.float32),
                                     orientation=th.as_tensor(o.get("orientation", [0, 0, 0, 1]), dtype=th.float32))
        og_objs[o["name"]] = (obj, o)
    stage = omni.usd.get_context().get_stage()
    world = WorldShim(physics_dt)
    info = {"og_scene": sc, "og_objects": {}}
    with og.sim.editing_usd():
        # contact reports: OmniGibson asks them of every body of the house (for its own contact cache, unused here);
        # keep them on the task's parts only (the robot and the tools have their own): a pair is reported if either
        # body asks, so what touches a part, the robot or a tool is still seen, at a fraction of the cost
        for prim in stage.Traverse():
            if str(prim.GetPath()).startswith("/World/scene_") and prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                prim.RemoveAPI(PhysxSchema.PhysxContactReportAPI)
        info["loose_furniture"] = _loose_furniture(stage, {obj.prim_path for obj, _ in og_objs.values()}) if S.synced_for(task) >= (0, 5, 0) else []
        for name, (obj, o) in og_objs.items():
            root = _root_link(stage, obj.prim_path)
            _contact_report(stage, obj.prim_path)
            info["og_objects"][name] = root
            if o.get("mass") is not None:               # the task's mass for it (overrides the dataset's density)
                UsdPhysics.MassAPI.Apply(stage.GetPrimAtPath(root)).CreateMassAttr(float(o["mass"]))
            if o.get("part", True):
                task.PARTS[name] = root
        A = S.Author(stage); S.EXACT_HULLS = S.synced_for(task) >= (0, 5, 0)
        info["scene"] = task.build_scene(A, spec, backdrop=backdrop)
        robot = Franka(prim_path="/World/Franka", name="franka", usd_path=str(robodojo_assets() / "Robots/franka/Franka.usd"),
                       position=np.array(spec["robot_base"]), end_effector_prim_name="panda_hand",
                       orientation=np.array(spec.get("robot_base_quat_wxyz", [1.0, 0.0, 0.0, 0.0])),   # a house is not built around +x
                       gripper_open_position=np.array([.04, .04]))
        for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Franka")):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI):
                PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
        groups = S.add_tools(A, "/World/Franka")
        info["lights"] = task.add_lights(A, spec) if hasattr(task, "add_lights") else None
        S.set_tool_state(stage, groups, "T00")
        for prim in stage.Traverse():                   # the same solver settings as Isaac tasks
            if prim.IsA(UsdPhysics.Scene):
                px = PhysxSchema.PhysxSceneAPI.Apply(prim)
                px.CreateEnableCCDAttr(False); px.CreateSolverTypeAttr("TGS"); px.CreateBounceThresholdAttr(0.2)
                px.CreateFrictionOffsetThresholdAttr(0.002); px.CreateFrictionCorrelationDistanceAttr(0.002)
                info["physics_scene"] = str(prim.GetPath())
    H = {"world": world, "stage": stage, "robot": NP(robot), "groups": groups, "info": info, "author": A,
         "og_scene": scene, "og_objects": {k: v[0] for k, v in og_objs.items()}, "simulator": "omnigibson"}
    if info["loose_furniture"]: H["settled"] = lambda: _stand_still(stage, info["loose_furniture"])      # after the first second (env.hold)
    if hasattr(task, "post_build"):                     # as in build.build_world: before the simulation plays
        with og.sim.editing_usd():
            info["post_build"] = task.post_build(H, spec)
    if S.EXACT_HULLS:
        with og.sim.editing_usd():
            info["exact_thin_hulls"] = S.exact_thin_hulls(stage)
    og.sim.play()
    after_play()
    robot.initialize()
    world.scene.objects.append(robot)
    from robodiy_sim import build as B
    B.BEFORE_RENDER = before_render
    B.WORLD_MATRIX = world_matrix
    return H


_RIGID = {}


def world_matrix(path):
    """4x4 world transform of a prim (column vectors). OmniGibson keeps PhysX's poses in Fabric, not in USD, so a prim
    that rides on a moving body (the wrist camera) is placed from that body's physics pose and the prim's fixed offset
    from it in USD."""
    import omni.usd
    from pxr import UsdGeom, UsdPhysics
    stage = omni.usd.get_context().get_stage()
    prim = stage.GetPrimAtPath(path)
    cache = UsdGeom.XformCache()
    Mp = np.array(cache.GetLocalToWorldTransform(prim), float).T
    anc = prim
    while anc.IsValid() and not anc.IsPseudoRoot() and not anc.HasAPI(UsdPhysics.RigidBodyAPI):
        anc = anc.GetParent()
    if not anc.IsValid() or anc.IsPseudoRoot():
        return Mp
    Ma = np.array(cache.GetLocalToWorldTransform(anc), float).T
    ap = str(anc.GetPath())
    if ap not in _RIGID:
        from isaacsim.core.prims import SingleRigidPrim
        r = SingleRigidPrim(prim_path=ap, name=f"wm_{len(_RIGID)}")
        r.initialize()
        _RIGID[ap] = NP(r)
    p, q = _RIGID[ap].get_world_pose()
    w, x, y, z = [float(v) for v in q]
    Rb = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                   [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                   [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    Mb = np.eye(4); Mb[:3, :3] = Rb; Mb[:3, 3] = np.asarray(p, float)
    return Mb @ (np.linalg.inv(Ma) @ Mp)


def after_play():
    """What the Isaac runtime expects of the simulator, set after every play(): no OmniGibson step callbacks, and USD
    edits allowed anywhere (OmniGibson's guard asks for og.sim.editing_usd(); the runtime toggles tools and mounts
    printed designs during the episode). Poses stay where OmniGibson keeps them (Fabric; turning PhysX's Fabric output
    off crashes OmniGibson at play): the runtime reads them through the tensor API, and world_matrix() for the one prim
    it placed by USD (the wrist camera)."""
    import omnigibson as og
    detach_og_step_callbacks()
    try:
        og.sim._disable_usd_guard()
    except Exception:
        pass


def before_render():
    """Bring Fabric (what the renderer reads) up to date: the USD edits made since the last render (tool visibility,
    mounted designs), then the PhysX poses."""
    import omnigibson as og
    try:
        og.sim.usdrt_stage.SynchronizeToFabric()
    except Exception:
        pass
    og.sim.sync_physx_to_fabric()


def detach_og_step_callbacks():
    """OmniGibson's pre/post physics-step callbacks update its own robots' views and its contact cache (two thirds of
    the step time in a house); nothing here uses them: drop them, so a step costs what PhysX costs."""
    import omnigibson as og
    for a in ("_pre_physics_step_callback", "_post_physics_step_callback"):
        cb = getattr(og.sim, a, None)
        if cb is not None:
            try:
                cb.unsubscribe()
            except Exception:
                pass
            setattr(og.sim, a, None)
