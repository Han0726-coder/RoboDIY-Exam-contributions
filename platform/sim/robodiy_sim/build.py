"""Bootstrap: start Isaac Sim on the GPU selected by run_isaac.sh (ROBODIY_ACTIVE_GPU / ROBODIY_PHYSICS_GPU) and build a
task world from the task's scene module."""
from __future__ import annotations
import json, os
from pathlib import Path
import numpy as np

from robodiy_sim import paths

CACHE = paths.CACHE
BEFORE_RENDER = None      # called before every replicator render: poses_to_usd below, or og_backend's own
WORLD_MATRIX = None       # set by og_backend: world transform of a prim on a moving body (poses are not in USD there)


def simulator(task_dir):
    """The task's simulator (robodiy.json \"simulator\", from task.toml [metadata] simulator): \"isaac\" or \"omnigibson\"."""
    p = Path(task_dir) / "robodiy.json"
    return (json.loads(p.read_text()).get("simulator") if p.is_file() else None) or "isaac"


def robodojo_assets():
    """RoboDojo Assets/ folder (public HF dataset RoboDojo-Benchmark/RoboDojo, Apache-2.0): Franka USD, materials."""
    if not (paths.ROBODOJO / "Robots/franka/Franka.usd").exists():
        raise SystemExit(f"Franka USD not found under {paths.ROBODOJO} (set ROBODOJO_ASSETS_DIR)")
    return paths.ROBODOJO


# Unless told otherwise, PhysX hands its small pieces of work to Kit's worker threads, one per CPU, which wait for the next piece in a busy loop: up to twice the CPU
# time of the simulation itself. With its own dispatcher and no workers the main thread does the physics alone: the same record, in less time.
PHYSICS_IN_MAIN_THREAD = ["--/physics/physxDispatcher=true", "--/persistent/physics/numThreads=0"]


def start_app(out_dir, renderer="RayTracedLighting", width=1920, height=1080):
    robodojo_assets()   # fail early (before Kit starts) if ROBODOJO_ASSETS_DIR is missing
    from isaacsim import SimulationApp
    out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    app = SimulationApp({"headless": True, "renderer": renderer, "width": width, "height": height,
                         "disable_viewport_updates": True,
                         "active_gpu": int(os.environ.get("ROBODIY_ACTIVE_GPU", "0")), "physics_gpu": int(os.environ.get("ROBODIY_PHYSICS_GPU", "0")),
                         "multi_gpu": False, "max_gpu_count": 1,
                         "extra_args": ["--/app/asyncRendering=false", "--/app/renderer/waitIdle=true",
                                        f"--/app/cachePath={CACHE}/kit_cache",
                                        f"--/rtx/shaderDb/shaderCachePath={CACHE}/shadercache",
                                        f"--/rtx/shaderDb/driverShaderCachePath={CACHE}/nv_shadercache",
                                        f"--/log/file={out_dir}/kit.log",
                                        # resource cap: <= 4 worker threads (Kit tasking / TBB)
                                        f"--/plugins/omni.tbb.globalcontrol/maxThreadCount={os.environ.get('ROBODIY_THREADS', '4')}",
                                        f"--/plugins/carb.tasking.plugin/threadCount={os.environ.get('ROBODIY_THREADS', '4')}",
                                        *PHYSICS_IN_MAIN_THREAD]})
    return app


def poses_only_for_pictures():
    """After a physics step the simulator writes the pose and speed of every body into the stage. Only the renderer reads
    them there, and the writing took half of an episode's time. So the steps leave it out, and it is done once before
    each picture. (OmniGibson keeps the poses elsewhere and does the same by itself.)"""
    global BEFORE_RENDER
    import carb
    cs = carb.settings.get_settings()
    cs.set_bool("/physics/updateToUsd", False); cs.set_bool("/physics/updateVelocitiesToUsd", False)
    BEFORE_RENDER = poses_to_usd


def poses_to_usd():
    """The pose of every body into the stage. The simulator writes only the bodies that move at this moment; one that has moved since the last picture and is asleep by now
    (an arm at rest, a mechanism's link) it leaves out, so these are written here."""
    import omni.usd
    from omni.physx import get_physx_interface
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics
    px = get_physx_interface(); px.update_transformations(updateToFastCache=False, updateToUsd=True, updateVelocitiesToUsd=False)
    late, at = [], UsdGeom.XformCache(Usd.TimeCode.Default())
    for prim in omni.usd.get_context().get_stage().Traverse():
        if not prim.HasAPI(UsdPhysics.RigidBodyAPI): continue
        r = px.get_rigidbody_transformation(str(prim.GetPath()))
        if not r["ret_val"]: continue
        x, y, z, w = r["rotation"]; T = Gf.Matrix4d(Gf.Rotation(Gf.Quatd(w, x, y, z)), Gf.Vec3d(*r["position"]))
        D = at.GetLocalToWorldTransform(prim).RemoveScaleShear() * T.GetInverse()
        if D.ExtractTranslation().GetLength() > 1e-5 or D.ExtractRotation().GetAngle() > 0.01:
            late.append((prim, T * at.GetParentToWorldTransform(prim).GetInverse()))
    with Sdf.ChangeBlock():
        for prim, L in late:
            q = L.ExtractRotationQuat()
            for op in UsdGeom.Xformable(prim).GetOrderedXformOps():
                if op.GetOpType() == UsdGeom.XformOp.TypeTranslate: op.Set(type(op.Get())(L.ExtractTranslation()))
                elif op.GetOpType() == UsdGeom.XformOp.TypeOrient: op.Set(type(op.Get())(q.GetReal(), *q.GetImaginary()))


def build_world(task, spec, backdrop=True, physics_dt=1 / 240):
    """Create World + task scene + robot + tool library. The task module (tasks/<id>/task_scene.py) authors the
    room/cell, the station and the workpieces (task.build_scene) and the lights (task.add_lights).
    Returns a dict of handles."""
    from isaacsim.core.api import World
    from isaacsim.robot.manipulators.examples.franka import Franka
    from pxr import Usd, UsdPhysics, PhysxSchema
    import omni.usd
    from robodiy_sim import author as S
    world = World(stage_units_in_meters=1., physics_dt=physics_dt, rendering_dt=1 / 30)
    stage = omni.usd.get_context().get_stage()
    A = S.Author(stage); S.EXACT_HULLS = S.synced_for(task) >= (0, 5, 0)
    info = {"scene": task.build_scene(A, spec, backdrop=backdrop)}
    robot = world.scene.add(Franka(prim_path="/World/Franka", name="franka", usd_path=str(robodojo_assets() / "Robots/franka/Franka.usd"),
                                   position=np.array(spec["robot_base"]), end_effector_prim_name="panda_hand",
                                   gripper_open_position=np.array([.04, .04])))
    # Gravity-compensated arm (as the approved pipeline); workpieces keep gravity.
    for prim in Usd.PrimRange(stage.GetPrimAtPath("/World/Franka")):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
    groups = S.add_tools(A, "/World/Franka")
    info["lights"] = task.add_lights(A, spec)
    S.set_tool_state(stage, groups, "T00")
    # physics scene settings: CPU dynamics, TGS, stable contacts
    for prim in stage.Traverse():
        if prim.IsA(UsdPhysics.Scene):
            px = PhysxSchema.PhysxSceneAPI.Apply(prim)
            px.CreateEnableCCDAttr(False); px.CreateSolverTypeAttr("TGS"); px.CreateBounceThresholdAttr(0.2)
            px.CreateFrictionOffsetThresholdAttr(0.002); px.CreateFrictionCorrelationDistanceAttr(0.002)
            info["physics_scene"] = str(prim.GetPath())
    H = {"world": world, "stage": stage, "robot": robot, "groups": groups, "info": info, "author": A}
    if hasattr(task, "post_build"):
        info["post_build"] = task.post_build(H, spec)
    if S.EXACT_HULLS: info["exact_thin_hulls"] = S.exact_thin_hulls(stage)
    return H


def make_camera(stage, path, res):
    """A USD camera + replicator render product + rgb annotator (aim it with aim_camera)."""
    import omni.replicator.core as rep
    from pxr import UsdGeom
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateHorizontalApertureAttr(36.0); cam.CreateVerticalApertureAttr(36.0 * res[1] / res[0])
    cam.CreateClippingRangeAttr().Set((0.01, 1000.0)); cam.CreateFocalLengthAttr(30.0)
    rp = rep.create.render_product(path, tuple(res))
    ann = rep.AnnotatorRegistry.get_annotator("rgb"); ann.attach([rp])
    return cam, rp, ann


def aim_camera(cam, eye, target, focal_mm=None):
    from pxr import Gf, UsdGeom
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*map(float, eye)), Gf.Vec3d(*map(float, target)), Gf.Vec3d(0, 0, 1)).GetInverse()
    xf = UsdGeom.Xformable(cam.GetPrim())
    ops = xf.GetOrderedXformOps()
    if not ops:
        op = xf.AddTransformOp()
    else:
        op = ops[0]
    op.Set(m)
    if focal_mm is not None:
        cam.GetFocalLengthAttr().Set(float(focal_mm))


def grab(ann, res, subframes=8, retries=4):
    import omni.replicator.core as rep
    if BEFORE_RENDER is not None:
        BEFORE_RENDER()
    for _ in range(retries):
        rep.orchestrator.step(rt_subframes=subframes, delta_time=0.0, pause_timeline=False)
        d = ann.get_data()
        if isinstance(d, dict): d = d.get("data")
        if d is not None:
            a = np.asarray(d)
            if a.ndim == 3 and a.shape[0] == res[1] and a.shape[1] == res[0]:
                return a[..., :3].copy()
    raise RuntimeError("no frame")


def load_task(task_dir):
    """Import <task_dir>/scene.py (a task's scene module) as a module; its folder goes on sys.path so the scene can
    import helper modules that sit next to it."""
    import importlib.util, sys
    p = Path(task_dir) / "scene.py"
    if not p.is_file():
        raise SystemExit(f"no scene.py in {task_dir}")
    sys.path.insert(0, str(p.parent))
    spec = importlib.util.spec_from_file_location("task_scene", p)
    m = importlib.util.module_from_spec(spec); spec.loader.exec_module(m)
    m.TASK_DIR = Path(task_dir)
    return m
