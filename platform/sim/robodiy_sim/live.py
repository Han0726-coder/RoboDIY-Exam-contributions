"""The robot service of the interactive mode: ONE live episode of a task, served over HTTP to the agent.

It runs in the task's `sim` sidecar (environment/docker-compose.yaml). The agent cannot open this container; it reaches
the robot only through the requests below (its kit: ./robot and robot_client.py). The simulator advances only while a
request runs: between requests the world stands still. Whatever happens in the episode is the episode: there are no
resets. The service writes the episode record that tests/verify.py judges (the verifier gets it through Harbor's
artifact collection, after the collect hook has finalized it), never a verdict.

  python -m robodiy_sim.live --task-dir /opt/robodiy/task --data /data [--mode standard|privileged] [--port 8765]

Requests (JSON in, JSON out; every response has "ok"):
  GET  /spec                       the robot, its cameras and sensors, the tools, the limits, the mode
  POST /observe                    robot state + wrist force/torque (+ in privileged mode: exact object poses and sizes)
  POST /look      {cameras, depth} camera images (PNG, base64), depth (float16 metres, base64), intrinsics, poses
  POST /move_hand {x, y, z, yaw_deg, tilt_deg, speed, stop_on_contact_N}
  POST /move_joints {q, duration}
  POST /set_jaws  {opening_m}      POST /set_vacuum {on}      POST /wait {seconds}
  POST /design    {name, files: {relative path: base64}}       upload a design (designs/<name>/: design.json, design.py)
  POST /request_tool {tool_id}     "T00" or "D:<name>": print (once) and mount at the tool station
  POST /inspect_tools              the tools, the one that is mounted, TCP offsets, your designs with the printer's verdict
  POST /caption   {text}           a line for the episode's video
  POST /use_arm   {arm}            two-arm tasks: "right" (the default) or "left", the arm the next requests drive
  POST /finish                     end the episode (the robot then holds still for 2 s)
  POST /finalize                   the collect hook: end the episode if the agent did not, write the record

The record (in <data>/record/): scene_spec.json, task_meta.json, trace.jsonl, events.json, api_calls.jsonl, audit.json,
contacts_total.json, designs_printed.json, run_status.json, final.json, designs/ (the printed designs), printed/.
"""
import argparse, base64, hashlib, io, json, os, re, shutil, sys, time, traceback
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--task-dir", default="/opt/robodiy/task")
ap.add_argument("--data", default="/data")
ap.add_argument("--mode", default=os.environ.get("ROBODIY_MODE", "standard"), choices=["standard", "privileged"])
ap.add_argument("--port", type=int, default=int(os.environ.get("ROBODIY_PORT", "8765")))
ap.add_argument("--seed", type=int, default=None, help="default: <task-dir>/episode.json")
ap.add_argument("--sim-budget", type=float, default=None, help="default: the task's sim_budget_s (robodiy.json), else 900")
args = ap.parse_args()
DATA = Path(args.data); REC = DATA / "record"; REC.mkdir(parents=True, exist_ok=True)
TASK_DIR = Path(args.task_dir)
TASK_CFG = json.loads((TASK_DIR / "robodiy.json").read_text()) if (TASK_DIR / "robodiy.json").is_file() else {}
if args.sim_budget is None:                      # the task's budget (task.toml [metadata] sim_budget_s), as its instruction says
    args.sim_budget = float(os.environ.get("ROBODIY_SIM_BUDGET_S") or TASK_CFG.get("sim_budget_s") or 900.0)
MAX_PRINTS = int(TASK_CFG.get("max_prints") or 3)  # prints per episode (task.toml [metadata] max_prints, default 3)
SEED = args.seed if args.seed is not None else int(json.loads((TASK_DIR / "episode.json").read_text())["seed"])
CAM_RES = (640, 480)
MAX_BODY = 32 * 1024 * 1024
STATUS = {"state": "starting", "seed_sha": None, "mode": args.mode, "started": time.time()}


def status(state, **kw):
    STATUS.update(state=state, **kw)
    (DATA / "status.json").write_text(json.dumps(STATUS, default=str))


status("starting")
from robodiy_sim import build as B
SIM = B.simulator(TASK_DIR)
if SIM == "omnigibson":                 # a BEHAVIOR-1K house (og_backend)
    from robodiy_sim import og_backend as OB
    app = OB.start_app(REC / "kit", *CAM_RES)
else:
    app = B.start_app(REC / "kit", "RayTracedLighting", *CAM_RES)
import omni.replicator.core as rep
from pxr import Gf, Usd, UsdGeom
from robodiy_sim import author as S
from robodiy_sim import env as E
from robodiy_sim import api as API
sys.path.insert(0, "/opt/robodiy/runtime")
from printing import print_one  # noqa: E402

T = B.load_task(str(TASK_DIR))
BI = bool(getattr(T, "BIMANUAL", False))          # two-arm tasks: the scene's post_build adds /World/Franka2
spec = T.make_spec(SEED)
spec_txt = json.dumps(spec, sort_keys=True)
(REC / "scene_spec.json").write_text(json.dumps(spec, indent=1))
(REC / "task_meta.json").write_text(json.dumps({"task": getattr(T, "TASK_ID", TASK_DIR.name), "title": T.TITLE, "goal": T.GOAL,
                                                "level": T.LEVEL, "tool_names": T.TOOL_NAMES, "seed": SEED, "mode": args.mode,
                                                "footer": getattr(T, "FOOTER", ""), "intro_line": getattr(T, "INTRO_LINE", "")}, indent=1))
H = OB.build_world(T, spec) if SIM == "omnigibson" else B.build_world(T, spec, backdrop=True)
stage = H["stage"]


# ---------------------------------------------------------------------------------------------------------- cameras
def _camera(path, focal_mm=18.0):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateHorizontalApertureAttr(20.955); cam.CreateVerticalApertureAttr(20.955 * CAM_RES[1] / CAM_RES[0])
    cam.CreateClippingRangeAttr().Set((0.01, 50.0)); cam.CreateFocalLengthAttr(float(focal_mm))
    rp = rep.create.render_product(path, CAM_RES)
    a_rgb = rep.AnnotatorRegistry.get_annotator("rgb"); a_rgb.attach([rp])
    a_d = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane"); a_d.attach([rp])
    return {"cam": cam, "rp": rp, "rgb": a_rgb, "depth": a_d}


def camera_views(spec):
    """The task's fixed cameras: scene.CAMERAS(spec) -> {name: (eye, target, focal_mm)}, else the overview + a side view."""
    if hasattr(T, "CAMERAS"):
        return T.CAMERAS(spec)
    eye, tgt, f = T.MAIN_CAM
    tgt = np.asarray(tgt, float); side = tgt + np.array([0.0, -1.1, 0.55])
    return {"overview": (eye, tuple(tgt), f), "side": (tuple(side), tuple(tgt), 24.0)}


CAMS = {}
for name, (eye, tgt, f) in camera_views(spec).items():
    CAMS[name] = _camera(f"/World/Cams/{name}", f)
    B.aim_camera(CAMS[name]["cam"], eye, tgt, f)
CAMS["wrist"] = _camera("/World/Franka/panda_hand/WristCam", 18.0)          # on the hand, looking along the tool axis
_xf = UsdGeom.Xformable(CAMS["wrist"]["cam"].GetPrim())
_xf.AddTranslateOp().Set(Gf.Vec3d(0.06, 0.0, 0.02)); _xf.AddRotateXYZOp().Set(Gf.Vec3f(180.0, 0.0, -90.0))
if BI:                                                                       # the left arm's wrist camera
    CAMS["wrist_left"] = _camera("/World/Franka2/panda_hand/WristCam", 18.0)
    _xf2 = UsdGeom.Xformable(CAMS["wrist_left"]["cam"].GetPrim())
    _xf2.AddTranslateOp().Set(Gf.Vec3d(0.06, 0.0, 0.02)); _xf2.AddRotateXYZOp().Set(Gf.Vec3f(180.0, 0.0, -90.0))

S.set_tool_state(stage, H["groups"], "T00")
if BI:
    S.set_tool_state(stage, H["groups2"], "T00")
world, robot = H["world"], H["robot"]
world.reset()
q0 = np.array(T.Q0); robot.set_joint_positions(q0); robot.set_joints_default_state(positions=q0)
if BI:
    from robodiy_sim import bimanual as BIM
    q0l = np.array(T.Q0_LEFT); H["robot2"].set_joint_positions(q0l); H["robot2"].set_joints_default_state(positions=q0l)
env = (BIM.BimanualEnv if BI else E.Env)(H, spec, REC, T, render=None)
env.max_prints = MAX_PRINTS
if BI:
    env._max_total = MAX_PRINTS                  # the print limit counts both arms' copies
env.caption = ""; env.show_pip = False
env.phase = "settle"; env.hold(1.0)
INV = T.public_inventory(True)
CALLS = []
DESIGNS = {}                     # name -> {"tid", "public"}
api = (BIM.BimanualAPI if BI else API.RobotAPI)(env, INV, privileged=(args.mode == "privileged"), sim_budget_s=args.sim_budget,
                                                 call_log=CALLS, open_set=True, designs=DESIGNS)
api._designs = DESIGNS           # the same dict (RobotAPI copies an empty one): designs printed later are known to it
env.phase = "program"
RNG = np.random.default_rng(int(hashlib.sha256(spec_txt.encode()).hexdigest()[:8], 16))   # sensor noise, fixed per scene
FINISHED = {"done": False}
N_LOOKS = {"n": 0}


def _K(name):
    c = CAMS[name]["cam"]
    f = c.GetFocalLengthAttr().Get(); ha = c.GetHorizontalApertureAttr().Get()
    fx = f * CAM_RES[0] / ha
    return [[fx, 0.0, CAM_RES[0] / 2.0], [0.0, fx, CAM_RES[1] / 2.0], [0.0, 0.0, 1.0]]


def _T_world_cam(name):
    """4x4 camera pose in the world, OpenCV convention (x right, y down, z forward)."""
    if B.WORLD_MATRIX is not None:                            # OmniGibson: from the hand's physics pose
        M = np.asarray(B.WORLD_MATRIX(str(CAMS[name]["cam"].GetPrim().GetPath())), float)
    else:
        m = UsdGeom.Xformable(CAMS[name]["cam"].GetPrim()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
        M = np.array(m, float).T                              # USD matrices are row-vector: transpose
    return (M @ np.diag([1.0, -1.0, -1.0, 1.0])).round(6).tolist()


def _forget():
    """The renderer blends each picture of a camera with the ones before. Where only something thin was taken away, a fixed camera went on showing it for dozens of
    pictures (its depth was right). One frame from 500 m higher up, where nothing matches, makes it forget them."""
    was = [(op, op.Get()) for op in (UsdGeom.Xformable(c["cam"].GetPrim()).GetOrderedXformOps()[0] for c in CAMS.values())]
    for op, v in was:
        if isinstance(v, Gf.Matrix4d):                        # a fixed camera: its pose in the world
            m = Gf.Matrix4d(v); m.SetTranslateOnly(v.ExtractTranslation() + Gf.Vec3d(0, 0, 500)); op.Set(m)
        else:                                                 # a wrist camera: its place on the hand, whose z points down
            op.Set(v + type(v)(0, 0, -500))
    rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=False)
    for op, v in was:
        op.Set(v)


def look(cameras=None, depth=True):
    names = [c for c in (cameras or list(CAMS)) if c in CAMS]
    import imageio.v2 as imageio
    if B.BEFORE_RENDER is not None:
        B.BEFORE_RENDER()
    _forget()
    for _ in range(3):
        rep.orchestrator.step(rt_subframes=8, delta_time=0.0, pause_timeline=False)
    out = {}
    for n in names:
        rgb = np.asarray(CAMS[n]["rgb"].get_data())[..., :3]
        buf = io.BytesIO(); imageio.imwrite(buf, rgb, format="png")
        o = {"rgb_png_b64": base64.b64encode(buf.getvalue()).decode(), "K": _K(n), "T_world_cam": _T_world_cam(n),
             "width": CAM_RES[0], "height": CAM_RES[1]}
        if depth:
            d = np.asarray(CAMS[n]["depth"].get_data(), dtype=np.float32)
            bad = ~np.isfinite(d) | (d <= 0) | (d > 10.0)
            d = d + RNG.normal(0.0, 1.0, d.shape).astype(np.float32) * (0.002 + 0.0025 * d * d)   # sigma = 2 mm + 2.5 mm z^2
            d[bad | (RNG.random(d.shape) < 0.01)] = 0.0                                         # 1 % dropouts: 0 = no reading
            o["depth_f16_b64"] = base64.b64encode(d.astype(np.float16).tobytes()).decode()
        out[n] = o
    N_LOOKS["n"] += 1
    return {"time_s": round(env.clock(), 3), "cameras": out}


def observe():
    o = api.observe()
    f, m = env.wrist_wrench()
    o["wrist_wrench"] = {"force_N": (f + RNG.normal(0, 0.3, 3)).round(2).tolist(), "torque_Nm": (m + RNG.normal(0, 0.03, 3)).round(3).tolist(),
                         "note": "force on the hand, fingers and tool from what they touch (world frame; pressing down reads +z); torque about the wrist flange"}
    if args.mode == "standard":
        o.pop("recent_contacts", None)
        o["vacuum_holding"] = bool(o.get("vacuum_holding"))                      # the seal sensor, not the part's name
        for a in (o.get("arms") or {}).values():
            a["vacuum_holding"] = bool(a.get("vacuum_holding"))
    return o


def spec_info():
    robot_txt = ("two Franka Pandas on fixed bases: 'right' (driven by default) and 'left' (use_arm selects the arm the next "
                 "requests drive; the other holds its pose and grip); motions bounded (TCP inside the workspace, speed 0.01-0.25 m/s)"
                 if BI else "Franka Panda, fixed base; motions bounded (TCP inside the workspace, speed 0.01-0.25 m/s)")
    out = {"mode": args.mode, "task": getattr(T, "TASK_ID", TASK_DIR.name), "goal": T.GOAL,
            "robot": robot_txt,
            **({"robot_base_xyz": spec["robot_base"], "robot_heading_deg": round(env.base_yaw, 1)} if getattr(env, "base_yaw", 0.0) else {}),
            "workspace": T.workspace(spec),
            "cameras": {n: {"K": _K(n), "T_world_cam": (_T_world_cam(n) if not n.startswith("wrist") else "moves with the hand: see /look"),
                            "width": CAM_RES[0], "height": CAM_RES[1]} for n in CAMS},
            "depth": "float16 metres, distance to the image plane, noise sigma = 2 mm + 2.5 mm * z^2, 1 % dropouts (0)",
            "wrist_force_torque": "noise 0.3 N, 0.03 N m; the tool's own weight is not included",
            **({"tool_station": {"opening_mm": {"tool x": round(1000 * spec["station"]["opening"][1]), "tool y": round(1000 * spec["station"]["opening"][0])},
                                 "max_reach_mm": env.station_reach(), "note": "from the hand's axis to each side, along the tool's own x and y"}} if env._v050 else {}),
            "tools": INV, "prints_max": MAX_PRINTS, "print_time_charged_s": env.print_time_s,
            "sim_budget_s": args.sim_budget}
    if BI:
        out["arms"] = {"right": {"base_xyz": spec["robot_base"]}, "left": {"base_xyz": spec["arms"]["left"]["base"]}}
        out["wrist_force_torque"] += "; the reading is the active arm's"
    return out


def tool_id_of(name):
    return "D_" + re.sub(r"[^A-Za-z0-9_]", "_", str(name))


def upload_design(name, files):
    if not re.fullmatch(r"[A-Za-z0-9_][A-Za-z0-9_.-]{0,40}", str(name)):
        return {"ok": False, "reason": "design names are 1-41 characters: letters, digits, _ . -"}
    if name in DESIGNS and DESIGNS[name]["public"]["printable"]:
        old = {str(p.relative_to(DATA / "designs" / name)): p.read_bytes() for p in (DATA / "designs" / name).rglob("*") if p.is_file()}
        return {"ok": False, "changed": old != {k: base64.b64decode(v) for k, v in (files or {}).items()},
                "reason": f"a design named {name!r} was already printed in this episode; upload a changed design under a new name"}
    twin = next((k for k, v in DESIGNS.items() if k != name and v["tid"] == tool_id_of(name) and v["public"]["printable"]), None)
    if twin:                                                    # they would share one tool, its shape and its print
        return {"ok": False, "reason": f"the name {name!r} is too like that of the design {twin!r} (only - . _ differ): choose another name"}
    DESIGNS.pop(name, None)                                     # it failed the printer's checks: nothing was printed yet
    for dd in (DATA / "printed" / name, DATA / "designs" / name):
        if dd.exists():
            shutil.rmtree(dd)
    for rel, b64 in (files or {}).items():
        rel = Path(rel)
        if rel.is_absolute() or ".." in rel.parts or len(rel.parts) > 3:
            return {"ok": False, "reason": f"bad file path {rel}"}
        (dd / rel).parent.mkdir(parents=True, exist_ok=True)
        (dd / rel).write_bytes(base64.b64decode(b64))
    if not (dd / "design.json").is_file():
        return {"ok": False, "reason": "a design needs design.json (and its design.py): see printer.md"}
    return {"ok": True, "name": name, "files": sorted(str(p.relative_to(dd)) for p in dd.rglob("*") if p.is_file())}


def mount_design(name):
    """Print designs/<name> (once; its build code runs as robodiy-print) and add it to the robot's tool library."""
    dd = DATA / "designs" / name
    if not (dd / "design.json").is_file():
        return {"ok": False, "reason": f"no design named {name!r} was uploaded (POST /design; ./robot request_tool D:{name} uploads designs/{name}/)"}
    pout = DATA / "printed" / name
    rep_ = print_one(dd, pout, os.environ.get("ROBODIY_PRINT_CACHE", "/cache/print_cache"), log=DATA / "printer.log")
    tid = tool_id_of(name)
    if rep_.get("ok") and env._v050:
        fit = env.station_fit((rep_.get("design") or {}).get("mount"), rep_["properties"]["bbox_mm"])
        rep_ = {**rep_, "ok": fit["ok"], "checks": {**rep_.get("checks", {}), "fits_station": fit}}
    pub = {"id": "D:" + name, "printable": bool(rep_.get("ok")),
           "failed_checks": ([rep_["error"]] if rep_.get("error") else []) +
                            [f"{k}: {json.dumps({kk: vv for kk, vv in v.items() if kk != 'ok'})[:200]}" for k, v in rep_.get("checks", {}).items() if not v.get("ok")],
           "properties": rep_.get("properties"), "mount": (rep_.get("design") or {}).get("mount"), "material": (rep_.get("design") or {}).get("material")}
    DESIGNS[name] = {"tid": tid, "public": pub}
    if rep_.get("ok"):
        par = S.add_printed_tool(H["author"], "/World/Franka", H["groups"], tid, pout)
        if BI:                                                  # a copy for each arm (each counts as a print when mounted)
            S.add_printed_tool(H["author"], "/World/Franka2", H["groups2"], tid, pout)
        for arm, groups in (("right", H["groups"]), ("left", H.get("groups2"))):   # the new tool stays off until mounted
            if groups is not None:
                S.set_tool_state(stage, groups, env.tool if (not BI or env.arm == arm) else env.arms[arm]["tool"])
        env.register_printed(par)
    return {"ok": True, "design": pub}


def write_record(reason):
    env.phase = "post_finish_hold"; env.caption = ""; broken = None
    if not FINISHED["done"]:
        try:
            env.hold(2.0)
        except Exception as e:                                  # the final state was not reached: no verdict on it
            broken = f"the simulator failed while the robot held still at the end ({type(e).__name__})"
            STATUS["error"] = traceback.format_exc()[-3000:]; print("HOLD_ERROR", STATUS["error"], flush=True)
    FINISHED["done"] = True
    audit = env.integrity_audit()
    (REC / "trace.jsonl").write_text("".join(json.dumps(r) + "\n" for r in env.trace))
    (REC / "events.json").write_text(json.dumps(env.events, indent=1, default=str))
    (REC / "api_calls.jsonl").write_text("".join(json.dumps(c, default=str) + "\n" for c in CALLS))
    (REC / "audit.json").write_text(json.dumps(audit, indent=1))
    (REC / "contacts_total.json").write_text(json.dumps(env.contact_acc, indent=1))
    (REC / "designs_printed.json").write_text(json.dumps({k: v["public"] for k, v in DESIGNS.items()}, indent=1, default=str))
    for sub in ("designs", "printed"):
        if (DATA / sub).is_dir():
            shutil.copytree(DATA / sub, REC / sub, dirs_exist_ok=True)
    final = {"ended_by": reason, "sim_time_s": round(float(world.current_time), 4), "clock_s": round(env.clock(), 4),
             "wall_s": round(time.time() - STATUS["started"], 1), "n_actions": len(CALLS), "n_looks": N_LOOKS["n"],
             "prints": (env.prints_total() if BI else len(env.prints_done)), "tool_swaps": sum(1 for e in env.events if e.get("kind") == "service_done"),
             "seed": SEED, "mode": args.mode, **({"infra_error": 1, "infra_reason": broken} if broken else {}),
             "parts_final": {k: env.part_state(k) for k in env.parts}}
    (REC / "final.json").write_text(json.dumps(final, indent=1, default=str))
    (REC / "run_status.json").write_text(json.dumps({"error": STATUS.get("error"), **{k: final[k] for k in ("sim_time_s", "n_actions")}}, indent=1))
    status("finished", ended_by=reason)
    return {"ok": True, "ended_by": reason, "clock_s": final["clock_s"]}


ACTIONS = {"move_hand", "move_joints", "set_jaws", "set_vacuum", "wait", "request_tool", "caption"} | ({"use_arm"} if BI else set())


def handle(path, body):
    if path == "/spec":
        return spec_info()
    if path == "/finalize":
        return write_record("collect_hook") if not FINISHED["done"] else {"ok": True, "ended_by": STATUS.get("ended_by")}
    if FINISHED["done"]:
        return {"ok": False, "reason": "the episode has ended"}
    if path == "/observe":
        return observe()
    if path == "/look":
        return look(body.get("cameras"), bool(body.get("depth", True)))
    if path == "/inspect_tools":
        return api.inspect_tools()
    if path == "/design":
        return upload_design(body.get("name"), body.get("files"))
    if path == "/finish":
        CALLS.append({"t": round(float(world.current_time), 4), "call": "finish", "args": {}, "result": {"ok": True}})
        return write_record("agent")
    name = path.strip("/")
    if name not in ACTIONS:
        return None
    kw = {k: v for k, v in body.items() if k not in ("_",)}
    if name == "request_tool":
        tid = str(kw.get("tool_id", ""))
        if tid.startswith("D:") and tid[2:] not in DESIGNS:
            api._check(); no = env.not_now()                    # before a print that takes minutes
            if no:
                return shown(name, no)
            m = mount_design(tid[2:])
            if not m.get("ok"):
                return m
        r = api.request_tool(tid)
    elif name == "caption":
        r = api.caption(str(kw.get("text", "")), kw.get("focus_xyz"), bool(kw.get("closeup", True)))
    else:
        r = getattr(api, name)(**kw)
    r = shown(name, r)
    if isinstance(r, dict) and "ok" not in r:
        r = {"ok": bool(r.get("reached", True)), **r}
    return r


def shown(name, r):
    """The reply as the agent sees it: in the standard mode without the names of the parts that the tool touches or holds."""
    if args.mode == "standard" and env._v050 and isinstance(r, dict):
        if name == "set_vacuum":
            why = [re.sub(r"^surface is .*, not a workpiece$", "the surface there is not that of a loose part", re.sub(r"^.* cannot be held by suction \(.*$", "the surface there does not seal: it cannot be held by suction",
                   re.sub(r"(several objects): .*$", r"\1", x))) for x in (r.get("seal_check") or {}).get("reasons", [])]
            r = {**{k: v for k, v in r.items() if k in ("ok", "vacuum", "sealed", "reason")}, **({"why_not_sealed": why} if why and not r.get("sealed") else {})}
        if name == "request_tool" and "holding/touching [" in str(r.get("reason")):
            r = {**r, "reason": re.sub(r"holding/touching \[.*?\]", "holding or touching something", r["reason"])}
    return r


class Handler(BaseHTTPRequestHandler):
    timeout = 60                                 # a connection that sends nothing does not stop the service for the others

    def log_message(self, *a):
        pass

    def _send(self, code, obj):
        b = json.dumps(obj, default=str).encode()
        try:
            self.send_response(code); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b))); self.end_headers(); self.wfile.write(b)
        except (ConnectionError, TimeoutError) as e:             # the agent's command was cut off meanwhile: its request is done all the same
            print("REPLY_LOST", self.path, type(e).__name__, flush=True)

    def _do(self, body):
        t0 = float(world.current_time)
        try:
            r = handle(self.path.split("?")[0], body)
            if r is None:
                return self._send(404, {"ok": False, "reason": "no such request"})
            if not isinstance(r, dict):
                r = {"ok": True, "result": r}
            r.setdefault("ok", True)
            r.setdefault("clock_s", round(env.clock(), 3))
            return self._send(200, r)
        except API.EpisodeOver as e:
            write_record(f"budget: {e}")
            return self._send(409, {"ok": False, "reason": str(e)})
        except Exception as e:
            if isinstance(e, (TypeError, ValueError)) and float(world.current_time) == t0:      # nothing has moved yet
                print("BAD_REQUEST", traceback.format_exc()[-1500:], flush=True)
                return self._send(400, {"ok": False, "reason": f"bad arguments: {e}"})
            STATUS["error"] = traceback.format_exc()[-3000:]
            print("REQUEST_ERROR", STATUS["error"], flush=True)
            return self._send(500, {"ok": False, "reason": f"{type(e).__name__}: {e}"})

    def do_GET(self):
        self._do({})

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        if n > MAX_BODY:
            return self._send(413, {"ok": False, "reason": "request too large"})
        try:
            body = json.loads(self.rfile.read(n) or b"{}")
        except Exception:
            return self._send(400, {"ok": False, "reason": "the body must be JSON"})
        self._do(body if isinstance(body, dict) else {})


status("ready", seed_sha=hashlib.sha256(spec_txt.encode()).hexdigest())
print(f"ROBOT_SERVICE_READY port={args.port} mode={args.mode}", flush=True)
srv = HTTPServer(("0.0.0.0", args.port), Handler)        # one request at a time, on this (Kit's) thread
while STATUS["state"] != "closed":
    srv.handle_request()
