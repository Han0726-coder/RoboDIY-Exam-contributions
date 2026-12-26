"""Run one recorded episode of a task: a controller program drives the robot only through the robot API (api.py).
Writes the episode record into --out: scene_spec.json, task_meta.json, trace.jsonl, events.json, api_calls.jsonl,
audit.json, contacts_total.json, designs_printed.json, run_status.json (and frames/ or snapshots when rendering).
It never judges the episode: the task's tests/verify.py does that afterwards, from these files.

usage (inside the platform image, via run_isaac.sh):
  python -m robodiy_sim.episode --task-dir <scene dir> --program <program.py> --out <dir> --seed <seed>
                                [--designs <dir> --open-set] [--render none|keyframes|video] [--backdrop] [--variant V]
"""
import argparse, importlib.util, json, os, re, shutil, subprocess, sys, time, traceback
from pathlib import Path
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--program", required=True)
ap.add_argument("--task-dir", required=True, help="folder holding the task scene module scene.py")
ap.add_argument("--out", required=True)
ap.add_argument("--render", default="none", choices=["none", "video", "keyframes"])
ap.add_argument("--backdrop", action="store_true", help="load the visual room/hall backdrop (videos, snapshots)")
ap.add_argument("--seed", type=int, default=None, help="the scene's seed")
ap.add_argument("--seed-file", default=None, help="a file holding the seed (keeps a hidden seed off command lines and logs)")
ap.add_argument("--sim-budget", type=float, default=900.0)
ap.add_argument("--renderer", default="RayTracedLighting")
ap.add_argument("--subframes", type=int, default=6)
ap.add_argument("--designs", default=None, help="directory of solver design subdirectories (each with design.json) to print before the episode")
ap.add_argument("--printed", default=None, help="the designs already printed (platform/runtime/printing.py: <dir>/<name>/report.json, tool.usda); "
                "without it the designs are printed here")
ap.add_argument("--open-set", action="store_true", help="open-set tool design: only the stock fingers T00 + printed designs are available")
ap.add_argument("--hot-mount", action="store_true", help="add each printed tool to the robot when the program first requests it, "
                "as the live robot service does (the replay of a live episode), instead of before the episode")
ap.add_argument("--variant", default=None, help="task variant (e.g. hard); default: the task's base variant")
ap.add_argument("--export-usd", action="store_true", help="export the frozen initial stage (after reset, before the program) to scene_initial.usda")
args = ap.parse_args()
OUT = Path(args.out).resolve(); OUT.mkdir(parents=True, exist_ok=True)
from robodiy_sim import build as B
SIM = B.simulator(args.task_dir)
if SIM == "omnigibson":                 # a BEHAVIOR-1K house (og_backend)
    from robodiy_sim import og_backend as OB
    app = OB.start_app(OUT, 1920, 1080)
else:
    app = B.start_app(OUT, args.renderer if args.render != "none" else "RayTracedLighting", 1920, 1080)
from robodiy_sim import author as S
from robodiy_sim import env as E
from robodiy_sim import api as API
T = B.load_task(args.task_dir)
if args.seed is None and args.seed_file:
    args.seed = int(Path(args.seed_file).read_text().strip())
if args.seed is None: args.seed = getattr(T, "PRACTICE_SEED", None)

t_wall0 = time.time()
spec = T.make_spec(args.seed) if not args.variant else T.make_spec(args.seed, variant=args.variant)
VM = getattr(T, "VARIANT_META", {}).get(args.variant or "", {})          # per-variant title/goal/level/footer overrides
GOAL = VM.get("goal", T.GOAL)
(OUT / "scene_spec.json").write_text(json.dumps(spec, indent=1))
(OUT / "task_meta.json").write_text(json.dumps({"task": getattr(T, "TASK_ID", Path(args.task_dir).name), "title": VM.get("title", T.TITLE), "goal": GOAL, "level": VM.get("level", T.LEVEL), "tool_names": T.TOOL_NAMES, "seed": args.seed, "variant": args.variant, "footer": VM.get("footer", getattr(T, "FOOTER", "")), "footer_pilot": VM.get("footer_pilot", getattr(T, "FOOTER_PILOT", "")), "intro_line": VM.get("intro_line", getattr(T, "INTRO_LINE", ""))}, indent=1))
H = OB.build_world(T, spec) if SIM == "omnigibson" else B.build_world(T, spec, backdrop=args.backdrop)
BI = bool(getattr(T, "BIMANUAL", False))     # opt-in two-arm tasks (T14): the task's post_build added /World/Franka2
# ---- 3D printer: print every submitted design, mount the printable ones as station tools
from robodiy_sim import paths as P
designs, printed_params, pending = {}, [], {}
if args.designs:
    for dd in sorted(Path(args.designs).iterdir()):
        if not (dd / "design.json").exists():
            continue
        name = dd.name; tid = "D_" + re.sub(r"[^A-Za-z0-9_]", "_", name)
        pout = OUT / "printed" / name
        if args.printed:                     # printed beforehand, outside this process (the grader and the dry-run service)
            if (Path(args.printed) / name / "report.json").exists():
                shutil.copytree(Path(args.printed) / name, pout, dirs_exist_ok=True)
        else:
            subprocess.run([P.PRINTER_PY, P.PRINTER, "check", str(dd), "--out", str(pout)], capture_output=True, text=True, timeout=1500)
        rep = json.loads((pout / "report.json").read_text()) if (pout / "report.json").exists() else {"ok": False, "error": "printer crashed"}
        pub = {"id": "D:" + name, "printable": bool(rep.get("ok")), "failed_checks": ([rep["error"]] if rep.get("error") else []) +
               [f"{k}: {json.dumps({kk: vv for kk, vv in v.items() if kk != 'ok'})[:200]}" for k, v in rep.get("checks", {}).items() if not v.get("ok")],
               "properties": rep.get("properties"), "mount": (rep.get("design") or {}).get("mount"), "material": (rep.get("design") or {}).get("material")}
        if args.hot_mount and not BI:            # mounted at its first request_tool, below
            pending[name] = (tid, pout, pub, bool(rep.get("ok")))
            continue
        designs[name] = {"tid": tid, "public": pub}
        if rep.get("ok"):
            printed_params.append(S.add_printed_tool(H["author"], "/World/Franka", H["groups"], tid, pout))
            if BI:
                S.add_printed_tool(H["author"], "/World/Franka2", H["groups2"], tid, pout)
    S.set_tool_state(H["stage"], H["groups"], "T00")
    if BI:
        S.set_tool_state(H["stage"], H["groups2"], "T00")
    (OUT / "designs_printed.json").write_text(json.dumps({**{k: v["public"] for k, v in designs.items()},
                                                         **{k: v[2] for k, v in pending.items()}}, indent=1, default=str))
world, stage, robot = H["world"], H["stage"], H["robot"]
world.reset()
q0 = np.array(T.Q0)
robot.set_joint_positions(q0); robot.set_joints_default_state(positions=q0)
if BI:
    q0l = np.array(T.Q0_LEFT); H["robot2"].set_joint_positions(q0l); H["robot2"].set_joints_default_state(positions=q0l)

MAIN_EYE, MAIN_TGT, MAIN_F = T.MAIN_CAM
render_cb = None; frames_dir = OUT / "frames"; frame_meta = []
if args.render != "none":
    import imageio.v2 as imageio
    frames_dir.mkdir(exist_ok=True)
    cam_main, rp_main, ann_main = B.make_camera(stage, "/World/MainCam", (1920, 1080))
    B.aim_camera(cam_main, MAIN_EYE, MAIN_TGT, MAIN_F)
    cam_pip, rp_pip, ann_pip = B.make_camera(stage, "/World/PipCam", (960, 540))
    pip_state = {"focus": None}
    PIP_OFF = np.array(T.pip_offset(spec) if hasattr(T, "pip_offset") else T.PIP_OFF); PIP_F = T.PIP_FOCAL

    def aim_pip(env):
        tgt = env.focus if env.focus is not None else (T.pip_focus(env) if hasattr(T, "pip_focus") else env.tcp())
        f = pip_state["focus"]
        f = np.asarray(tgt, float) if f is None else f + 0.15 * (np.asarray(tgt, float) - f)
        pip_state["focus"] = f
        B.aim_camera(cam_pip, f + PIP_OFF, f, PIP_F)
        return f

    def render_frame(env):
        f = aim_pip(env)
        import omni.replicator.core as rep
        if B.BEFORE_RENDER is not None:
            B.BEFORE_RENDER()
        for attempt in range(4):
            rep.orchestrator.step(rt_subframes=args.subframes, delta_time=0.0, pause_timeline=False)
            a = ann_main.get_data(); b = ann_pip.get_data()
            if a is not None and b is not None and np.asarray(a).ndim == 3 and np.asarray(b).ndim == 3:
                break
        i = len(frame_meta)
        if args.render == "video":
            imageio.imwrite(frames_dir / f"main_{i:05d}.jpg", np.asarray(a)[..., :3], quality=93)
            imageio.imwrite(frames_dir / f"pip_{i:05d}.jpg", np.asarray(b)[..., :3], quality=93)
        frame_meta.append({"i": i, "t": round(float(env.world.current_time), 4), "phase": env.phase, "caption": getattr(env, "caption", ""),
                           "tool": env.tool, "in_service": env.in_service, "pip_focus": np.round(f, 4).tolist(), "show_pip": getattr(env, "show_pip", True),
                           "hud": T.hud(env) if hasattr(T, "hud") else ""})
    if args.render == "video":
        render_cb = render_frame

if BI:
    from robodiy_sim import bimanual as BIM
env = (BIM.BimanualEnv if BI else E.Env)(H, spec, OUT, T, render=render_cb)
_cfg = Path(args.task_dir) / "robodiy.json"; _cfg = json.loads(_cfg.read_text()) if _cfg.is_file() else {}
env.max_prints = env._max_total = int(_cfg.get("max_prints") or 3)              # the task's own limits, as in live.py: a
args.sim_budget = max(args.sim_budget, float(_cfg.get("sim_budget_s") or 900.0))   # replay goes on after 3 prints and 900 s
for par in printed_params:
    env.register_printed(par)
env.caption = ""; env.show_pip = False

def snapshot(tag):
    if args.render == "none":
        return {"images": [], "note": "no renderer in this run"}
    import imageio.v2 as imageio
    aim_pip(env)
    a = B.grab(ann_main, (1920, 1080), args.subframes * 2); b = B.grab(ann_pip, (960, 540), args.subframes * 2)
    pa, pb = OUT / f"snap_{tag}_overview.jpg", OUT / f"snap_{tag}_closeup.jpg"
    imageio.imwrite(pa, a, quality=92); imageio.imwrite(pb, b, quality=92)
    return {"images": [str(pa), str(pb)]}
env.snapshot_fn = snapshot

# settle before the program starts (no recording of anything moving)
if args.render != "none":
    import omni.replicator.core as rep
    from robodiy_sim import render_quality as rq
    # warm the textures with the physics held still: Isaac pauses the world; an OmniGibson house keeps playing (a play
    # after a pause refreshes OmniGibson's physics view, which invalidates the runtime's robot and part views) and the
    # app updates do not step the physics, as in og.sim.render()
    if SIM == "omnigibson":
        import carb
        _cs = carb.settings.get_settings(); _cs.set_bool("/app/player/playSimulations", False)
    else:
        world.pause()
    try:
        rq.wait_for_assets(app, timeout_s=400.)
    except TimeoutError:
        print("WARN asset warmup timeout", flush=True)
    if SIM == "omnigibson":
        _cs.set_bool("/app/player/playSimulations", True)
    else:
        world.play()
    if B.BEFORE_RENDER is not None:
        B.BEFORE_RENDER()
    for _ in range(4):
        rep.orchestrator.step(rt_subframes=8, delta_time=0.0, pause_timeline=False)
env.phase = "settle"; env.hold(1.0)
if args.export_usd:
    stage.GetRootLayer().Export(str(OUT / "scene_initial.usda"))
inv_public = T.public_inventory(args.open_set)
(OUT / "inventory_public.json").write_text(json.dumps(inv_public, indent=1))
calls = []
api = (BIM.BimanualAPI if BI else API.RobotAPI)(env, inv_public, privileged=True, sim_budget_s=args.sim_budget, call_log=calls, open_set=args.open_set, designs=designs)
if pending:
    # the live robot service's order of events: the tool's prims join the stage when it is first requested (live.py
    # mount_design), then the station trip; mounting them before the episode gives a slightly different solver state
    api._designs = designs
    _request_tool = api.request_tool

    def _hot_request_tool(tool_id, *a, **k):
        name = str(tool_id)[2:] if str(tool_id).startswith("D:") else None
        if name in pending and name not in designs:
            tid, pout, pub, ok = pending[name]
            if ok and env._v050:                      # as in live.py: a tool too wide for the station is not printed
                fit = env.station_fit(pub["mount"], pub["properties"]["bbox_mm"])
                if not fit["ok"]:
                    ok = pub["printable"] = False; pub["failed_checks"].append(f"fits_station: {json.dumps(fit)[:200]}")
            designs[name] = {"tid": tid, "public": pub}
            if ok:
                par = S.add_printed_tool(H["author"], "/World/Franka", H["groups"], tid, pout)
                S.set_tool_state(stage, H["groups"], env.tool)
                env.register_printed(par)
        return _request_tool(tool_id, *a, **k)
    api.request_tool = _hot_request_tool

status = {"program": str(Path(args.program).resolve()), "error": None}
env.phase = "program"
spec_m = importlib.util.spec_from_file_location("controller_program", args.program)
prog = importlib.util.module_from_spec(spec_m)
try:
    spec_m.loader.exec_module(prog)
    prog.run(api)
except API.EpisodeOver as e:
    status["error"] = "EpisodeOver: " + str(e)
except Exception as e:
    status["error"] = "".join(traceback.format_exception(e))[-3000:]
    print("PROGRAM_ERROR", status["error"], flush=True)
# post-finish: hold the last commanded targets for 2 s (a verifier may require the parts released and still)
env.phase = "post_finish_hold"; env.caption = "Episode finished · holding still"; env.show_pip = False
env.hold(2.0)
audit = env.integrity_audit()
(OUT / "trace.jsonl").write_text("".join(json.dumps(r) + "\n" for r in env.trace))
(OUT / "events.json").write_text(json.dumps(env.events, indent=1, default=str))
(OUT / "api_calls.jsonl").write_text("".join(json.dumps(c, default=str) + "\n" for c in calls))
(OUT / "frame_meta.jsonl").write_text("".join(json.dumps(m) + "\n" for m in frame_meta))
(OUT / "audit.json").write_text(json.dumps(audit, indent=1))
(OUT / "contacts_total.json").write_text(json.dumps(env.contact_acc, indent=1))
status.update(sim_time_s=float(world.current_time), wall_s=time.time() - t_wall0, frames=len(frame_meta), render=args.render,
              backdrop=args.backdrop, seed=args.seed, variant=args.variant, n_actions=len(calls))
(OUT / "run_status.json").write_text(json.dumps(status, indent=1, default=str))
(OUT / "EPISODE_DONE").write_text("1\n")
print("EPISODE_DONE", json.dumps({k: status[k] for k in ["sim_time_s", "wall_s", "frames", "error"]}, default=str), flush=True)
app.close()
