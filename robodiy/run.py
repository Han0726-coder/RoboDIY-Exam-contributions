"""Everything that runs containers: building the platform images, running episodes through Harbor (a program, the
gate, the reference's video, the hidden scene)."""
import json
import os
import secrets
import shutil
import subprocess
import tempfile
import time
from pathlib import Path

from .task import PLATFORM, REFERENCE_TEMPLATE, REPO, Task, platform_version

ISAAC = "robodiy-isaac51"
AGENT = "robodiy-agent"


def sh(cmd, **kw):
    print("$", " ".join(str(c) for c in cmd), flush=True)
    return subprocess.run([str(c) for c in cmd], **kw)


def docker():
    return ["docker"] if os.access("/var/run/docker.sock", os.W_OK) else ["sudo", "-n", "docker"]


def image(name):
    return f"{name}:{platform_version()}"


def have_image(name):
    return subprocess.run(docker() + ["image", "inspect", image(name)], capture_output=True).returncode == 0


def platform_build(which=("isaac51", "agent"), no_cache=False):
    for w in which:
        tag = image(ISAAC if w == "isaac51" else AGENT)
        r = sh(docker() + ["build", "-f", PLATFORM / "images" / w / "Dockerfile", "-t", tag] + (["--no-cache"] if no_cache else [])
               + [PLATFORM])
        if r.returncode:
            raise SystemExit(f"building {tag} failed")
    sh(docker() + ["volume", "create", SIM_CACHE], capture_output=True)      # tasks mount it as an external volume
    if have_image(ISAAC) and have_image(AGENT):                              # tasks synced for an earlier, compatible version run on these images too
        platform_alias()


SIM_CACHE = "robodiy_isaac51_sim_cache"        # the robot service's cache volume (shaders, prints), external to Harbor


def platform_alias():
    """Tag this version's images with every compatible earlier version (platform/COMPATIBLE), so that a task synced for
    one of them (its Dockerfiles name that tag) runs on this platform's code."""
    from .task import compatible_versions
    for n in (ISAAC, AGENT):
        for v in compatible_versions():
            if sh(docker() + ["tag", image(n), f"{n}:{v}"]).returncode:
                raise SystemExit(f"tagging {image(n)} as {n}:{v} failed (build it first: robodiy platform build)")


BEHAVIOR_IMAGE = ("docker.io/stanfordvl/behavior:3.9.2@sha256:2702900192741904e69a573aa7869ea51c592586f9791050796efc37faa893fb")


def platform_data(dest):
    """The BEHAVIOR-1K dataset for OmniGibson tasks (about 37 GB), once per host, with BEHAVIOR-1K's own downloader in the
    official image (as Embodied First Exam does): it prints the BEHAVIOR Data Bundle licence and asks you to accept it.
    The licence forbids redistribution: the data never goes into an image; every OmniGibson task mounts it read-only."""
    dest = Path(dest).expanduser().resolve(); dest.mkdir(parents=True, exist_ok=True)
    r = sh(docker() + ["run", "--rm", "-it", "-e", "OMNIGIBSON_DATA_PATH=/data", "-v", f"{dest}:/data", BEHAVIOR_IMAGE,
                       "python", "-m", "omnigibson.utils.asset_utils", "--download_omnigibson_robot_assets",
                       "--download_behavior_1k_assets", "--download_2026_challenge_task_instances"])
    if r.returncode or not (dest / "behavior-1k-assets").is_dir():
        raise SystemExit("the download did not finish (see above)")
    print(f"done. In every shell that runs OmniGibson tasks:\n  export ROBODIY_BEHAVIOR_DATA={dest}")


COMPAT_TOL_M = 0.001                  # compat: a part's final position within 1 mm of its gate's


def compat(task):
    """Maintainers, before listing an earlier version in platform/COMPATIBLE: re-run the reference of a task synced for it
    on this platform's images (privileged, public scene) and compare the final state with its gate's. True if the
    reference succeeds and every part ends where it ended in the gate, within COMPAT_TOL_M (another machine's floating
    point differs in the last digits)."""
    import re, tempfile
    gate = task.private_dir / "gate/trials/oracle1/final.json"
    if not gate.is_file():
        raise SystemExit(f"{task.name}: no gate evidence ({gate}: the task's private part)")
    want = {k: [round(x, 5) for x in v["pos"]] for k, v in json.loads(gate.read_text())["parts_final"].items()}
    need_images()
    stamp = time.strftime("%Y%m%d-%H%M%S")
    with tempfile.TemporaryDirectory(prefix="robodiy_compat_") as tmp:
        path = with_reference(task, materialize(task, "privileged", int(task.meta["public_seed"]), Path(tmp) / f"{task.base}-privileged"))
        for rel in ("environment/sim/Dockerfile", "environment/Dockerfile", "tests/Dockerfile"):
            f = Path(path) / rel
            if f.is_file():
                f.write_text(re.sub(r"(robodiy-(?:isaac51|agent)):[0-9.]+", rf"\1:{platform_version()}", f.read_text()))
        rw, trial, rc = harbor_trial(path, "oracle", REPO / ".robodiy/jobs", f"compat-{task.base}-{stamp}", env={"ROBODIY_VIDEO": "0"})
    got = _final_state(trial) if trial else None
    dev = None
    if got is not None and set(got) == set(want):
        dev = max((max(abs(a - b) for a, b in zip(got[k], want[k])) for k in want), default=0.0)
    same = dev is not None and dev <= COMPAT_TOL_M
    print(f"{task.name}: platform {platform_version()} against its gate on {task.platform}: reward {rw}, final state "
          + (f"{'within' if same else 'NOT within'} {1000 * COMPAT_TOL_M:.0f} mm of the gate's (largest deviation "
             f"{1000 * dev:.3f} mm)" if dev is not None else "MISSING or with other parts"), flush=True)
    return bool(same and rw and (rw.get("reward") if isinstance(rw, dict) else rw) == 1.0)


def need_images():
    missing = [n for n in (ISAAC, AGENT) if not have_image(n)]
    if missing:
        raise SystemExit(f"missing platform images {', '.join(image(n) for n in missing)}: run `robodiy platform build`")
    sh(docker() + ["volume", "create", SIM_CACHE], capture_output=True)


def own(path):
    """Give files a container wrote as root back to the user who runs robodiy."""
    if os.getuid() != 0 and Path(path).exists():
        subprocess.run(docker() + ["run", "--rm", "-v", f"{Path(path).resolve()}:/o", "--entrypoint", "chown", image(ISAAC),
                                   "-R", f"{os.getuid()}:{os.getgid()}", "/o"], capture_output=True)


def isaac_run(args, mounts, gpu=True, timeout=None):
    """One command in the simulator image (as root, the robodiy_sim library on PYTHONPATH)."""
    cmd = docker() + ["run", "--rm"] + (["--gpus", "all"] if gpu else []) + ["--shm-size", "8g", "-e", "NVIDIA_DRIVER_CAPABILITIES=all"]
    for host, ctr, mode in mounts:
        cmd += ["-v", f"{Path(host).resolve()}:{ctr}:{mode}"]
    cmd += ["-v", "robodiy_isaac51_tool_cache:/cache", image(ISAAC), "/opt/robodiy/runtime/run_isaac.sh"] + list(args)
    return sh(cmd, timeout=timeout)


def materialize(task, mode, seed, dst):
    """A runnable copy of the task (mode: standard or privileged) whose episode is the scene of `seed`: the robot
    service's episode.json and the verifier's carry it. The copy keeps the task's name (Harbor matches by name); it
    never goes into a repository."""
    from .sync import derive_twin
    dst = Path(dst)
    if dst.exists():
        shutil.rmtree(dst)
    if mode == "privileged":
        derive_twin(task, dst)
    else:
        shutil.copytree(task.dir, dst, ignore=shutil.ignore_patterns("media", "__pycache__", "gate", "solution", "controls"))
    for rel in ("environment/sim/task/episode.json", "tests/episode.json"):
        p = dst / rel; p.write_text(json.dumps({"seed": int(seed)}) + "\n")
        t = time.time_ns() - int.from_bytes(os.urandom(4), "big"); os.utime(p, ns=(t, t))       # Docker takes files of the same name, size and time for the same file: two tasks
        # built at the same moment would get one scene's seed (the verifier sees it, but the episode is lost)
    (dst / "tests/seeds.json").unlink(missing_ok=True)
    return dst


def with_reference(task, dst):
    """A runnable copy with the task's private reference in it (solution/: program.py, designs/ and the platform's
    solve.sh, which Harbor's oracle agent runs). The copy is temporary and never goes into a repository."""
    src = task.reference
    if not (src / "program.py").is_file():
        raise SystemExit(f"{task.base}: no reference solution at {src}/program.py (the task's private part, "
                         f"private/<name>/ or $ROBODIY_PRIVATE/<name>/: see docs/task-format.md)")
    sol = Path(dst) / "solution"
    if sol.exists():
        shutil.rmtree(sol)
    shutil.copytree(src, sol, ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "solve.sh"))
    (sol / "designs").mkdir(exist_ok=True)
    shutil.copy(REFERENCE_TEMPLATE / "solve.sh", sol / "solve.sh"); (sol / "solve.sh").chmod(0o755)
    return Path(dst)


def harbor_bin():
    for c in (shutil.which("harbor"), str(Path.home() / ".local/bin/harbor")):
        if c and Path(c).exists():
            return c
    raise SystemExit("harbor not found: `uv tool install --python 3.12 harbor==0.28.0`")


def harbor_trial(path, agent, jobs_dir, job_name, env=None, model=None, extra=()):
    """One Harbor trial of the task folder `path` with an agent (oracle, nop, the program agent, or a model's agent);
    returns (reward dict, trial dir, return code)."""
    need_images()
    cmd = [harbor_bin(), "run", "-p", path, "-a", agent, "--jobs-dir", jobs_dir, "--job-name", job_name, "-n", "1", "--yes"]
    if model:
        cmd += ["-m", model]
    cmd += list(extra)
    e = dict(os.environ, **(env or {}))
    e["PYTHONPATH"] = str(REPO) + (":" + e["PYTHONPATH"] if e.get("PYTHONPATH") else "")
    r = sh(cmd, env=e, cwd=REPO)
    if r.returncode < 0 or r.returncode in (130, 137, 143):        # interrupted (Ctrl-C, kill): stop, do not go on
        raise SystemExit(f"harbor run {job_name} was interrupted (exit {r.returncode}); nothing after it was run")
    rewards = sorted(Path(jobs_dir, job_name).glob("*/verifier/reward.json"))
    trials = sorted(p for p in Path(jobs_dir, job_name).iterdir() if p.is_dir()) if Path(jobs_dir, job_name).is_dir() else []
    return (json.loads(rewards[0].read_text()) if rewards else None), (trials[0] if trials else None), r.returncode


PROGRAM_AGENT = "agents.program_agent:ProgramAgent"


def seed_label(task, seed):
    """How a seed appears in job names and printed lines: by its number, except the hidden seed of a maintainers'
    overlay copy, which is never printed ("hidden")."""
    hidden = task.episode_seed() != int(task.meta["public_seed"])
    return "hidden" if hidden and int(seed) == task.episode_seed() else str(seed)


def run_program(task, program, designs=None, seed=None, mode="privileged", jobs_dir=None, label=None, video=False):
    """One episode of `program` (a run(api) program, as a reference or a control) on the seed of the folder's episode
    (the public seed, or the hidden one of an overlay copy) or `seed`, through Harbor with the program agent. Returns
    (reward dict, trial dir)."""
    jobs_dir = Path(jobs_dir or REPO / ".robodiy/jobs")
    seed = int(seed if seed is not None else task.episode_seed())
    stamp = time.strftime("%Y%m%d-%H%M%S")
    name = f"{task.base}-{label or Path(program).stem}-{seed_label(task, seed)}-{stamp}"
    with tempfile.TemporaryDirectory(prefix="robodiy_run_") as tmp:
        path = materialize(task, mode, seed, Path(tmp) / f"{task.base}-{mode}")
        env = {"ROBODIY_PROGRAM": str(Path(program).resolve()), "ROBODIY_VIDEO": "1" if video else "0"}
        if designs and Path(designs).is_dir():
            env["ROBODIY_PROGRAM_DESIGNS"] = str(Path(designs).resolve())
        rw, trial, rc = harbor_trial(path, PROGRAM_AGENT, jobs_dir, name, env=env)
    return rw, trial


def grade_cmd(task, program, designs=None, seeds=None, mode="privileged", video=False):
    """`robodiy grade`: run a program in the folder's episode (the public seed, or the hidden one of an overlay copy),
    or in one episode per seed of a list (robustness: `--seeds 21,23,25`)."""
    seeds = [int(x) for x in str(seeds).split(",") if x.strip()] if seeds else [task.episode_seed()]
    rows = []
    for s in seeds:
        rw, trial = run_program(task, program, designs, s, mode, video=video)
        rw = None if (rw or {}).get("infra_error") else rw                # the machine's fault: it says nothing about the program
        rows.append({"seed": seed_label(task, s), "reward": (rw or {}).get("reward"), "stage_progress": (rw or {}).get("stage_progress"), "trial": str(trial)})
        print(f"seed {seed_label(task, s)}: " + (f"reward {rows[-1]['reward']}  stages {rows[-1]['stage_progress']}" if rw else "no result (infrastructure error): run it again")
              + f"  ({trial})", flush=True)
    ok = sum(1 for r in rows if r["reward"] == 1.0); lost = sum(1 for r in rows if r["reward"] is None)
    print(f"{ok}/{len(rows) - lost} seeds solved" + (f", {lost} without a result" if lost else ""))
    return rows


def record_cmd(task):
    """media/oracle.mp4 and media/poster.jpg: the reference solution's episode on the public seed (privileged), with
    its video replayed and captioned by its api.caption() lines."""
    jobs_dir = REPO / ".robodiy/jobs"
    stamp = time.strftime("%Y%m%d-%H%M%S")
    with tempfile.TemporaryDirectory(prefix="robodiy_rec_") as tmp:
        seed = int(task.meta["public_seed"])
        path = with_reference(task, materialize(task, "privileged", seed, Path(tmp) / f"{task.base}-privileged"))
        rw, trial, rc = harbor_trial(path, "oracle", jobs_dir, f"record-{task.base}-{stamp}",
                                     env={"ROBODIY_VIDEO": "1", "ROBODIY_VIDEO_KIND": "reference"})
    vid = (trial / "verifier/replay.mp4") if trial else None
    if not vid or not vid.exists():
        raise SystemExit(f"no video from the reference's episode (reward {rw}); see {trial}")
    media = task.dir / "media"; media.mkdir(exist_ok=True)
    shutil.copy(vid, media / "oracle.mp4")                  # the full-quality video, as rendered
    code = ("import imageio.v2 as iio, sys; r = iio.get_reader(sys.argv[1]); n = r.count_frames(); "
            "iio.imwrite(sys.argv[2], r.get_data(int(n * 0.62)), quality=95)")
    isaac_run(["-c", code, "/m/oracle.mp4", "/m/poster.jpg"], [(media, "/m", "rw")], gpu=False)
    own(media)
    mb = (media / "oracle.mp4").stat().st_size / 1e6
    print(f"wrote media/oracle.mp4 ({mb:.0f} MB) and media/poster.jpg (reward of that episode: {rw}); "
          f"`robodiy media upload {task.dir.name}` puts them on the media dataset")


def _final_state(trial):
    try:
        f = json.loads((trial / "verifier/final.json").read_text())
        return {k: [round(x, 5) for x in v["pos"]] for k, v in f["parts_final"].items()}
    except Exception:
        return None


def _stopped(trial):
    """The last line of the error that ended the program of this trial, or None."""
    try:
        s = (trial / "agent/program.log").read_text()
        return None if s.startswith("exit code 0") else (s.strip().splitlines()[-1][:200] or "no message")
    except Exception:
        return None


def check(task, jobs_dir=None):
    """The gate: lint; the reference solution (privileged twin) succeeds on the public seed in two episodes that end in
    the same state; nothing done (Harbor's nop agent, standard) fails; every control (privileged twin) fails; the
    verifier's stages are the ones task.toml lists. Writes the evidence: gate/report.json (public, with the task) and
    the episodes' records in the task's private part (gate/trials/)."""
    from .lint import lint
    from .sync import sync_task
    sync_task(task, quiet=True)
    report = {"task": task.name, "platform": platform_version(), "started": time.strftime("%Y-%m-%dT%H:%M:%S"), "checks": {}}
    probs = lint(task)
    report["checks"]["lint"] = {"ok": not probs, "problems": probs}
    if probs:
        print("lint:\n  " + "\n  ".join(probs))
        old = task.dir / "gate/report.json"
        if old.is_file():                                          # an earlier pass is not of the task as it is now
            d = json.loads(old.read_text())
            if d.get("ok"):
                old.write_text(json.dumps({**d, "ok": False, "why": "robodiy lint fails on the task as it is now"}, indent=1) + "\n")
        return report
    need_images()
    jobs_dir = Path(jobs_dir or REPO / ".robodiy/jobs")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    seed = int(task.meta["public_seed"])
    with tempfile.TemporaryDirectory(prefix="robodiy_gate_") as tmp:
        priv = with_reference(task, materialize(task, "privileged", seed, Path(tmp) / f"{task.base}-privileged"))
        runs = [harbor_trial(priv, "oracle", jobs_dir, f"check-{task.base}-oracle{i}-{stamp}", env={"ROBODIY_VIDEO": "0"})
                for i in (1, 2)]
        same = _final_state(runs[0][1]) is not None and _final_state(runs[0][1]) == _final_state(runs[1][1])
        report["checks"]["reference solution (privileged): succeeds twice, same final state"] = {
            "ok": all(r[0] and r[0].get("reward") == 1.0 for r in runs) and same,
            "rewards": [r[0] for r in runs], "same_final_state": same, "trials": [str(r[1]) for r in runs]}
        rw, trial, rc = harbor_trial(task.dir, "nop", jobs_dir, f"check-{task.base}-nop-{stamp}", env={"ROBODIY_VIDEO": "0"})
        report["checks"]["nothing done (Harbor nop, standard): fails"] = {"ok": bool(rw) and rw.get("reward") == 0.0 and not rw.get("infra_error"),
                                                                         "reward": rw, "trial": str(trial)}
        names = None
        try:
            res = json.loads((runs[0][1] / "verifier/result.json").read_text())
            names = [st.get("name") for st in res.get("stages") or []]
        except Exception:
            pass
        want = list(task.meta.get("stages", []))
        report["checks"]["stages of verify.py = [metadata] stages"] = {"ok": names == want, "verify": names, "task.toml": want}
        for ctrl in task.controls():
            if ctrl.name == "nop.py":
                continue
            env = {"ROBODIY_PROGRAM": str(ctrl), "ROBODIY_VIDEO": "0"}
            if task.controls_designs.is_dir():
                env["ROBODIY_PROGRAM_DESIGNS"] = str(task.controls_designs)
            rw, trial, rc = harbor_trial(priv, PROGRAM_AGENT, jobs_dir, f"check-{task.base}-{ctrl.stem}-{stamp}", env=env)
            report["checks"][f"control {ctrl.name} (privileged): fails"] = {"ok": bool(rw) and rw.get("reward") == 0.0 and not rw.get("infra_error"),
                                                                            "reward": rw, "trial": str(trial)}
            stop = _stopped(trial)
            if stop:                                                # a control that breaks off at once shows nothing
                print(f"NOTE control {ctrl.name} ended with an error after {(rw or {}).get('n_actions')} requests ({stop}): make sure that it did what it is meant to show")
    ok = all(c["ok"] for c in report["checks"].values())
    report["ok"] = ok
    from .evidence import write_evidence
    ev = write_evidence(task, report)
    out = jobs_dir / f"check-{task.base}-{stamp}.json"; out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(report, indent=1, default=str))
    for k, v in report["checks"].items():
        detail = v.get("rewards") or v.get("reward") or v.get("problems") or {kk: vv for kk, vv in v.items() if kk != "ok"}
        print(("PASS " if v["ok"] else "FAIL ") + k + ("" if v["ok"] else f"  {json.dumps(detail, default=str)[:300]}"))
    print(("pass" if ok else "FAIL") + f"  (report: {out})")
    print(f"evidence: {ev.relative_to(task.dir.parent.parent)}/report.json (commit it with the task) and the episodes' records "
          f"in {task.private_dir}/gate/trials/ (private: `robodiy pack {task.dir.name}` packs them with the reference)" if ok else
          f"evidence of this failed gate: {ev}/report.json, {task.private_dir}/gate/trials/")
    return report


def hidden_cmd(task, overlay_root, redraw=False, seeds_file=None, run_reference=True):
    """The maintainers' run on the hidden scene. The task's hidden seed is drawn once (secret, by the system's random
    source) and kept in the maintainers' private repository (seeds_file, a checkout of RoboDIY-hidden: seeds.json,
    {task: seed}); without seeds_file, in the overlay. Writes overlay copies of the task in both modes whose episode is
    that scene (<overlay>/<name>-standard and <name>-privileged; never in this repository), then runs the reference
    solution there (privileged): it must succeed. The hidden seed is never printed. The controls and every other check
    are the contributor's gate (gate/). With run_reference False it only writes the overlay copies (for the evaluators,
    who run the models there; the maintainers check the reference)."""
    root = Path(overlay_root)
    std = root / f"{task.base}-standard"
    store = Path(seeds_file) if seeds_file else None
    seeds = json.loads(store.read_text()) if store and store.is_file() else {}
    seed = None if redraw else seeds.get(task.base)
    if seed is None and not redraw and (std / "environment/sim/task/episode.json").is_file():
        seed = Task(std).episode_seed()                                # an existing overlay's seed (kept from now on)
    if seed is None:
        rng = secrets.SystemRandom()
        while seed is None or seed == int(task.meta["public_seed"]):
            seed = rng.randrange(1000, 10**9)
        print(f"drew the hidden seed of {task.base}")
    if store and seeds.get(task.base) != seed:
        seeds[task.base] = int(seed)
        store.write_text(json.dumps(dict(sorted(seeds.items())), indent=1) + "\n")
        print(f"kept it in {store}: commit and push that repository (private)")
    for mode in ("standard", "privileged"):                          # the task's current files, the hidden scene
        materialize(task, mode, seed, root / f"{task.base}-{mode}")
    print(f"hidden overlay: {root}/{task.base}-standard and -privileged (keep this folder private)")
    if not run_reference:
        return True
    if not (task.reference / "program.py").is_file():
        raise SystemExit(f"{task.base}: no reference at {task.reference}/program.py (the contributor's package, unpacked)")
    rw, trial = run_program(Task(std), task.reference / "program.py", task.reference / "designs", label="hidden-reference")
    ok = bool(rw) and rw.get("reward") == 1.0 and not rw.get("infra_error")
    print(("pass" if ok else "FAIL") + f": the reference on the hidden scene: reward {(rw or {}).get('reward')}, "
          f"stages {(rw or {}).get('stage_progress')}  ({trial})")
    if not ok:
        print("tell the contributor how the episode failed (verifier/result.json), never the seed or its hidden values")
    return ok
