"""The gate's evidence and its review.

`robodiy check` writes the evidence in two parts. gate/report.json, in the task folder (public, committed with the
task): what every check concluded, each episode's reward and stage progress, the machine and versions it ran on, and the
digest of the private part. gate/trials/<episode>/, in the task's private part (private/<name>/, never in the
repository; `robodiy pack` sends it to the maintainers with the reference): for every episode the verifier's output
(reward, every predicate and stage), the final state, the events and requests, the timing. A maintainer, with the
contributor's package unpacked, runs `robodiy review <task>` (no GPU, seconds): the evidence is complete and current (no
file of the task changed in git after the evidence was committed), of this platform version and matches the package
(digest); every episode was of the public scene in the right mode; the reference succeeded twice in the same final
state; nothing done and every control failed. The official models' runs (`robodiy eval`, gate/models/) are checked when
present; a contributed task needs all ten before it is merged (CONTRIBUTING step 6).
"""
import gzip
import hashlib
import json
import platform as _platform
import shutil
import subprocess
import time
from pathlib import Path

from .task import MODES, PLATFORM_FILES, platform_version, accepted_versions

EVIDENCE = "gate"
KEEP = ("reward.json", "result.json", "final.json", "events.json", "video.json", "episode.json", "designs_printed.json")


def _sh(cmd):
    try:
        return subprocess.run(cmd, capture_output=True, text=True, timeout=20).stdout.strip()
    except Exception:
        return ""


def machine():
    cpu = next((l.split(":", 1)[1].strip() for l in Path("/proc/cpuinfo").read_text().splitlines()
                if l.startswith("model name")), "") if Path("/proc/cpuinfo").exists() else _platform.processor()
    from .run import harbor_bin
    try:
        harbor = _sh([harbor_bin(), "--version"])
    except SystemExit:
        harbor = ""
    return {"gpu": _sh(["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"]), "cpu": cpu,
            "cpus": _sh(["nproc"]), "os": _platform.platform(), "harbor": harbor}


def _label(task, trial):
    """oracle1, nop, stock_only, ... from the job name check-<base>-<label>-<stamp>."""
    job = Path(trial).parent.name
    core = job[len(f"check-{task.base}-"):]
    return core.rsplit("-", 2)[0] if core.count("-") >= 2 else core


def _timing(trial):
    try:
        r = json.loads((Path(trial) / "result.json").read_text())
    except Exception:
        return {}
    out = {k: r.get(k) for k in ("started_at", "finished_at")}
    ex = r.get("exception_info") or {}
    out["harbor_exception"] = ex.get("exception_type")
    try:
        from datetime import datetime
        f = lambda s: datetime.fromisoformat(s.replace("Z", "+00:00"))
        out["trial_minutes"] = round((f(r["finished_at"]) - f(r["started_at"])).total_seconds() / 60, 1)
    except Exception:
        pass
    return out


def private_digest(task):
    """sha256 over the private part that the gate used: the reference (solution/), the controls and the episodes'
    records (gate/trials/). gate/report.json carries it, so a package can be matched with its pull request."""
    h = hashlib.sha256()
    root = task.private_dir
    for sub in ("solution", "controls", "gate/trials"):
        for p in sorted(x for x in (root / sub).rglob("*") if x.is_file() and "__pycache__" not in x.parts and x.suffix != ".pyc"):
            h.update(str(p.relative_to(root)).encode()); h.update(p.read_bytes())
    return h.hexdigest()


def write_evidence(task, report):
    """gate/report.json (public) and the task's private gate/trials/<label>/ from the trials of a `robodiy check`
    report."""
    root = task.dir / EVIDENCE
    proot = task.private_dir / EVIDENCE
    for old in (root / "report.json", root / "trials", proot / "trials"):      # gate/models/ (`robodiy eval`) stays
        if old.is_dir():
            shutil.rmtree(old)
        elif old.exists():
            old.unlink()
    root.mkdir(parents=True, exist_ok=True)
    (proot / "trials").mkdir(parents=True)
    trials = []
    for name, c in report["checks"].items():
        for t in (c.get("trials") or ([c["trial"]] if c.get("trial") else [])):
            if t and t != "None" and Path(t).is_dir():
                trials.append((name, Path(t)))
    index = []
    for check_name, trial in trials:
        label = _label(task, trial)
        d = proot / "trials" / label; d.mkdir(parents=True, exist_ok=True)
        v = trial / "verifier"
        for f in KEEP:
            if (v / f).is_file():
                shutil.copy(v / f, d / f)
        if (v / "api_calls.jsonl").is_file():
            with open(v / "api_calls.jsonl", "rb") as src, gzip.GzipFile(d / "api_calls.jsonl.gz", "wb", mtime=0) as dst:
                shutil.copyfileobj(src, dst)
        for f in sorted((trial / "agent").glob("*")) if (trial / "agent").is_dir() else []:
            if f.is_file() and f.suffix in (".log", ".txt") and f.stat().st_size < 200_000:
                shutil.copy(f, d / f"agent_{f.name}")
        tm = _timing(trial)
        (d / "timing.json").write_text(json.dumps(tm, indent=1) + "\n")
        rw = json.loads((d / "reward.json").read_text()) if (d / "reward.json").is_file() else None
        index.append({"label": label, "check": check_name, "reward": (rw or {}).get("reward"),
                      "stage_progress": (rw or {}).get("stage_progress"), "trial_minutes": tm.get("trial_minutes")})
    rep = {"task": task.name, "ok": report.get("ok"), "platform": platform_version(),
           "protocol": task.meta.get("protocol"), "public_seed": int(task.meta["public_seed"]),
           "started": report.get("started"), "finished": time.strftime("%Y-%m-%dT%H:%M:%S"), "machine": machine(),
           "checks": {k: {"ok": v["ok"]} for k, v in report["checks"].items()}, "lint": report["checks"].get("lint", {}).get("problems", []),
           "trials": index, "private_digest": private_digest(task)}
    (root / "report.json").write_text(json.dumps(rep, indent=1, default=str) + "\n")
    return root


def _git(task, *args):
    try:
        r = subprocess.run(["git", *args], capture_output=True, text=True, cwd=task.dir, timeout=30)
        return r.stdout.strip() if r.returncode == 0 else None
    except Exception:
        return None


def current(task):
    """Problems if a file of the task changed after its evidence: uncommitted changes, or a commit after the one that
    last wrote gate/report.json (or a model's gate/models/<run>/run.json). Not counted: gate/, media/, README.md, card.md,
    and the platform's files (kept identical to the template, checked by lint; a platform change that matters is a new
    platform version, which the review checks too). Outside git, nothing can be said."""
    rel = lambda *p: str(Path(*p))
    if _git(task, "rev-parse", "--is-inside-work-tree") != "true":
        return [], "not in a git checkout: cannot tell whether the task changed after the gate"
    excl = [":(exclude)gate", ":(exclude)README.md", ":(exclude)card.md", ":(exclude)media"] + \
           [f":(exclude){f}" for f in PLATFORM_FILES]
    dirty = _git(task, "status", "--porcelain", "--", ".", *excl)
    probs = []
    if dirty:
        probs.append("uncommitted changes to the task after the gate:\n      " + dirty.replace("\n", "\n      "))
    marks = [(rel(EVIDENCE, "report.json"), "the gate's evidence", f"robodiy check {task.dir.name}")]
    for r in sorted((task.dir / EVIDENCE / "models").glob("*/run.json")):
        marks.append((rel(EVIDENCE, "models", r.parent.name, "run.json"), f"the run {r.parent.name}",
                      f"robodiy eval {task.dir.name} --rerun"))
    for path, what, fix in marks:
        commit = _git(task, "log", "-1", "--format=%H", "--", path)
        if not commit:
            probs.append(f"{path} is not committed")
            continue
        later = _git(task, "log", "--format=%h %s", f"{commit}..HEAD", "--", ".", *excl)
        if later:
            probs.append(f"the task changed after the commit with {what} (rerun `{fix}`):\n      "
                         + later.replace("\n", "\n      "))
    return probs, None


def review(task):
    """Check a task's gate evidence. Returns (problems, summary lines)."""
    from .lint import lint
    probs, lines = [], []
    root = task.dir / EVIDENCE
    if not (root / "report.json").is_file():
        return [f"no {EVIDENCE}/report.json: run `robodiy check` and commit {EVIDENCE}/"], lines
    rep = json.loads((root / "report.json").read_text())
    probs += [f"lint: {p}" for p in lint(task)]
    proot = task.private_dir / EVIDENCE
    if not (task.reference / "program.py").is_file() or not (proot / "trials").is_dir():
        probs.append(f"the private part is missing ({task.private_dir}: solution/, controls/, gate/trials/): unpack the "
                     f"contributor's package there (`unzip <name>-reference.zip -d private/`, or set ROBODIY_PRIVATE)")
        return probs, lines
    if rep.get("private_digest") != private_digest(task):
        probs.append("the private part does not match gate/report.json (private_digest): not the package of this gate")
    if not rep.get("ok"):
        probs.append("the gate did not pass: " + ", ".join(k for k, v in rep.get("checks", {}).items() if not v.get("ok")))
    stale, note = current(task)
    probs += stale
    if rep.get("platform") not in accepted_versions():
        probs.append(f"the gate ran on platform {rep.get('platform')}, this repository is {platform_version()}: rerun it")
    controls = [c.stem for c in task.controls() if c.name != "nop.py"]
    expect = {"oracle1": ("privileged", 1.0), "oracle2": ("privileged", 1.0), "nop": ("standard", 0.0),
              **{c: ("privileged", 0.0) for c in controls}}
    finals = {}
    for label, (mode, reward) in expect.items():
        d = proot / "trials" / label
        if not (d / "reward.json").is_file() or not (d / "final.json").is_file() or not (d / "result.json").is_file():
            probs.append(f"{label}: no evidence (reward.json, result.json, final.json)"); continue
        rw = json.loads((d / "reward.json").read_text()); fin = json.loads((d / "final.json").read_text())
        res = json.loads((d / "result.json").read_text())
        if rw.get("public_seed") != 1:
            probs.append(f"{label}: the episode is not of the public scene")
        if fin.get("mode") != mode:
            probs.append(f"{label}: ran in the {fin.get('mode')} mode, expected {mode}")
        if rw.get("infra_error"):
            probs.append(f"{label}: infrastructure error")
        if rw.get("reward") != reward or bool(res.get("success")) != (reward == 1.0):
            probs.append(f"{label}: reward {rw.get('reward')} (verify.py success {res.get('success')}), expected {reward}")
        if label.startswith("oracle"):
            finals[label] = {k: [round(x, 5) for x in v["pos"]] for k, v in (fin.get("parts_final") or {}).items()}
            names = [st.get("name") for st in res.get("stages") or []]
            if names != list(task.meta.get("stages", [])):
                probs.append(f"{label}: verify.py stages {names} differ from [metadata] stages")
        failed = [k for k, v in (res.get("predicates") or {}).items() if not v.get("ok")]
        tm = json.loads((d / "timing.json").read_text()) if (d / "timing.json").is_file() else {}
        lines.append(f"{label:12s} {mode:10s} reward {rw.get('reward')}  stages {rw.get('stage_progress')}  "
                     f"sim {rw.get('sim_time_s')} s  trial {tm.get('trial_minutes')} min  "
                     + ("all predicates hold" if not failed else "failed: " + ", ".join(failed)))
    if len(finals) == 2 and finals.get("oracle1") != finals.get("oracle2"):
        probs.append("the reference's two episodes ended in different states")
    if (root / "models").is_dir():                   # the official models' runs (required to merge a contributed task)
        rp, rl = review_models(task, root)
        probs += rp
    else:
        rp, rl = [], ["the official models on this task: not run yet (required before a contributed task is merged)"]
    m = rep.get("machine") or {}
    lines += rl
    lines.insert(0, f"gate of {rep.get('task')} on {rep.get('finished')}: platform {rep.get('platform')}, GPU {m.get('gpu')}, "
                    f"{m.get('cpus')} CPUs, {m.get('harbor')}")
    if note:
        lines.append(f"note: {note}")
    return probs, lines


def review_models(task, root):
    """gate/models/: every official model, both modes, as configured. The rewards are what they are: they say how hard
    the task is."""
    from .models import MODELS, official_configs, read_config
    probs, lines = [], ["the official models on this task (gate/models/):"]
    for cfg in official_configs():
        want = read_config(cfg)
        for mode in MODES:
            label = f"{cfg.stem}-{mode}"
            d = root / MODELS / label
            if not (d / "run.json").is_file() or not (d / "reward.json").is_file():
                probs.append(f"models/{label}: not run (`robodiy eval {task.dir.name}`)")
                continue
            run = json.loads((d / "run.json").read_text())
            rw = json.loads((d / "reward.json").read_text())
            ag = run.get("agent") or {}
            kw = {k: str(v) for k, v in (ag.get("kwargs") or {}).items()}
            if ag.get("name") != want.get("name") or ag.get("model") != want.get("model_name") or \
                    any(kw.get(k) != v for k, v in want["kwargs"].items()):
                probs.append(f"models/{label}: ran {ag.get('name')} {ag.get('model')} {kw}, not {cfg.name}")
            if run.get("timeout_multiplier") not in (None, 1.0) or run.get("agent_timeout_multiplier") not in (None, 1.0):
                probs.append(f"models/{label}: the time limits were changed")
            if run.get("platform") not in accepted_versions():
                probs.append(f"models/{label}: ran on platform {run.get('platform')}, this repository is {platform_version()}")
            if rw.get("public_seed") != 1:
                probs.append(f"models/{label}: the episode is not of the public scene")
            if bool(rw.get("privileged")) != (mode == "privileged"):
                probs.append(f"models/{label}: not in the {mode} mode")
            tin = (run.get("tokens") or {}).get("input")
            if rw.get("infra_error") or not tin:
                probs.append(f"models/{label}: the agent never reached its model or the episode broke (infrastructure, "
                             f"credentials): rerun it")
            lines.append(f"  {label:38s} reward {rw.get('reward')}  stages {rw.get('stage_progress')}  "
                         f"sim {rw.get('sim_time_s')} s  looks {rw.get('n_looks')}  prints {rw.get('prints')}  "
                         f"input tokens {tin}")
    return probs, lines
