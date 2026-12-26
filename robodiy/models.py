"""Running models on RoboDIY Exam tasks, with the official harnesses unless you choose another.

`robodiy run [<task folder or tasks/>] -m <provider/model>`: any model on any task. The harness follows the provider
and is pinned: openai/* runs in Codex CLI 0.174.0, anthropic/* in Claude Code 2.1.337, gemini/* in Antigravity CLI
1.6.2 (agents/antigravity_agent.py), and three open models on Amazon Bedrock, bedrock/*, in Kimi Code 2.10.2
(agents/kimi_code_agent.py), all at high reasoning effort. `--harness`, `--version` and `--effort` change that;
`--harness` also takes any other Harbor agent (terminus-2, ...) or your own agent class (module:Class).

`robodiy eval <task>`: a contributor tests the official models (configs/official/*.yaml) on their task, once in each
mode, with their own accounts. What each run shows goes to gate/models/<config>-<mode>/ (the verifier's numbers and
verdict, the episode's final state and events, the robot requests, the agent and model as Harbor recorded them, tokens,
timing), committed with the task; its video and the agent's logs go to media/models/<config>-<mode>/, for the media
dataset (`robodiy media upload`).

Accounts: for Codex, a ChatGPT login on this machine (`codex login`) or OPENAI_API_KEY; for Claude Code, a token from
`claude setup-token` in CLAUDE_CODE_OAUTH_TOKEN, or ANTHROPIC_API_KEY; for Antigravity CLI, GEMINI_API_KEY; for Kimi Code,
AWS_BEARER_TOKEN_BEDROCK. Nothing else needs setting up.
"""
import gzip
import json
import os
import re
import shutil
import tempfile
import time
from pathlib import Path

from .task import MODES, REPO, platform_version

OFFICIAL = REPO / "configs" / "official"
ANTIGRAVITY = "agents.antigravity_agent:AntigravityCli"
KIMI = "agents.kimi_code_agent:KimiCode"
HARNESSES = {"openai": ("codex", "0.174.0"), "anthropic": ("claude-code", "2.1.337"),
             "gemini": (ANTIGRAVITY, "1.6.2"), "bedrock": (KIMI, "2.10.2")}              # provider: pinned harness
ALIAS = {"antigravity-cli": ANTIGRAVITY, "kimi-code": KIMI}      # Harbor's own agents leave the web tools on
HOSTS = {ANTIGRAVITY: ["generativelanguage.googleapis.com"],     # beyond the tasks' allowlist (OpenAI, Anthropic)
         KIMI: ["bedrock-runtime.us-west-2.amazonaws.com"]}
EFFORT = "high"
MODELS = "models"                       # gate/models/<config>-<mode>/ and media/models/<config>-<mode>/
KEEP = ("reward.json", "episode.json", "result.json", "final.json", "events.json", "designs_printed.json", "video.json")
NEEDS = {"codex": "log in once with `codex login` (a ChatGPT account), or export OPENAI_API_KEY",
         "claude-code": "export CLAUDE_CODE_OAUTH_TOKEN (from `claude setup-token`), or ANTHROPIC_API_KEY",
         ANTIGRAVITY: "export GEMINI_API_KEY (a key with billing from https://aistudio.google.com/app/api-keys)",
         KIMI: "export AWS_BEARER_TOKEN_BEDROCK (an Amazon Bedrock API key for us-west-2)"}
SECRET = re.compile(r"(sk-ant-[A-Za-z0-9_\-]{8,}|sk-[A-Za-z0-9_\-]{20,}|hf_[A-Za-z0-9]{20,}|gh[pousr]_[A-Za-z0-9]{20,}"
                    r"|github_pat_[A-Za-z0-9_]{20,}|AIza[A-Za-z0-9_\-]{30,}|AQ\.[A-Za-z0-9_\-]{20,}"
                    r"|ABSK[A-Za-z0-9+/=]{20,}|bedrock-api-key-[A-Za-z0-9+/=_\-]{20,})")


def official_configs():
    return sorted(OFFICIAL.glob("*.yaml"))


def read_config(path):
    """The agent of an official configuration: {"name", "model_name", "kwargs"} (from the configs' plain YAML)."""
    agent, kwargs, in_agents, in_kwargs = {}, {}, False, False
    for line in Path(path).read_text().splitlines():
        s = line.split("#", 1)[0].rstrip()
        if not s.strip():
            continue
        ind = len(s) - len(s.lstrip())
        if ind == 0:
            in_agents, in_kwargs = s.startswith("agents:"), False
            continue
        if not in_agents:
            continue
        key, _, val = s.strip().lstrip("- ").partition(":")
        val = val.strip().strip('"').strip("'")
        if key == "kwargs":
            in_kwargs = True
        elif in_kwargs and ind >= 6:
            kwargs[key] = val
        else:
            in_kwargs = False
            if key in ("name", "model_name"):
                agent[key] = val
    agent["kwargs"] = kwargs
    return agent


def credentials(harness):
    """The environment a harness needs from the user's own account, or None if there is none."""
    if harness == "codex":
        if os.environ.get("CODEX_AUTH_JSON_PATH"):
            return {}
        login = Path.home() / ".codex" / "auth.json"
        if login.is_file():
            return {"CODEX_AUTH_JSON_PATH": str(login)}
        return {} if os.environ.get("OPENAI_API_KEY") else None
    if harness == "claude-code":
        if os.environ.get("CLAUDE_CODE_OAUTH_TOKEN"):
            return {"CLAUDE_FORCE_OAUTH": "1"}
        return {} if os.environ.get("ANTHROPIC_API_KEY") else None
    if harness == ANTIGRAVITY:
        return {} if os.environ.get("GEMINI_API_KEY") else None
    if harness == KIMI:
        return {} if os.environ.get("AWS_BEARER_TOKEN_BEDROCK") else None
    return {}


def _harbor(cmd, env):
    from .run import harbor_bin, sh
    e = dict(os.environ, **env)
    e["PYTHONPATH"] = os.pathsep.join([str(REPO), os.getcwd()] + ([e["PYTHONPATH"]] if e.get("PYTHONPATH") else []))
    r = sh([harbor_bin()] + cmd, env=e, cwd=os.getcwd())
    if r.returncode < 0 or r.returncode in (130, 137, 143):
        raise SystemExit(f"harbor was interrupted (exit {r.returncode}); nothing after it was run")
    return r


def run_cmd(path, model, harness=None, version=None, effort=EFFORT, jobs_dir=None, job_name=None, concurrent=1):
    """`robodiy run`: one model on a task folder (one mode) or on tasks/ (every task, both modes). concurrent: trials at a
    time; one per GPU (docs/protocol.md)."""
    from .run import need_images
    from .report import table
    if model.startswith("google/"):                                # Harbor knows Google's API as "gemini"
        model = "gemini/" + model.split("/", 1)[1]
    provider = model.split("/", 1)[0] if "/" in model else ""
    if harness is None:
        if provider not in HARNESSES:
            raise SystemExit(f"no default harness for {model}: pass --harness (a Harbor agent such as terminus-2, "
                             f"or your own agent class, module:Class)")
        harness = HARNESSES[provider][0]
    harness = ALIAS.get(harness, harness)
    pinned = dict(HARNESSES.values())
    version = version or pinned.get(harness)
    env = credentials(harness)
    if env is None:
        raise SystemExit(f"{harness} needs your account: {NEEDS[harness]}")
    need_images()
    jobs_dir = Path(jobs_dir or "jobs")
    label = {v: k for k, v in ALIAS.items()}.get(harness, harness.replace(":", "-").replace(".", "-"))
    job_name = job_name or f"{label}-{model.split('/')[-1]}-{time.strftime('%Y%m%d-%H%M%S')}"
    cmd = ["run", "-p", path, "-a", harness, "-m", model, "--jobs-dir", jobs_dir, "--job-name", job_name, "-n", str(int(concurrent)), "--yes"]
    if version and harness in pinned:
        cmd += ["--ak", f"version={version}"]
    if effort and harness in pinned:
        cmd += ["--ak", f"reasoning_effort={effort}"]
    for host in HOSTS.get(harness, []):
        cmd += ["--allow-agent-host", host]
    _harbor(cmd, env)
    if (jobs_dir / job_name).is_dir():
        print(table([jobs_dir / job_name]))


def _gz(src, dst, redact=False):
    data = Path(src).read_bytes()
    if redact:
        data = SECRET.sub("<redacted>", data.decode("utf-8", "replace")).encode()
    with gzip.GzipFile(dst, "wb", mtime=0) as f:
        f.write(data)


def save_run(task, label, cfg, trial):
    """gate/models/<label>/ (committed) and media/models/<label>/ (the video and the agent's logs)."""
    from .evidence import _timing
    d = task.dir / "gate" / MODELS / label
    if d.exists():
        shutil.rmtree(d)
    d.mkdir(parents=True)
    v = Path(trial) / "verifier"
    for f in KEEP:
        if (v / f).is_file():
            shutil.copy(v / f, d / f)
    if (v / "api_calls.jsonl").is_file():
        _gz(v / "api_calls.jsonl", d / "api_calls.jsonl.gz")
    res = json.loads((Path(trial) / "result.json").read_text())
    conf = json.loads((Path(trial) / "config.json").read_text()) if (Path(trial) / "config.json").is_file() else res.get("config") or {}
    ag, info, ar = conf.get("agent") or {}, res.get("agent_info") or {}, res.get("agent_result") or {}
    run = {"config": Path(cfg).name, "platform": platform_version(),
           "agent": {"name": ag.get("name") or info.get("name"), "version": info.get("version"),
                     "model": ag.get("model_name"), "kwargs": ag.get("kwargs") or {}},
           "timeout_multiplier": conf.get("timeout_multiplier"), "agent_timeout_multiplier": conf.get("agent_timeout_multiplier"),
           "tokens": {"input": ar.get("n_input_tokens"), "cache": ar.get("n_cache_tokens"), "output": ar.get("n_output_tokens")},
           "cost_usd": ar.get("cost_usd"), "harbor_exception": (res.get("exception_info") or {}).get("exception_type")}
    (d / "run.json").write_text(json.dumps(run, indent=1) + "\n")
    (d / "timing.json").write_text(json.dumps(_timing(trial), indent=1) + "\n")
    m = task.dir / "media" / MODELS / label
    if m.exists():
        shutil.rmtree(m)
    m.mkdir(parents=True)
    if (v / "replay.mp4").is_file():
        shutil.copy(v / "replay.mp4", m / "replay.mp4")
    a = Path(trial) / "agent"
    for f in sorted(a.glob("*")) if a.is_dir() else []:
        if f.is_file() and f.suffix in (".json", ".txt", ".jsonl", ".log"):
            _gz(f, m / f"{f.name}.gz", redact=True)
    return d, run


def eval_cmd(task, only=None, modes=MODES, rerun=False, jobs_dir=None):
    """`robodiy eval`: every official model on the task, once in each mode."""
    from .run import harbor_bin, need_images, materialize, own
    rep = task.dir / "gate" / "report.json"
    if not rep.is_file() or not json.loads(rep.read_text()).get("ok"):
        raise SystemExit(f"run the gate first (`robodiy check {task.dir.name}`): the models are tested on a task that passed it")
    need_images()
    cfgs = [c for c in official_configs() if not only or any(o in c.stem for o in only)]
    jobs_dir = Path(jobs_dir or REPO / ".robodiy/jobs")
    stamp = time.strftime("%Y%m%d-%H%M%S")
    missing, done = [], []
    for cfg in cfgs:
        agent = read_config(cfg)
        env = credentials(agent["name"])
        if env is None:
            missing.append(f"{cfg.stem}: {agent['name']} needs your account: {NEEDS.get(agent['name'], '')}")
            continue
        for mode in modes:
            label = f"{cfg.stem}-{mode}"
            if (task.dir / "gate" / MODELS / label / "run.json").is_file() and not rerun:
                print(f"{label}: already in gate/models (--rerun to run it again)")
                continue
            job = f"eval-{task.base}-{label}-{stamp}"
            with tempfile.TemporaryDirectory(prefix="robodiy_eval_") as tmp:
                path = materialize(task, mode, int(task.meta["public_seed"]), Path(tmp) / f"{task.base}-{mode}")
                _harbor(["run", "-c", cfg, "-p", path, "--jobs-dir", jobs_dir, "--job-name", job, "--yes"], env)
            trials = sorted(p for p in (jobs_dir / job).iterdir() if p.is_dir()) if (jobs_dir / job).is_dir() else []
            if not trials:
                missing.append(f"{label}: Harbor made no trial (see {jobs_dir / job})")
                continue
            own(trials[0])
            d, run = save_run(task, label, cfg, trials[0])
            rw = json.loads((d / "reward.json").read_text()) if (d / "reward.json").is_file() else {}
            done.append(label)
            print(f"{label}: reward {rw.get('reward')}  stages {rw.get('stage_progress')}  "
                  f"input tokens {run['tokens']['input']}  ({trials[0]})", flush=True)
    for s in missing:
        print(f"not run: {s}")
    print(f"{len(done)} run(s) written to gate/models/; commit them, then `robodiy media upload {task.dir.name}` "
          f"(the videos and the agents' logs in media/models/)")
    return not missing
