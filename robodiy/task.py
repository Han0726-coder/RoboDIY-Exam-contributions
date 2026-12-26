"""A RoboDIY Exam task folder: its task.toml, the files the platform derives from it, and where everything lives."""
import json
import os
import re
import tomllib
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PLATFORM = REPO / "platform"
TEMPLATE = REPO / "templates" / "task"
# A task's reference (solution/), its controls (controls/) and the records of the gate's episodes (gate/trials/) are
# private: they never enter this repository. A contributor keeps them in private/<name>/ (git-ignored) and sends them to
# the maintainers packed (`robodiy pack`); the maintainers keep them in their private store. ROBODIY_PRIVATE points
# robodiy at another folder of the same layout (<dir>/<name>/), such as a checkout of that store.
PRIVATE = Path(os.environ.get("ROBODIY_PRIVATE") or REPO / "private")
REFERENCE_TEMPLATE = REPO / "templates" / "reference"
EMAIL = "yunbeizhang.ml@gmail.com"          # where a contributor sends the packed reference (`robodiy pack`)
# where a task happens; "other" (with [metadata] setting_other naming it) until the maintainers add a new one
SETTINGS = ("kitchen", "home", "industrial", "lab", "hospital", "electronics", "other")
# a task's name: four or five lowercase words joined by dashes, saying what is done (repair-the-failed-server-node)
NAME_RULE = re.compile(r"^[a-z0-9]+(?:-[a-z0-9]+){3,4}$")
NAME_HELP = ("a task's name is four or five lowercase words joined by dashes that say what is done, "
             "for example repair-the-failed-server-node or book-from-packed-shelf")
MODES = ("standard", "privileged")         # interactive mode: sensors only / plus exact poses and sizes
REQUIRED_META = {
    "title": str, "setting": str, "mode": str, "simulator": str, "robot": str, "diy": int, "tool_changes": int,
    "stages": list, "hidden_property": list, "public_seed": int, "sim_budget_s": (int, float), "authors": list,
    "license": str, "protocol": str,
}
# files the platform owns: a task keeps them byte-identical to the template (lint checks), so a platform fix reaches
# every task by `robodiy sync`
PLATFORM_FILES = ["environment/Dockerfile", "environment/docker-compose.yaml", "environment/sim/Dockerfile",
                  "tests/Dockerfile", "tests/docker-compose.yaml", "tests/test.sh"]
PRIVATE_FILES = ["solution/program.py", "controls/nop.py", "controls/stock_only.py"]   # private/<name>/, at least


def platform_version():
    return (PLATFORM / "VERSION").read_text().strip()


def compatible_versions():
    """Earlier platform versions this one reproduces (platform/COMPATIBLE): a task synced, gated and run on one of them
    runs identically here (every later feature is opt-in), so its evidence stands. A version is listed only after
    `robodiy platform compat` re-ran each of its tasks' reference here and found the gate's final state."""
    p = PLATFORM / "COMPATIBLE"
    lines = p.read_text().splitlines() if p.is_file() else []
    return [v.strip() for v in lines if v.strip() and not v.startswith("#")]


def accepted_versions():
    return [platform_version()] + compatible_versions()


SIMULATORS = ("isaac-sim-5.1", "omnigibson")   # [metadata] simulator: Isaac Sim, or a BEHAVIOR-1K house in OmniGibson (3.9.2, the image's)


def template_file(task, rel):
    """The template a platform file of this task comes from (an OmniGibson task's compose mounts the BEHAVIOR data)."""
    if rel == "environment/docker-compose.yaml" and task.is_omnigibson:
        return TEMPLATE.parent / "omnigibson" / rel
    return TEMPLATE / rel


class Task:
    def __init__(self, path):
        self.dir = Path(path).resolve()
        if not (self.dir / "task.toml").is_file():
            raise SystemExit(f"{self.dir}: no task.toml (is this a task folder?)")
        self.toml = tomllib.loads((self.dir / "task.toml").read_text())
        self.meta = self.toml.get("metadata", {})

    @property
    def name(self):
        return self.toml.get("task", {}).get("name", "")

    @property
    def slug(self):
        return self.dir.name

    @property
    def scene_dir(self):
        """The task's scene code (environment/sim/task/), which the robot service runs."""
        return self.dir / "environment" / "sim" / "task"

    @property
    def base(self):
        """The task's name without its mode suffix (repair-the-failed-server-node for repair-the-failed-server-node-standard)."""
        for m in MODES:
            if self.slug.endswith("-" + m):
                return self.slug[: -len(m) - 1]
        return self.slug

    @property
    def mode(self):
        return self.meta.get("mode", "standard")

    @property
    def is_twin(self):
        """A derived folder (<name>-privileged), written by `robodiy sync` from <name>-standard."""
        return self.mode == "privileged"

    def twin_dir(self, mode="privileged"):
        return self.dir.parent / f"{self.base}-{mode}"

    @property
    def is_omnigibson(self):
        return str(self.meta.get("simulator", "")).startswith("omnigibson")

    @property
    def platform(self):
        """The platform version this folder was synced for (robodiy.json), if this platform accepts it; else this one."""
        try:
            v = json.loads((self.scene_dir / "robodiy.json").read_text()).get("platform")
        except Exception:
            v = None
        return v if v in accepted_versions() else platform_version()

    def runtime_config(self, platform=None):
        """What the robot service and the verifier need (environment/sim/task/robodiy.json and tests/robodiy.json).
        Options a task does not use are left out, so that a task of an earlier version keeps its file."""
        m = self.meta
        return {"task": self.name, "mode": self.mode, "public_seed": int(m["public_seed"]),
                "sim_budget_s": float(m.get("sim_budget_s", 900)),
                **({"max_prints": int(m["max_prints"])} if int(m.get("max_prints", 3)) != 3 else {}),
                "stages": list(m.get("stages", [])),
                **({"arms": 2} if int(m.get("arms", 1)) == 2 else {}),
                **({"simulator": "omnigibson"} if self.is_omnigibson else {}),
                "workspace_bounds": m.get("workspace_bounds"), "platform": platform or platform_version()}

    def episode_seed(self):
        """The seed of this folder's episode: the public seed, or the hidden one in a maintainers' overlay copy."""
        p = self.scene_dir / "episode.json"
        return int(json.loads(p.read_text())["seed"]) if p.exists() else int(self.meta["public_seed"])

    @property
    def private_dir(self):
        """The task's private part: solution/, controls/, gate/trials/ and REFERENCE.md (never in this repository)."""
        return PRIVATE / self.base

    @property
    def reference(self):
        """The reference solution: private/<name>/solution/ (program.py and designs/)."""
        return self.private_dir / "solution"

    def controls(self):
        d = self.private_dir / "controls"
        return sorted(p for p in d.glob("*.py")) if d.is_dir() else []

    @property
    def controls_designs(self):
        return self.private_dir / "controls" / "designs"


def find_tasks(root=None, twins=True):
    root = Path(root or REPO / "tasks")
    tasks = [Task(p.parent) for p in sorted(root.rglob("task.toml"))]
    return tasks if twins else [t for t in tasks if not t.is_twin]
