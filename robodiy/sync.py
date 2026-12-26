"""`robodiy new` and `robodiy sync`: create a task from the template, keep the files the platform derives from task.toml
and from the task's own sources up to date, and derive the task's privileged twin. Sync never touches what a
contributor writes (except the four platform sections of instruction.md, which are the platform's text)."""
import json
import shutil
from pathlib import Path

from .apiref import api_reference
from .task import NAME_HELP, NAME_RULE, PLATFORM_FILES, REFERENCE_TEMPLATE, SETTINGS, TEMPLATE, Task, platform_version, template_file

PLATFORM_SECTIONS = ["## How you control the robot", "## Rules", "## Time limit"]
OBSERVATION = {
    "standard": "The poses and sizes of the objects are not reported: find them with the cameras, the depth images and "
                "touch.",
    "privileged": "In this episode `./robot observe` also reports the exact poses and sizes of the objects and fixtures "
                  "(`objects`, `fixtures`).",
}
CAMERA_NAMES = "(the fixed cameras of the cell and `wrist`, on the hand; `./robot spec` lists them)"


def new_task(dest, setting, title=None):
    dest = Path(dest)
    if setting not in SETTINGS:
        raise SystemExit(f"setting must be one of {', '.join(SETTINGS)}")
    if not dest.name.endswith("-standard"):
        raise SystemExit(f"a task folder is named <name>-standard ({dest.name}); `robodiy sync` derives <name>-privileged")
    if not NAME_RULE.match(dest.name[: -len("-standard")]):
        raise SystemExit(f"{dest.name}: {NAME_HELP}")
    if dest.exists():
        raise SystemExit(f"{dest} exists")
    shutil.copytree(TEMPLATE, dest)
    name = dest.name
    toml = (dest / "task.toml").read_text()
    toml = toml.replace("robodiy-exam/<task-folder-name>", f"robodiy-exam/{name}")
    toml = toml.replace('setting = "<kitchen | home | industrial | lab | hospital | electronics | other>"', f'setting = "{setting}"')
    if setting == "other":
        toml = toml.replace('# setting_other = ""                    # only with setting = "other": where it happens (a greenhouse, a ship\'s galley)',
                            'setting_other = "<where it happens: a greenhouse, a ship\'s galley, ...>"')
    if title:
        toml = toml.replace('title = "<Short title, as on the site>"', f'title = {json.dumps(title, ensure_ascii=False)}')
        for rel in ("instruction.md", "README.md", "card.md"):
            f = dest / rel
            f.write_text(f.read_text().replace("<Title>", title, 1))
    readme = dest / "README.md"
    readme.write_text(readme.read_text().replace("<Setting>", setting.capitalize()))
    (dest / "task.toml").write_text(toml)
    scene = dest / "environment/sim/task/scene.py"
    s = scene.read_text().replace('TASK_ID = "<task_folder_name>"', f'TASK_ID = "{name[:-len("-standard")]}"')
    if title:
        s = s.replace('TITLE = "<Title shown in videos>"', f'TITLE = {title!r}')
    scene.write_text(s)
    t = Task(dest)
    (dest / "instruction.md").write_text(platform_sections(t, (dest / "instruction.md").read_text()))
    sync_task(t)
    priv = t.private_dir                       # the reference, the controls and REFERENCE.md: private, never in git
    if not priv.exists():
        shutil.copytree(REFERENCE_TEMPLATE, priv, ignore=shutil.ignore_patterns("solve.sh"))
        if title:
            (priv / "REFERENCE.md").write_text((priv / "REFERENCE.md").read_text().replace("<Title>", title, 1))
    print(f"created {dest} and its private part {priv} (git-ignored). Next: fill in every <...> in task.toml, "
          f"instruction.md, README.md, card.md and environment/sim/task/scene.py (GOAL, LEVEL{'' if title else ', TITLE'}); "
          f"write tests/verify.py; write the reference ({priv}/solution/) and the controls ({priv}/controls/); then "
          f"`robodiy sync {dest}`, `robodiy lint` and the steps of CONTRIBUTING.md.")


def instruction_numbers(task, text, mode=None):
    minutes = int(round(float(task.toml.get("agent", {}).get("timeout_sec", 2700)) / 60))
    mode = mode or task.mode
    return (text.replace("{minutes}", str(minutes))
                .replace("{sim_budget}", str(int(float(task.meta.get("sim_budget_s", 900)))))
                .replace("{max_prints}", str(int(task.meta.get("max_prints", 3))))
                .replace("{cameras}", CAMERA_NAMES)
                .replace("{observation}", OBSERVATION[mode]))


def _split(md):
    head, secs, cur = [], [], None
    for line in md.splitlines():
        if line.startswith("## "):
            cur = [line.rstrip(), []]; secs.append(cur)
        elif cur is None:
            head.append(line)
        else:
            cur[1].append(line)
    return head, secs


def platform_sections(task, text, mode=None):
    """instruction.md with the platform's sections set to the template's text, this task's numbers and its mode (a
    missing one is appended). Everything else is the contributor's and stays as it is."""
    ref_secs = {h: body for h, body in _split(instruction_numbers(task, (TEMPLATE / "instruction.md").read_text(), mode))[1]}
    head, secs = _split(text)
    seen = set()
    for sec in secs:
        if sec[0] in PLATFORM_SECTIONS:
            sec[1] = ref_secs[sec[0]]; seen.add(sec[0])
    for h in PLATFORM_SECTIONS:
        if h not in seen:
            secs.append([h, ref_secs[h]])
    lines = list(head)
    for h, body in secs:
        if lines and lines[-1].strip():
            lines.append("")
        lines += [h] + list(body)
    return "\n".join(lines).rstrip("\n") + "\n"


def _writer(d, written):
    def write(rel, data, mode=None):
        p = d / rel
        p.parent.mkdir(parents=True, exist_ok=True)
        old = p.read_bytes() if p.exists() else None
        new = data.encode() if isinstance(data, str) else data
        if old != new:
            p.write_bytes(new); written.append(rel)
        if mode:
            p.chmod(mode)
    return write


def derive_twin(task, dst=None):
    """The privileged twin of a standard task: the same folder, with mode = "privileged" in task.toml, the robot service
    started in privileged mode, and the instruction's observation line for that mode. Written to <name>-privileged."""
    dst = Path(dst or task.twin_dir("privileged"))
    if dst.exists():
        shutil.rmtree(dst)
    shutil.copytree(task.dir, dst, ignore=shutil.ignore_patterns("__pycache__", "*.pyc", "media", "gate", "solution", "controls"))
    toml = (dst / "task.toml").read_text()
    toml = toml.replace(f'name = "robodiy-exam/{task.slug}"', f'name = "robodiy-exam/{dst.name}"')
    toml = toml.replace('mode = "standard"', 'mode = "privileged"', 1)
    (dst / "task.toml").write_text(toml)
    comp = dst / "environment/docker-compose.yaml"
    comp.write_text(comp.read_text().replace('ROBODIY_MODE: "standard"', 'ROBODIY_MODE: "privileged"'))
    twin = Task(dst)
    for rel in ("instruction.md", "environment/workspace/instruction.md"):
        (dst / rel).write_text(platform_sections(twin, (dst / rel).read_text(), "privileged"))
    (dst / "environment/workspace/api_reference.md").write_text(api_reference(twin))
    cfg = json.dumps(twin.runtime_config(task.platform), indent=1) + "\n"
    (dst / "environment/sim/task/robodiy.json").write_text(cfg); (dst / "tests/robodiy.json").write_text(cfg)
    (dst / "DERIVED").write_text(f"Derived from {task.slug} by `robodiy sync`: do not edit; edit {task.slug} and sync.\n")
    return dst


def sync_task(task, quiet=False):
    """Regenerate the derived files of a standard task and its privileged twin. Returns the list of files written."""
    if task.is_twin:
        raise SystemExit(f"{task.slug} is derived: sync {task.base}-standard instead")
    d = task.dir
    written = []
    write = _writer(d, written)
    # 1. platform-owned files: identical to the template, with the platform version in the image tags
    ver = platform_version()
    for rel in PLATFORM_FILES:
        txt = template_file(task, rel).read_text().replace(":0.1.0", f":{ver}")
        write(rel, txt, 0o755 if rel.endswith(".sh") else None)
    # 2. the runtime config (robot service and verifier) and the seed of the public episode (for both)
    cfg = json.dumps(task.runtime_config(ver), indent=1) + "\n"
    write("environment/sim/task/robodiy.json", cfg)
    write("tests/robodiy.json", cfg)
    ep = json.dumps({"seed": int(task.meta["public_seed"])}) + "\n"
    write("environment/sim/task/episode.json", ep)
    write("tests/episode.json", ep)
    # 3. the instruction's platform sections, then the agent's workspace: its copy of the instruction and the API
    if (d / "instruction.md").is_file():
        write("instruction.md", platform_sections(task, (d / "instruction.md").read_text()))
        write("environment/workspace/instruction.md", (d / "instruction.md").read_text())
    write("environment/workspace/api_reference.md", api_reference(task, ver))
    (d / "environment/workspace/designs").mkdir(parents=True, exist_ok=True)
    if not (d / "environment/workspace/designs/.gitkeep").exists():
        write("environment/workspace/designs/.gitkeep", "")
    for stale in ("tests/task", "environment/workspace/api_reference.py", "environment/workspace/program.py",
                  "environment/workspace/inventory.json", "tests/seeds.json", "media/MANIFEST.sha256", "DIGEST"):
        p = d / stale
        if p.is_dir():
            shutil.rmtree(p); written.append(stale)
        elif p.exists():
            p.unlink(); written.append(stale)
    # 4. the privileged twin
    derive_twin(task)
    written.append(f"../{task.base}-privileged/")
    if not quiet:
        print(f"synced {task.slug}: " + (", ".join(written) if written else "nothing changed"))
    return written
