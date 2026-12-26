"""`robodiy lint`: the checks a task must pass before any simulator runs. Each problem names the file and the fix.
Maintainers run it on every pull request; `robodiy check` runs it first."""
import hashlib
import importlib.util
import json
import re
from pathlib import Path

from .apiref import api_reference
from .sync import PLATFORM_SECTIONS, derive_twin, instruction_numbers
from .task import MODES, NAME_HELP, NAME_RULE, PLATFORM, PLATFORM_FILES, PRIVATE_FILES, REQUIRED_META, SETTINGS, TEMPLATE, platform_version, SIMULATORS, template_file

PLACEHOLDER = re.compile(r"<[A-Za-z][^<>]{0,600}>")
HTML_TAGS = {"a", "b", "i", "u", "s", "br", "em", "strong", "sub", "sup", "code", "kbd", "img", "span", "div", "p", "small",
             "details", "summary", "table", "tr", "td", "th"}
SCENE_PLACEHOLDERS = {"TASK_ID": '"<task_folder_name>"', "TITLE": '"<Title shown in videos>"', "GOAL": '"<The goal sentence',
                      "LEVEL": '"<easy | medium | hard>"'}


def placeholders(text):
    """Template placeholders (<Title>, <...>) left in a markdown or toml file. Code (fenced blocks and `spans`) and
    ordinary HTML tags (<i>, <br>, <sub>) are not placeholders."""
    text = re.sub(r"```.*?```", "", text, flags=re.S)
    text = re.sub(r"`[^`\n]*`", "", text)
    return [x for x in PLACEHOLDER.findall(text)
            if not x.startswith(("<name>", "<id>")) and re.split(r"[\s/>]", x[1:], 1)[0].lower() not in HTML_TAGS]
REQUIRED_FILES = ["task.toml", "instruction.md", "card.md", "README.md", "environment/sim/task/scene.py",
                  "tests/verify.py", "tests/episode.json",
                  "environment/sim/task/episode.json", "environment/workspace/api_reference.md"]
# never in the public task folder: the task's private part (private/<name>/; `robodiy pack` sends it to the maintainers)
PRIVATE_ONLY = ["solution", "controls", "gate/trials", "REFERENCE.md"]


def sections(md):
    """{heading line: body} for the level-2 sections of a markdown file."""
    out, cur = {}, None
    for line in md.splitlines():
        if line.startswith("## "):
            cur = line.strip(); out[cur] = []
        elif cur:
            out[cur].append(line)
    return {k: "\n".join(v).strip() for k, v in out.items()}


def tree_hash(root):
    h = hashlib.sha256()
    for p in sorted(x for x in root.rglob("*") if x.is_file() and "__pycache__" not in x.parts):
        h.update(str(p.relative_to(root)).encode()); h.update(p.read_bytes())
    return h.hexdigest()


def lint(task):
    d, m, problems = task.dir, task.meta, []
    add = problems.append
    for rel in REQUIRED_FILES:
        if not (d / rel).is_file():
            add(f"{rel}: missing")
    for rel in PRIVATE_ONLY:
        if (d / rel).exists():
            add(f"{rel}: private, never in the task folder: move it to {task.private_dir}/{rel} (git-ignored; "
                f"`robodiy pack` sends it to the maintainers)")
    if task.private_dir.is_dir():                    # the contributor's (or the maintainers') copy of the private part
        for rel in PRIVATE_FILES:
            if not (task.private_dir / rel).is_file():
                add(f"{task.private_dir}/{rel}: missing (the task's private part)")

    # task.toml
    t = task.toml
    if t.get("schema_version") != "1.4":
        add('task.toml: schema_version must be "1.4"')
    if t.get("artifacts") != ["/app/output/", {"source": "/data/record/", "service": "sim"}]:
        add('task.toml: artifacts must be the template\'s ("/app/output/" and the robot service\'s record)')
    tc = (TEMPLATE / "task.toml").read_text()
    import tomllib
    want_collect = tomllib.loads(tc)["verifier"]["collect"]
    if t.get("verifier", {}).get("collect") != want_collect:
        add("task.toml: [[verifier.collect]] must be the template's two hooks (stop the agent, finalize the episode)")
    if task.name != f"robodiy-exam/{d.name}":
        add(f'task.toml: [task] name must be "robodiy-exam/{d.name}" (the folder name)')
    for k, typ in REQUIRED_META.items():
        if k not in m:
            add(f"task.toml: [metadata] {k} is missing")
        elif not isinstance(m[k], typ) or isinstance(m[k], bool) and typ is int:
            add(f"task.toml: [metadata] {k} has the wrong type ({type(m[k]).__name__})")
    if m.get("setting") not in SETTINGS:
        add(f"task.toml: [metadata] setting must be one of {', '.join(SETTINGS)}")
    elif m.get("setting") == "other" and not str(m.get("setting_other", "")).strip():
        add('task.toml: [metadata] setting = "other" needs setting_other, naming the setting (a greenhouse, a ship\'s galley)')
    if not NAME_RULE.match(task.base):
        add(f"folder name {d.name}: {NAME_HELP} (then -standard)")
    if m.get("mode") not in MODES or not d.name.endswith(f"-{m.get('mode')}"):
        add("task.toml: [metadata] mode must be standard (privileged is the derived twin), and the folder name must end "
            "with -standard")
    v = t.get("verifier", {})
    if v.get("environment_mode") != "separate" or v.get("network_mode") != "no-network":
        add('task.toml: [verifier] needs environment_mode = "separate" and network_mode = "no-network"')
    if not t.get("agent", {}).get("timeout_sec"):
        add("task.toml: [agent] timeout_sec (the agent's time budget) is missing")
    for rel in ("task.toml", "instruction.md", "README.md", "card.md"):
        p = d / rel
        if p.is_file():
            hits = placeholders(p.read_text())
            if hits:
                add(f"{rel}: template placeholders left: {', '.join(sorted(set(hits))[:4])}")
    sp = d / "environment/sim/task/scene.py"
    if sp.is_file():
        left = [k for k, x in SCENE_PLACEHOLDERS.items() if x in sp.read_text()]
        if left:
            add(f"environment/sim/task/scene.py: template placeholders left in {', '.join(left)}")
        if ("BIMANUAL" in sp.read_text()) != (int(m.get("arms", 1)) == 2):
            add("task.toml: [metadata] arms = 2 goes with a two-arm scene (BIMANUAL in scene.py), and only with one")

    # platform files and derived files
    ver = task.platform                  # this version, or the earlier compatible one the task was synced for
    if str(m.get("simulator")) not in SIMULATORS:
        add(f"task.toml: [metadata] simulator must be one of {', '.join(SIMULATORS)}")
    if task.is_omnigibson and sp.is_file() and "def OG_SCENE" not in sp.read_text():
        add("environment/sim/task/scene.py: an OmniGibson task defines OG_SCENE(spec) (its BEHAVIOR-1K house)")
    for rel in PLATFORM_FILES:
        want = template_file(task, rel).read_text().replace(":0.1.0", f":{ver}")
        if not (d / rel).is_file() or (d / rel).read_text() != want:
            add(f"{rel}: differs from the platform's (run `robodiy sync`; do not edit platform files)")
    cfg = task.runtime_config(ver)
    for rel in ("environment/sim/task/robodiy.json", "tests/robodiy.json"):
        if not (d / rel).is_file() or json.loads((d / rel).read_text()) != cfg:
            add(f"{rel}: out of date (run `robodiy sync`)")
    for rel in ("environment/sim/task/episode.json", "tests/episode.json"):
        ep = d / rel
        if ep.is_file() and json.loads(ep.read_text()).get("seed") != m.get("public_seed"):
            add(f"{rel}: its seed must be [metadata] public_seed (run `robodiy sync`)")
    ws = d / "environment/workspace"
    if (d / "instruction.md").is_file() and (not (ws / "instruction.md").is_file()
                                            or (ws / "instruction.md").read_text() != (d / "instruction.md").read_text()):
        add("environment/workspace/instruction.md: out of date (run `robodiy sync`)")
    if not (ws / "api_reference.md").is_file() or (ws / "api_reference.md").read_text() != api_reference(task):
        add("environment/workspace/api_reference.md: out of date (run `robodiy sync`)")

    # instruction: the platform's sections, word for word, with this task's numbers
    if (d / "instruction.md").is_file():
        mine = sections((d / "instruction.md").read_text())
        ref = sections(instruction_numbers(task, (TEMPLATE / "instruction.md").read_text()))
        for h in PLATFORM_SECTIONS:
            if mine.get(h) != ref[h]:
                add(f"instruction.md: section '{h}' must be the platform's text (run `robodiy sync`)")
        if "## The task" not in mine or len(mine.get("## The task", "")) < 200:
            add("instruction.md: '## The task' is missing or too short")

    # what the agent can see: nothing from solution/, controls/ or tests/
    for p in ws.rglob("*"):
        if p.is_file() and p.name != ".gitkeep" and (p.name in ("verify.py", "episode.json", "solve.sh", "program.py")
                                                     or "designs" in p.relative_to(ws).parts):
            add(f"environment/workspace/{p.relative_to(ws)}: must not be in the agent's workspace")
    for p in task.scene_dir.rglob("*"):
        if p.is_file() and (p.name == "verify.py" or p.name == "design.json"):
            add(f"environment/sim/task/{p.relative_to(task.scene_dir)}: tests and designs do not belong in the scene folder")

    # the privileged twin: exactly what `robodiy sync` derives
    twin = task.twin_dir("privileged")
    if not twin.is_dir():
        add(f"../{twin.name}: missing (run `robodiy sync`)")
    else:
        import tempfile
        with tempfile.TemporaryDirectory() as tmp:
            ref = derive_twin(task, Path(tmp) / twin.name)
            if tree_hash(ref) != tree_hash(twin):
                add(f"../{twin.name}: not what `robodiy sync` derives from {d.name} (run `robodiy sync`; do not edit the twin)")
    return problems
