"""api_reference.md for an agent's workspace: the robot's requests, with the signatures of the client in the agent's
kit (platform/kit/robot_client.py) and the docstrings of what each request does (platform/sim/robodiy_sim/api.py),
generated from the code so it can never drift from the real service."""
import ast

from .apidocs_old import BEFORE_050, HEAD_BEFORE_050
from .task import PLATFORM

ORDER = ["observe", "look", "inspect_tools", "request_tool", "move_hand", "move_joints", "set_jaws", "set_vacuum",
         "wait", "use_arm", "caption", "finish"]


def _methods(path, cls):
    tree = ast.parse(path.read_text())
    node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == cls)
    return {f.name: f for f in node.body if isinstance(f, ast.FunctionDef) and not f.name.startswith("_")}, tree


def api_reference(task, ver=None):
    """ver: the platform version the task is synced for (default: the one in its robodiy.json)."""
    old = tuple(int(x) for x in (ver or task.platform).split(".")) < (0, 5, 0)
    client, ctree = _methods(PLATFORM / "kit/robot_client.py", "Robot")
    server, stree = _methods(PLATFORM / "sim/robodiy_sim/api.py", "RobotAPI")
    two = int(task.meta.get("arms", 1)) == 2           # a two-arm task: use_arm (robodiy_sim/bimanual.py)
    if two:
        server["use_arm"] = _methods(PLATFORM / "sim/robodiy_sim/bimanual.py", "BimanualAPI")[0]["use_arm"]
    ws = task.meta.get("workspace_bounds")
    mode = task.meta.get("mode", "standard")
    out = [f"# Robot API ({task.name})", ""] + (HEAD_BEFORE_050 if old else [
           "`robot = robot_client.connect()` in Python, or `./robot <command>` in the shell (`./robot --help` shows the names of the options there).",
           "Every request returns a dict with `ok`; for `move_hand` it is the same as `reached`, so a guarded move that stops on contact has `ok` false",
           "(and `./robot` then exits with 1). Units: metres, seconds, degrees; world frame z up; quaternions w, x, y, z.", ""])
    if ws:
        out += [f"Workspace of the TCP: x {ws['x']}, y {ws['y']}, z {ws['z']} (moves outside are refused). Speed at most 0.25 m/s.", ""]
    out += [f"This episode's mode: **{mode}**. " + ("`observe()` also reports the exact poses and sizes of the objects and fixtures."
            if mode == "privileged" else "Object poses and sizes are not reported: use the cameras, the depth images and touch."), ""]
    for name in ORDER:
        f = client.get(name)
        if f is None or (name == "use_arm" and not two):
            continue
        doc = ast.get_docstring(server[name]) if name in server and ast.get_docstring(server[name]) else ast.get_docstring(f)
        if old and name in BEFORE_050:
            doc = BEFORE_050[name]
        if not old:
            doc = (doc or "").replace("at most 3 prints per episode", f"at most {int(task.meta.get('max_prints', 3))} prints per episode")
        args = ast.unparse(f.args).replace("self, ", "").replace("self", "")
        out += [f"## `{name}({args})`", "", (doc or "").strip(), ""]
    return "\n".join(out).rstrip() + "\n"
