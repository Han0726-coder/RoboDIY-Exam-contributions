"""Print a submission's designs before its episodes, outside the episode process.

A design's design.py is the agent's own code. The printer runs it (to build the mesh) as a separate user,
`robodiy-print`, in an empty folder of its own, and every process that user leaves behind is killed afterwards, so a
design cannot touch the episode records the verifier reads later. Prints are cached by content (the printer is
deterministic), so the grader prints each design once per machine (its cache is on the verifier's cache volume),
not once per seed or per grading, and a repeated dry run in one trial reuses its prints.

  print_designs(designs_dir, out_dir, cache_dir)  -> {name: report}   out_dir/<name>/ = report.json, tool.usda, ...
The episode then mounts the printed tools from out_dir (robodiy_sim.episode --printed out_dir).
"""
import hashlib, json, os, shutil, subprocess, tempfile
from pathlib import Path

PRINTER_PY = os.environ.get("ROBODIY_PRINTER_PY") or "/opt/robodiy/printer-venv/bin/python"
PRINTER = os.environ.get("ROBODIY_PRINTER") or "/opt/robodiy/printer/printer.py"
DESIGN_USER = "robodiy-print"
PRINT_TIMEOUT_S = int(os.environ.get("ROBODIY_PRINT_TIMEOUT_S", "1500"))
SKIP = ("printer_report", "__pycache__")


def printer_fingerprint():
    """The printer script, the platform version and the printer venv's packages (dist-info names carry versions)."""
    h = hashlib.sha256(Path(PRINTER).read_bytes())
    ver = Path("/opt/robodiy/VERSION")
    h.update(ver.read_bytes() if ver.is_file() else b"")
    venv = Path(PRINTER_PY).parent.parent
    h.update("\n".join(sorted(p.name for p in venv.glob("lib/python*/site-packages/*.dist-info"))).encode())
    return h


def design_key(dd):
    """Content hash of one design folder and of the printer itself."""
    h = printer_fingerprint()
    for f in sorted(p for p in Path(dd).rglob("*") if p.is_file() and not any(s in p.parts for s in SKIP)):
        h.update(str(f.relative_to(dd)).encode()); h.update(b"\0"); h.update(f.read_bytes())
    return h.hexdigest()


def kill_user(user):
    subprocess.run(["pkill", "-KILL", "-u", user], capture_output=True)


def print_one(dd, out, cache_dir=None, log=None):
    dd, out = Path(dd), Path(out)
    key = design_key(dd)
    cached = Path(cache_dir) / key if cache_dir else None
    if cached and (cached / "report.json").is_file():
        shutil.copytree(cached, out, dirs_exist_ok=True)
        return json.loads((out / "report.json").read_text())
    with tempfile.TemporaryDirectory(prefix="robodiy_print_") as tmp:
        src = Path(tmp) / "design"
        shutil.copytree(dd, src, symlinks=False, ignore=shutil.ignore_patterns(*SKIP))
        os.system(f"chmod -R a+rX {tmp}")
        env = dict(os.environ, ROBODIY_DESIGN_USER=DESIGN_USER)
        try:
            p = subprocess.run([PRINTER_PY, PRINTER, "check", str(src), "--out", str(Path(tmp) / "out")],
                               capture_output=True, text=True, timeout=PRINT_TIMEOUT_S, env=env)
            note = (p.stdout + p.stderr)[-2000:]
            if "No module named 'networkx'" in note: note = "the mesh is not closed (watertight_manifold): it has open edges, or bodies that only touch. Let them overlap and join them into one"
        except subprocess.TimeoutExpired:
            note = f"the printer took longer than {PRINT_TIMEOUT_S} s"
        finally:
            kill_user(DESIGN_USER)
        if log:
            with open(log, "a") as lf:
                lf.write(f"--- print {dd.name}\n{note}\n")
        printed = (Path(tmp) / "out" / "report.json").is_file()      # the printer finished (a crash is not cached)
        if printed:
            shutil.copytree(Path(tmp) / "out", out, dirs_exist_ok=True)
        else:
            out.mkdir(parents=True, exist_ok=True)
            (out / "report.json").write_text(json.dumps({"ok": False, "error": "printer failed: " + note[-500:]}, indent=1))
    rep = json.loads((out / "report.json").read_text())
    if cached and printed and not (cached / "report.json").is_file():
        cached.parent.mkdir(parents=True, exist_ok=True)
        tmpc = Path(tempfile.mkdtemp(prefix=cached.name + ".", dir=cached.parent))   # unique: graders may run side by side
        shutil.copytree(out, tmpc, dirs_exist_ok=True)
        try:
            tmpc.rename(cached)
        except OSError:                              # another grader cached the same design first
            shutil.rmtree(tmpc, ignore_errors=True)
    return rep


def print_designs(designs_dir, out_dir, cache_dir=None, log=None):
    """Print every designs/<name>/ that has a design.json. Returns {name: report}."""
    res = {}
    out_dir = Path(out_dir); out_dir.mkdir(parents=True, exist_ok=True)
    if cache_dir:
        Path(cache_dir).mkdir(parents=True, exist_ok=True)
    if designs_dir and Path(designs_dir).is_dir():
        for dd in sorted(Path(designs_dir).iterdir()):
            if dd.is_dir() and (dd / "design.json").is_file():
                res[dd.name] = print_one(dd, out_dir / dd.name, cache_dir, log)
    os.system(f"chmod -R a+rX {out_dir}")
    return res
