#!/usr/bin/env python3
"""Run a program `run(api)` against the robot of this episode: api is robot_client's Robot, with the robot API's method
names (api_reference.md). Used by the reference solution and the controls (solution/solve.sh, the gate's program
agent); you may use it too, or drive the robot step by step with ./robot.

  python3 run_program.py program.py [--designs DIR] [--finish]

The episode goes on when the program returns or raises: you can run several programs one after the other, and end the
episode yourself (./robot finish, or robot.finish() in the program). --finish: end it when the program is over.
"""
import argparse, importlib.util, json, os, sys, traceback
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
ap = argparse.ArgumentParser()
ap.add_argument("program")
ap.add_argument("--designs", default=None, help="folder of designs/<name>/ for request_tool('D:<name>') (default /app/output/designs)")
ap.add_argument("--finish", action="store_true", help="end the episode when the program is over")
ap.add_argument("--no-finish", action="store_true", help=argparse.SUPPRESS)          # the default since 0.5.0
a = ap.parse_args()
if a.designs:
    os.environ["ROBODIY_DESIGNS"] = str(Path(a.designs).resolve())
import robot_client  # noqa: E402

robot = robot_client.connect()
spec = importlib.util.spec_from_file_location("program", a.program)
prog = importlib.util.module_from_spec(spec)
code = 0
try:
    spec.loader.exec_module(prog)
    if not hasattr(prog, "run"):
        print(f"{a.program} has no function run(api). The episode goes on."); sys.exit(1)
    prog.run(robot)
except Exception:
    traceback.print_exc(); code = 1
if a.finish and not a.no_finish:
    print(json.dumps(robot.finish()))
else:
    print("the program is over; the episode goes on (./robot finish ends it)")
sys.exit(code)
