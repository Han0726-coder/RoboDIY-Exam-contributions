#!/bin/bash
# Platform file. Harbor's `oracle` agent runs this in place of a model: the reference program drives the robot of the
# episode through the same robot service an agent uses (in the privileged twin, so it can read exact poses).
set -e
cd /app/output
python3 /app/output/run_program.py /solution/program.py --designs /solution/designs --finish
