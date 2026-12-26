# The 3D printer

`printer.py` turns a design folder into a printed tool. It checks the design (manufacturable, mountable), then writes
`tool.usda` (the visual mesh, a CoACD convex decomposition for collision, the material's friction, mass and inertia
from volume × density), `report.json` (every check, the properties, sha256 of inputs and outputs) and `render.png`. It
never repairs a design: one that fails a check is rejected with its reasons.

```bash
python printer.py check <design_dir> --out <out_dir>         # exit 0 = printable
python printer.py template finger_pair|flange_tool <dir>     # an example design
```

The same printer, in the same pinned venv (`requirements.txt`, Python 3.12), runs in the agent's container
(`./print_check.sh`) and in the simulator image (the robot service of the episode), so a design the agent checked
prints identically in the episode. In the simulator image the design's `build()` runs as the unprivileged
`robodiy-print` user (`ROBODIY_DESIGN_USER`), in an empty folder, with a 3-minute limit; the service prints each
design once and caches the result by content (`platform/runtime/printing.py`).

The agent's guide to designs (the folder format, the mount frames, materials, checks and the episode costs) is
[`platform/kit/printer.md`](../kit/printer.md), copied into every task's workspace.

Collision: CoACD 1.0 with threshold 0.01 and at most 256 hulls (64 for a suction cup). Sockets and bores keep their shape;
where a hull bridges an inner corner, `report.json` says how far it reaches into the cavity and where (`collision`).
A complex design takes minutes to decompose; the printer is deterministic (`seed=0`).
