"""Scene module of a RoboDIY Exam task: everything the simulator needs to know about this task, and nothing about how to
solve it. The platform imports this file in the robot service (the `sim` sidecar), which builds the scene of the
episode's seed (the public seed, or the maintainers' hidden one) and runs the live episode.
docs/scene-api.md describes every name below; the platform's robodiy_sim library does the rest (robot, tool station,
printer mounting, physics stepping, recording).

Rules: the scene is a pure function of the seed (make_spec), so the same seed always builds the same scene; gravity
stays on for every workpiece; no welds, pose writes or hidden attachments; every mechanism that is not plain contact
physics is declared (DECLARED_JOINTS, card.md).
"""
import numpy as np

from robodiy_sim import author as S          # USD authoring helpers, the tool station, materials (S.TEX, S.SKIES, ...)

TASK_ID = "<task_folder_name>"
TITLE = "<Title shown in videos>"
GOAL = "<The goal sentence, as in instruction.md.>"
LEVEL = "<easy | medium | hard>"
TOOL_NAMES = {"T00": "stock fingers"}
ROOT = S.ROOT                                 # every task prim lives under /World/Cell

# robot start pose (7 arm joints + 2 finger joints) and cameras
Q0 = [0.0, -0.45, 0.0, -2.25, 0.0, 1.85, 0.785, 0.03, 0.03]
MAIN_CAM = ((1.30, -1.05, 1.62), (0.33, 0.0, 0.98), 25.0)      # (eye, target, focal length mm) of the video's wide camera
PIP_OFF = (0.17, -0.19, 0.13)                                   # close-up camera offset from what it follows
PIP_FOCAL = 40.0

# the workpieces the recorder tracks (name -> prim path), and which of them a vacuum cup may seal on
PARTS = {"part": ROOT + "/Part"}
SEALABLE = {"part": True}
DECLARED_JOINTS = []                          # articulated fixtures (hinges, threads, springs): prim paths


def make_spec(seed, variant=None):
    """The scene instance of a seed, as plain JSON-able data. Everything that varies between seeds comes from
    np.random.default_rng(seed); nothing else may vary. Put the seed in it ("seed"): the verifier checks it."""
    rng = np.random.default_rng(seed)
    return {"seed": int(seed), "robot_base": [0.0, 0.0, 0.872],
            "clear_top_z": 1.10,                  # a height above every fixture and workpiece (m, world): the arm changes its posture only up there
            "station": {"center_xy": [-0.02, -0.60], "top_z": 1.18, "opening": [0.25, 0.15], "depth": 0.27},      # as S.add_station builds it
            # "hidden": [...] names the entries an agent cannot observe; they must still be in the spec
            }


def workspace(spec):
    """TCP bounds (metres) the API enforces; copy them into [metadata] workspace_bounds."""
    return {"x": [-0.35, 0.95], "y": [-0.80, 0.85], "z": [0.86, 1.56]}


def build_scene(A, spec, backdrop=True):
    """Author the cell: floor, bench, the tool station (S.add_station), fixtures and workpieces. With backdrop=True
    also the visual-only room (walls, props); it must have no collision. Returns a dict of handles for the record."""
    raise NotImplementedError


def add_lights(A, spec):
    """Lights of the cell (S.add_rect_lights); an HDRI dome is optional."""
    raise NotImplementedError


def privileged_observation(env):
    """What observe() adds in the privileged mode: the exact poses and sizes of the parts and the fixture geometry.
    Never a hidden property (it is what the agent must find out in either mode)."""
    raise NotImplementedError


def CAMERAS(spec):
    """The fixed cameras the agent can look through, {name: (eye, target, focal_mm)} (640 x 480, RGB + depth); a camera
    on the hand ("wrist") is always there. Place them as a real cell would have them: they show the work area."""
    return {"overview": MAIN_CAM}


def name_of(prim_path):
    """The name a static collider gets in the contact log ("bench", "fixture", ...), or None. Parts (PARTS), the robot
    and the tools are named by the platform."""
    if "/Bench/" in prim_path:
        return "bench"
    return None


def extra_state(env):
    """Task numbers recorded in every row of trace.jsonl for verify.py (for example a measured force), or {}."""
    return {}


def public_inventory(open_set=True):
    """inventory.json: the tools at the station and their public metadata (open set: the stock fingers T00 only)."""
    return [{"id": "T00", "name": "stock fingers", "kind": "parallel_jaw", "notes": "Franka Hand, 0-80 mm opening"}]
