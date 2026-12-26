"""What the robot's requests did in tasks synced for a platform version before 0.5.0 (robodiy/apiref.py): the docstrings of
api.py at 0.4.1, where they have changed since. These tasks keep that behaviour (robodiy_sim/env.py, _v050)."""

HEAD_BEFORE_050 = [
    "`robot = robot_client.connect()` in Python, or `./robot <command>` in the shell (same names and arguments).",
    "Every request returns a dict with `ok`. Units: metres, seconds, degrees; world frame z up; quaternions w, x, y, z.", ""]

BEFORE_050 = {
    "look": """Camera images. With save_dir, writes <camera>.png, <camera>_depth.npy (float32 metres; 0 = no reading) and
<camera>.json (K, T_world_cam) there and returns their paths; without it returns the raw reply.""",
    "inspect_tools": """Tool library (IDs + public metadata), current tool, per-tool TCP offset; in the open-set task also your
submitted designs ("D:<name>") with the printer's verdict and properties.""",
    "move_joints": """Joint-space move of the 7 arm joints (rad), linear interpolation over `duration` (>= max|dq|/1.0 s).""",
    "observe": """Robot and tool state: time_s (the episode clock), tool, prints_used/prints_max, tcp_xyz, hand_flange_xyz,
hand_quat_wxyz, joints_rad, jaw_opening_m, vacuum_on, vacuum_holding, and wrist_wrench: the force that what the
hand, the fingers and the tool touch exerts on them (N, world frame; pressing down on something reads +z), and its
torque about the wrist flange (N m), averaged over the last 1/30 s, with sensor noise (about 0.3 N, 0.03 N m), not
counting the tool's own weight. In the privileged mode it also reports the exact poses and sizes of the objects
and fixtures (objects, fixtures).""",
    "request_tool": """Drive to the black-box station, insert the hand, dwell, withdraw with tool `tool_id` mounted.
tool_id: a tool ID from inspect_tools() (open-set tasks: only "T00"), or "D:<name>" for your design designs/<name>/ (printed
on its first request: +60 s on the episode clock, at most 3 prints per episode). Release any held part first
(open jaws / vacuum off). Takes about 15 s of simulated time plus any print time.""",
    "move_hand": """Straight-line move of the current tool's TCP to (x,y,z). yaw_deg rotates the hand about the
vertical (0: jaws close along world y; 90: along world x). tilt_deg tilts the tool axis away from
vertical (about the hand's jaw axis), |tilt| <= 75. speed in m/s, 0.01 to 0.25 (a lower value is raised
to 0.01). stop_on_contact_N: a guarded move that stops as soon as the tool touches anything with more than
this force; while the tool holds a part (gripped or on the vacuum cup), it is that part's contact with
everything else that counts. A guarded move also stops when the arm cannot follow (something blocks it).
Returns reached / error_mm, or stopped_on_contact with stopped_by ("force" or "tracking_lag"),
contact_force_N (the force that stopped it) and remaining_mm. The arm is position-controlled and
compliant: a step of a fraction of a millimetre into a stiff contact pushes only a few newtons, and a
sideways load moves the hand by a millimetre or more.""",
    "set_jaws": """Finger tools only: command the jaw opening (distance between the gripping faces, m). The drive
force is capped at the tool's grip-force limit, so closing on a part squeezes it at that limit.""",
    "set_vacuum": """Suction tool only: vacuum on/off. A part is held only if the measured seal check passes.""",
}
