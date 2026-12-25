# Robot API (robodiy-exam/release-five-pipe-couplings-standard)

`robot = robot_client.connect()` in Python, or `./robot <command>` in the shell (same names and arguments).
Every request returns a dict with `ok`. Units: metres, seconds, degrees; world frame z up; quaternions w, x, y, z.

Workspace of the TCP: x [-0.4, 0.95], y [-1.1, 1.1], z [0.795, 1.55] (moves outside are refused). Speed at most 0.25 m/s.

This episode's mode: **standard**. Object poses and sizes are not reported: use the cameras, the depth images and touch.

## `observe()`

Robot and tool state: time_s (the episode clock), tool, prints_used/prints_max, tcp_xyz, hand_flange_xyz,
hand_quat_wxyz, joints_rad, jaw_opening_m, vacuum_on, vacuum_holding, and wrist_wrench: the force that what the
hand, the fingers and the tool touch exerts on them (N, world frame; pressing down on something reads +z), and its
torque about the wrist flange (N m), averaged over the last 1/30 s, with sensor noise (about 0.3 N, 0.03 N m), not
counting the tool's own weight. In the privileged mode it also reports the exact poses and sizes of the objects
and fixtures (objects, fixtures).

## `look(cameras=None, depth=True, save_dir=None)`

Camera images. With save_dir, writes <camera>.png, <camera>_depth.npy (float32 metres; 0 = no reading) and
<camera>.json (K, T_world_cam) there and returns their paths; without it returns the raw reply.

## `inspect_tools()`

Tool library (IDs + public metadata), current tool, per-tool TCP offset; in the open-set task also your
submitted designs ("D:<name>") with the printer's verdict and properties.

## `request_tool(tool_id)`

Drive to the black-box station, insert the hand, dwell, withdraw with tool `tool_id` mounted.
tool_id: a tool ID from inspect_tools() (open-set tasks: only "T00"), or "D:<name>" for your design designs/<name>/ (printed
on its first request: +60 s on the episode clock, at most 3 prints per episode). Release any held part first
(open jaws / vacuum off). Takes about 15 s of simulated time plus any print time.

## `move_hand(x, y, z, yaw_deg=0.0, tilt_deg=0.0, speed=0.1, stop_on_contact_N=None)`

Straight-line move of the current tool's TCP to (x,y,z). yaw_deg rotates the hand about the
vertical (0: jaws close along world y; 90: along world x). tilt_deg tilts the tool axis away from
vertical (about the hand's jaw axis), |tilt| <= 75. speed in m/s, 0.01 to 0.25 (a lower value is raised
to 0.01). stop_on_contact_N: a guarded move that stops as soon as the tool touches anything with more than
this force; while the tool holds a part (gripped or on the vacuum cup), it is that part's contact with
everything else that counts. A guarded move also stops when the arm cannot follow (something blocks it).
Returns reached / error_mm, or stopped_on_contact with stopped_by ("force" or "tracking_lag"),
contact_force_N (the force that stopped it) and remaining_mm. The arm is position-controlled and
compliant: a step of a fraction of a millimetre into a stiff contact pushes only a few newtons, and a
sideways load moves the hand by a millimetre or more.

## `move_joints(q, duration=2.0)`

Joint-space move of the 7 arm joints (rad), linear interpolation over `duration` (>= max|dq|/1.0 s).

## `set_jaws(opening_m)`

Finger tools only: command the jaw opening (distance between the gripping faces, m). The drive
force is capped at the tool's grip-force limit, so closing on a part squeezes it at that limit.

## `set_vacuum(on)`

Suction tool only: vacuum on/off. A part is held only if the measured seal check passes.

## `wait(seconds)`

Let the simulation run for `seconds` (at most 10 s per call), holding the last commanded targets.

## `use_arm(arm)`

Select which arm the following requests drive: "right" (the default) or "left". The other arm keeps holding its
last pose and grip. observe() reports the active arm in its usual fields ("arm" names it) and both arms under
"arms"; request_tool mounts a tool on the active arm, at that arm's tool station (a design used on both arms is
printed twice: both copies count toward the print limit); the wrist force/torque is the active arm's.

## `caption(text, focus_xyz=None, closeup=True)`

Set the one-line caption of this episode's video, naming the current step in a few words ("Press head: press
the outer ring until the bearing seats"), and where the close-up camera looks. It has no effect on the robot or
the scene; reference solutions use it to label their steps.

## `finish()`

End the episode. The runner then holds the robot still for 2 s and grades the final state.
