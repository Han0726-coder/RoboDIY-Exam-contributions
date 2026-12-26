# Robot API (robodiy-exam/release-four-module-latches-standard)

`robot = robot_client.connect()` in Python, or `./robot <command>` in the shell (`./robot --help` shows the names of the options there).
Every request returns a dict with `ok`; for `move_hand` it is the same as `reached`, so a guarded move that stops on contact has `ok` false
(and `./robot` then exits with 1). Units: metres, seconds, degrees; world frame z up; quaternions w, x, y, z.

Workspace of the TCP: x [-0.4, 0.95], y [-1.1, 1.1], z [0.795, 1.55] (moves outside are refused). Speed at most 0.25 m/s.

This episode's mode: **standard**. Object poses and sizes are not reported: use the cameras, the depth images and touch.

## `observe()`

Robot and tool state: time_s (the episode clock), tool, prints_used/prints_max, tcp_xyz, hand_flange_xyz,
hand_quat_wxyz, joints_rad, jaw_opening_m, vacuum_on, vacuum_holding, and wrist_wrench: the force that what the
hand, the fingers and the tool touch exerts on them (N, world frame; pressing down on something reads +z), and its
torque about the wrist flange (N m), averaged over the last 1/30 s, with sensor noise (about 0.3 N, 0.03 N m), not
counting the tool's own weight. It measures how hard things press on the tool, not the friction along a contact: the
pull of a part held by friction alone and the weight of a part on the vacuum cup do not show. While a part is gripped it
can read a steady 10 N or more that comes from the grip itself: compare it with a reading just before. In the
privileged mode it also reports the exact poses and sizes of the objects and fixtures (objects, fixtures) and
recent_contacts: what the robot and its tool touch, with the contact force (N).

## `look(cameras=None, depth=True, save_dir=None)`

Camera images. With save_dir, writes <camera>.png, <camera>_depth.npy (float32 metres; 0 = no reading) and
<camera>.json (K, T_world_cam) there and returns their paths; without it returns the raw reply. T_world_cam (4 x 4)
takes a point from the camera's frame (x right, y down, z forward, metres) to the world. Depth is the distance to the
image plane, so pixel (u, v) with depth d is the point T_world_cam @ [(u - K[0][2]) d / K[0][0],
(v - K[1][2]) d / K[1][1], d, 1].

## `inspect_tools()`

Tool library (IDs + public metadata), current tool, per-tool TCP offset; in the open-set task also your
submitted designs ("D:<name>") with the printer's verdict and properties. In the shell: `./robot tools`.

## `request_tool(tool_id)`

Drive to the black-box station, insert the hand, dwell, withdraw with tool `tool_id` mounted. The hand first goes
straight up from where it is, without a guard: move it clear of anything above it before you call this (a strongly
tilted hand may have to turn upright on the way up). If the reply says that it cannot, the tool is unchanged: with the
tool's end above everything, move the hand nearer to the robot or to the station and ask again.
tool_id: a tool ID from inspect_tools() (open-set tasks: only "T00"), or "D:<name>" for your design designs/<name>/ (printed
on its first request: +60 s on the episode clock, at most 3 prints per episode). Release any held part first
(open jaws / vacuum off). Takes about 15 s of simulated time plus any print time. The hand comes out straight up and
ends above the station: go sideways at that height before you go down. It goes into the station
through an opening, always turned the same way, so a tool may reach only so far to each side of the hand's axis along
its own x and y: max_reach_mm in `./robot spec` (tool_station). `./print_check.sh` checks it (fits_station); a design
that is too wide is not printed and costs no print.

## `move_hand(x, y, z, yaw_deg=0.0, tilt_deg=0.0, speed=0.1, stop_on_contact_N=None)`

Straight-line move of the current tool's TCP to (x,y,z). yaw_deg rotates the hand about the
vertical (0: jaws close along world y; 90: along world x). tilt_deg tilts the tool axis away from
vertical (about the hand's jaw axis), |tilt| <= 75: a positive tilt leans the tool's tip toward the hand's x axis, world
(cos yaw, sin yaw, 0). speed in m/s, 0.01 to 0.25 (a lower value is raised
to 0.01); a turn takes at least 1 s per 45 deg and goes the shorter way round (turn by more than 180 deg in
two moves). Returns reached (the TCP is within 3 mm of
the goal) / error_mm, and angle_error_deg if the hand is turned more than 1 deg off (its tool jams, for example).

stop_on_contact_N (at least 1): a guarded move, which stops as soon as the tool pushes with more than this force. What
counts is each contact of the tool with something it does not hold (what it touches at the start counts as held), the
contacts of a part it holds with everything else (of the box of a lid that it holds: what is added since the start),
and, unless it carries a loose part, the push on the hand and tool as a whole, as the wrist sensor reads it (a load
swings, and the wrist feels that). It also stops when the arm cannot follow (something blocks it). It returns
stopped_on_contact with stopped_by ("force" or "tracking_lag"), contact_force_N (the force that stopped it: the peak of
a single step of 1/240 s, so it can be several times the push that lasts) and remaining_mm. The force is checked 30
times a second, so in a stiff contact it can go well over the limit before the arm stops: go slowly (0.01 m/s)
where a few newtons matter. Once stopped, the arm lets go of most of the push, so against a spring the tool comes
back by up to about a millimetre (tcp_xyz in the reply shows where it ends).

The arm is position-controlled. A move corrects its aim until the TCP is where you sent it, so a target inside
something stiff makes the tool push hard: 30 to 100 N for each millimetre too deep. A sideways load moves the
hand by a millimetre or more. If a move ends with reached false and no reason, something holds the hand, its
tool or the arm (recent_contacts shows contacts of the hand, fingers and tool, not those of the arm's links).
If the wrist's stop is in the way of a turn, the hand turns the other way round, as long as it and what it
holds touch nothing and the tool is slim or above the fixtures (note). If the arm has to change its
configuration (elbow, wrist), it does so where that is safe, above the tallest fixture (note: joint-space
re-plan). The hand then leaves its line, leans and turns, with what it holds, and the note says how far. With
an empty hand it also leaves an awkward posture that way. If neither helps, it stays where it
is and says why and what would help (reason); a goal out of its reach it approaches as far as it can. If the
straight way leads through the robot's own base, the hand goes round it (note), provided that the tool touches
nothing and is above the fixtures.

## `move_joints(q, duration=2.0)`

Joint-space move of the 7 arm joints (rad), linear interpolation over `duration` (s, at least max|dq|/1.0 s, at most 60). Only the joint
limits are checked: not the workspace, and it does not stop on contact. Returns reached (every joint within 0.02 rad)
and joints_rad.

## `set_jaws(opening_m)`

Finger tools only: command the jaw opening (distance between the gripping faces, m). The fingers act like springs: on
a part that is wider than the commanded opening each one pushes with about 3 N for every millimetre of difference, up
to the tool's grip-force limit; a finger that something stops alone pushes with about 6 N for every millimetre. For a
gentle grip command a little less than the part's width. Closing all the way pushes with 3 N for every millimetre of the
part's width, so a thin part is never gripped at the limit (70 N with the stock fingers, from about 23 mm on). The two
fingers move on their own: a part gripped at the limit can wander along the jaw axis, by up to a centimetre when
something pushes it, and springs back when the jaws open.

## `set_vacuum(on)`

Suction tool only: vacuum on/off. A part is held only if the measured seal check passes; the reply says whether the
cup sealed, and if not, why.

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
