# Set the DIP switches

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set the stepper driver's six DIP switches to the setting on its label: switches 1 to 6 ON, OFF, ON, ON, OFF, ON.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A stepper motor driver (118 × 76 × 34 mm, about 1.2 kg, an aluminium body, green terminal blocks at one end) lies
  loose on the bench. On its top face, a label shows the setting.
- Next to the label is a red bank of six slide switches, numbered 1 to 6 along the driver's long side, 6 mm apart. Each
  switch is a white knob (2.4 mm across, 1.6 mm thick, 2.5 mm tall) in a window 3.0 mm across and 10.4 mm long in the
  top face. A knob slides 4 mm along its window, across the driver's long side, between its OFF end and its ON end
  (toward the ON mark, the one long white bar on the edge of the red bank; the six short marks on the opposite edge
  stand for the numbers); beyond the knob, the window has 2.4 mm of free space at either end. How deep the knobs' tops
  are below the top face is not reported (2 to 3 mm).
- Each switch has a detent: a knob pushes back as it is pushed toward the middle of its travel (with at most a few
  newtons there; how hard is not reported), and past the middle it snaps over to the other end. Pushed with more than
  20 N, a knob breaks.
- At the start, at least three switches are not at the label's setting.
- A tool station (a black box with brush seals on a grey pedestal) stands next to the bench. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Switches set:** at the end all six switches are at the label's setting, each knob within 0.8 mm of that end of its
  travel.
- **Switches not broken:** the robot and its tools never pushed on a knob, from any side, with more than 20 N (the push
  on it, averaged over 1/30 s, as the median over any 0.1 s).
- **Driver in place:** at the end its centre is within 10 mm of where it lay at the start, and it is tilted less than 3°.
- **Released and still:** for at least the last 1 s of the episode the switches stay set, nothing of the robot or its
  tool touches the driver or a knob (a touch counts from 0.5 N), no vacuum holds them, and the driver is still (speed
  below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the driver never touches the floor.

What differs from scene to scene: where the driver lies and how it is turned (a few degrees), which switches are ON at
the start, how deep the knobs sit and how hard they snap over (the last two are not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis, at most 75°. A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- A guarded move that starts while the tool presses on the driver also counts the driver's push on the bench (its
  weight, 12 N, plus the press) and stops at once if its limit is lower: lift the tool off first.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit.

## How you control the robot

The robot is a service of this episode. In your shell, `./robot <command>` sends one request and prints the reply
(`./robot --help`); in Python, `robot_client.connect()` returns an object with the same methods (`api_reference.md`),
and `python3 run_program.py my_program.py` runs a program `run(api)` that uses them. The simulation advances only while
a request runs: between requests the world stands still, however long you think.

- Sensing: `./robot observe` returns the joint angles, the tool's working point (TCP), the jaw opening, the mounted
  tool and the wrist force/torque. `./robot look` saves images, depth images, intrinsics and poses of the cameras
  (the fixed cameras of the cell and `wrist`, on the hand; `./robot spec` lists them). In this episode `./robot observe` also reports the exact poses and sizes of the objects and fixtures (`objects`, `fixtures`).
- Acting: `./robot move_hand X Y Z` moves the TCP in a straight line (`--stop N`: a guarded move that stops when the
  tool touches something with more than N newtons); `move_joints`, `set_jaws`, `set_vacuum`, `wait`.
- Tools: `./robot request_tool T00` mounts the stock fingers; `./robot request_tool D:<name>` uploads
  `designs/<name>/`, has the station print it (the first time) and mounts it. A print can take 15 minutes of wall
  time: give the command a long timeout. If a command is cut off, its request still completes, and the next request
  waits for it.
  `./print_check.sh designs/<name>` checks a design with the same printer first, for free. `printer.md` says how to
  design a tool.
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up, or at the first request
  after its simulated time is used up (`time_s` in `./robot observe`). The robot then holds still for 2 s, and the state
  it ends in is judged.

## Rules

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
