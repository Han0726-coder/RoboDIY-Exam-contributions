# Slide under the stage clips

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Put the slide on the microscope's stage under its two clips, its sample under the objective.

The robot stands on a riser plate on a lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A glass microscope slide (75 x 25 x 1 mm, 20 g) lies flat in the recess of a grey tray on the bench in front of the
  robot, its top level with the tray's rim, its length along y: a frosted label covers the last 20 mm of one end, and a
  stained sample lies under a 22 mm cover glass in its middle. Which end bears the label differs from scene to scene.
- Beside it stands an upright microscope facing the robot (−x); it does not move. Its stage (140 x 140 mm, 10 mm
  thick) is 115 mm above the bench. The objective (26 mm across) hangs over the stage's middle, its tip 16 mm above
  the stage, under a nosepiece 80 mm across (65 to 85 mm above the stage); the head (150 mm along x, 70 mm wide, 85 to
  140 mm above the stage) and the arm stand above and behind it.
- Two spring clips stand on the stage behind the optical axis, 56 mm apart (28 mm on either side of it), their tips
  pointing toward the robot: each is 6 mm wide; its curled-up front begins 4 mm in front of the axis, 2.5 mm above the
  stage, and comes down to 0.5 mm above the stage at 4 mm behind the axis; from there its flat part runs to 30 mm
  behind the axis. A slide pushed in along +x slides under them, and they press it down onto the stage. How hard they
  press is not reported.
- Nothing may touch the objective.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm):
  it may reach 72 mm from the hand's axis to each side along its x, 122 mm along its y. A design can be a suction cup
  (see the printer's documentation): with the vacuum on it holds a part when its lip sits fully on a flat patch of it.
  Pressing the held part onto something can break the seal; `vacuum_holding` shows it only after the cup has moved about
  4 mm away from the part.

Success is judged on the episode:

- **Sample under the objective:** at the end the slide lies flat on the stage, its cover glass up (its underside within
  0.5 mm of the stage's top, tilted less than 2°; the clips' push tilts it by up to about 1°), its middle within 2 mm
  of the optical axis in x and in y.
- **Under both clips:** at the end both clips press on the slide (more than 0.2 N each).
- **Objective untouched:** nothing ever touches the objective (a touch counts from 0.5 N).
- **Released and still:** for at least the last 1 s of the episode all this holds, nothing of the robot or its tool
  touches the slide, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the slide never touches the bench or the floor. (A touch of the slide counts from 0.15 N, a
  little less than its weight of 0.2 N.)

At the start the slide is in its tray.

What differs from scene to scene: where the microscope and the tray stand, how the slide lies (which end has the
label, turned up to 5°), and how hard the clips press (hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis, at most 75°. A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 500 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
