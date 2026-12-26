# Open the pickle jar

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the jar of pickles and leave the lid on the counter.

The robot stands on a pedestal in a kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), in the aisle west of the L-shaped peninsula (counter top z 0.920), facing east (+x) over it.

- On the counter, next to the gas cooktop, a jar holder is fixed: a rubber-lined square nest (113.5 mm wide, its
  rim 55 mm above the counter) that stops the jar from spinning but does not hold it down. In it stands a glass jar of
  pickles: a rounded square 112 × 112 mm, its mouth 190 mm above its base; a free body.
- The jar is closed by a twist-off lid, 108 mm across with a 30 mm skirt carrying 24 vertical knurl ribs (2.5 mm wide,
  standing 1.5 mm proud, from 1 to 27 mm above its bottom edge). Turning the lid counter-clockwise (seen from above)
  opens it: the thread and the seal resist with a friction torque, and the lid lifts off only after it has turned far
  enough for its lugs to clear the neck's (the unlock angle).
- A grey tool-station cabinet with a black box on top (red rim stripes) stands north of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

The lid's thread is a declared mechanism: a hidden closure ring under the lid turns on a joint about the jar's axis
against a friction torque; the lid drives it through internal ribs. The lid is a free body, like the jar.

Success is judged on the episode:

- **Unscrewed:** when the lid came off the neck it had turned (relative to the jar) at least to the scene's unlock
  angle minus 3°, and at the end the closure ring has turned at least 75° (prying or tilting the lid off does not count).
- **Lid off the jar:** at the end the lid does not touch the jar and its rim is at least 50 mm from the jar's body
  (horizontally).
- **Lid on the counter:** at the end the lid lies upright (tilted less than 10°) on the counter: its bottom edge within
  6 mm of the counter's top, touching only the countertop.
- **Jar in place:** the jar stands upright (tilted less than 10°) and has moved less than 30 mm.
- **Released and still:** for at least the last 1 s of the episode the lid and the jar are still (speed below 1 cm/s)
  and nothing of the robot or its tool touches them.
- **Never dropped:** the lid never touches the floor, and never tips over (tilted more than 60°) while nothing of the
  robot or its tool touches it.

A touch counts from 0.5 N. The first three conditions do not hold at the start.

What differs from scene to scene: the jar's place on the counter (within 30 mm along x and y), the thread's friction
torque (4.6 to 5.4 N·m), the unlock angle (92 to 100°), whether the lid is greasy (brine) or clean, and the jar's mass.
Beyond the ranges given here, the last four are not reported in either mode. The sizes above hold in every scene.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (−3.05, −2.05, 0.86), on its
  pedestal, and the robot faces +x (east). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` they close along world (−sin ψ, cos ψ, 0), and a larger
  `yaw_deg` turns the hand counter-clockwise seen from above. Because the robot faces +x, `move_hand` accepts a yaw
  within 170° of 0 (any yaw except the 20° around ±180). `tilt_deg` tilts the tool axis about the jaw axis: at yaw ψ, a
  positive tilt leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in either direction
  (closing or opening).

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
