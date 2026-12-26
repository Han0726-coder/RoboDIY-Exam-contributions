# Picture onto the nail

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Hang the framed picture on the nail in the wall by its hanging wire.

The robot stands on a riser plate on a wooden desk in a home office (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- The desk stands at the wall, its back edge 20 mm from it; the wall's face is the plane x = 0.68.
- A framed picture (300 mm wide, 220 mm tall, 18 mm thick, 0.3 kg) leans back 15° on a wooden stand on the desk, its
  glass front toward the robot. The glass front is flat across the whole frame. Across its back, 45 mm below its top
  edge, runs a taut hanging wire, 2.5 mm thick, its axis 5 mm off the back, 170 mm long.
- A nail sticks out of the wall 14 mm, rising 10°, with a head 6 mm wide and 1.2 mm thick. It is between 300 and 360 mm
  above the desk; how high is not reported, and where it is along the wall is reported only in the privileged mode.
  Hung, the wire rests on the nail between its head and the wall.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the desk. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **On the nail:** at the end the frame hangs on the nail: it touches the nail and neither the desk nor its stand, its
  centre is at least 200 mm above the desk, its wire's middle is within 40 mm of the nail along the wall and 0 to 10 mm
  higher than the point where the nail leaves the wall, and its width is level within 5° (hung 10 mm or more off the
  wire's middle, it tilts further than that).
- **Released and still:** for at least the last 1 s of the episode it stays so, nothing of the robot or its tool touches
  it (and no suction holds it), and it moves less than 2 mm.

A touch counts from 0.5 N. None of these conditions holds at the start.

What differs from scene to scene: where the stand and the nail are, and how high the nail is. The nail's height is not
reported in either mode: find it with the cameras or by touch.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the desk
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts
  the tool axis about the jaw axis, at most 75°. A flange tool is fixed to the hand: it turns with the wrist. A suction
  cup (`vacuum_cup` in a design) holds a part only after a seal check on a flat surface; `set_vacuum` turns it on and off.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit.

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
