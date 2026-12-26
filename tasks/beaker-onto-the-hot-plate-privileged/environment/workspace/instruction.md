# Beaker onto the hot plate

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Move the beaker of buffer solution from the bench onto the hot plate, keeping it upright.

The robot stands on a riser plate at an epoxy lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- To the robot's right a two-litre stainless-steel beaker stands on the bench: a cylinder, its rim rolled slightly
  outward, smooth all over and without a handle. In the simulation it is solid: nothing goes into it over the rim,
  nothing catches under the rim, and a suction cup does not seal on it. It is part full of a buffer solution. How
  full it is, and so how heavy, is not reported; beaker and solution together weigh between 1.6 and 2.2 kg. Tipped
  more than 10° (its axis from vertical) it spills.
- Beyond it, to the robot's left, a stirring hot plate stands on the bench; it does not move. Its ceramic top is
  a square slab on a slightly larger housing; its control knobs face the robot.
- A tool station (a cabinet with brush seals, striped in orange) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm).

Success is judged on the episode:

- **On the hot plate:** at the end the beaker stands on the hot plate: the middle of its bottom within 30 mm of the
  top's centre, its bottom within 2 mm of the top, tilted at most 3°.
- **Never spilled:** the beaker never tilts more than 10°.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the
  beaker (a touch counts from 0.5 N), and it stays put (it moves at most 1 mm).

The first condition does not hold at the start.

What differs from scene to scene: where the beaker and the hot plate stand, and how full (how heavy) the beaker is
(hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is
  fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening (for a
  printed pair, the distance between the finger carriages, 0 to 80 mm), and closed on something wider than the
  commanded opening they push with a force that grows with the difference, up to the tool's force limit; stopped by
  something while opening, they push outward the same way.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 300 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
