# Lift the coverslip off the slide

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Lift the coverslip off the microscope slide without breaking it, and lay it flat on the lens tissue.

The robot stands on an epoxy lab bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A glass microscope slide (75 × 25 × 1 mm) is clamped in a black slide holder on the bench, by two spring clips over
  its ends; it does not move.
- On the slide lies a square glass coverslip (22 × 22 mm, 0.5 mm thick), stuck by a thin film of water. Lifted straight
  off the slide it comes free only once the lift exceeds a certain force, which is not reported; the film does not hold
  it sideways. The wet glass is slippery, and it breaks if it is squeezed or pressed with more than 4 N. The slide and
  the tissue give a little under a push (about 0.2 mm per newton). Even at the arm's slowest speed, the push can go 2 to
  3 N over the limit of a guarded move before the arm stops.
- A sheet of blue lens tissue (110 × 110 mm) lies flat on the bench.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Lifted off:** the coverslip has come off the slide at some time (more than 0.5 mm up).
- **On the tissue:** it lies flat on the lens tissue: its centre inside the tissue, tilted less than 10° (either
  face up), its underside within 2 mm of the tissue's top.
- **Not broken:** it is never pressed with more than 4 N (the push on it, averaged over 1/30 s, as the median over any
  0.1 s), neither by the robot and its tool nor by the slide, the tissue or anything else it is pressed against while a
  cup holds it. With a finger tool, all its forces on the coverslip add up, both jaws together, at their highest in each
  1/30 s (the median over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode it lies on the tissue, nothing of the robot or its
  tool touches it, the vacuum is off, and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** it never touches the floor. (A touch counts from 0.02 N, the coverslip's own weight.)

None of these conditions holds at the start.

What differs from scene to scene: where the slide holder lies and how it is turned, where on the slide the coverslip
lies and how it is turned, where the tissue lies, and the force it takes to lift the coverslip off. That force is
hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening,
  and closed on something wider than the commanded opening they push with a force that grows with the difference, up
  to the tool's force limit.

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
