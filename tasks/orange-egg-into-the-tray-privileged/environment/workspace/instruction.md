# Orange egg into the tray

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the egg box, move the orange egg into the left cup of the egg tray without cracking it, and close the box.

The robot stands on a riser plate on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- An egg box (118 × 170 mm, 35 mm tall, 90 mm with its lid) stands closed on the counter. Its lid is hinged along
  the back (the far side, +x) and turns up to 120°; opening it lifts the front. A tab (36 mm long, 40 mm wide, 2 mm
  thick) sticks out at the top of the lid's front. Past about 58° the lid's weight takes it open onto its stop; short
  of that it falls shut. The lid weighs 60 g.
- Inside, six eggs (about 44 mm across at their widest, half way up; 57 mm tall) in two rows of three, 52 mm apart, each
  standing on a seat in its cup; they reach 47 mm above the box, and between the cups stand posts almost as tall as the
  eggs. One egg is orange; the other five do not move. The eggs are wet: friction 0.15 (combined as the lower of the two
  materials'). The orange egg weighs 50 g. Its shell cracks if it is squeezed too hard; how hard is not reported.
- An egg tray with two cups stands on the counter: in each a seat, the same height as those in the box, in a socket
  that fits an egg's lower part with 1 mm to spare (39 mm across at its top, 14 mm above the seat). Its left cup (+y)
  has a blue mark on the tray's base beside it.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the counter. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x
  150 mm): it may reach at most 72 mm to each side of the hand's axis along its x and 122 mm along its y. No object
  here can be held by a vacuum cup.

Success is judged on the episode:

- **In the left cup:** at the end the orange egg rests in the tray's left cup: its middle within 10 mm of the cup's
  axis, its underside within 6 mm of the cup's seat, tilted less than 30°.
- **Not cracked:** the squeeze of the robot and its tool on the orange egg never exceeds what its shell takes. All their
  contact forces on it add up, so the forces of both jaws count; each 1/30 s counts with its highest value, and the
  median over any 0.1 s is judged.
- **Box closed:** at the end the lid is open less than 3°.
- **Released and still:** for at least the last 1 s of the episode all this holds, nothing of the robot or its tool
  touches the egg or the lid (a touch counts from 0.49 N, the egg's weight), and the egg is still (speed below 1 cm/s,
  angular speed below 0.1 rad/s).
- **Nothing dropped:** the orange egg never touches the counter or the floor (from 0.49 N, so resting there counts).

At the start the box is closed, but the orange egg is still in it, so not all of these conditions hold then.

What differs from scene to scene: where the box and the tray stand, which egg is orange, and how hard its shell can be
squeezed. The last is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the
  bench top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with `yaw_deg =
  90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's width),
  point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is fixed to
  the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference (the two
  jaws together about 6 N for each millimetre), up to the tool's force limit; stopped by something while opening, they
  push outward the same way.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
