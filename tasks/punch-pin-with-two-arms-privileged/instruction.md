# Punch the pin with two arms

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Hold the steel block over the bin and drive the dowel pin out of it into the bin; then put the block back on the bench.

Two robot arms stand side by side on a steel fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real contacts,
gravity on), both facing +x: the right arm and, to its left (toward +y), the left arm. `use_arm right` or
`use_arm left` selects the arm that the following requests drive (the right arm at the start); the other arm keeps its
last pose and keeps squeezing whatever its jaws hold. The two arms are real bodies: keep them out of each other's way.

- In front of the left arm a ground steel block (70 × 36 × 24 mm, 0.47 kg) lies flat and loose on the bench; it is 24 mm high.
  Through its centre, top to bottom, runs a reamed hole 6 mm across.
- A hardened steel dowel pin (6 mm across) is pressed into the hole: its top sits some millimetres down the hole and
  its bottom 4 mm up from the block's underside. Pushed down through the block it comes free only once the push exceeds
  a certain force, which is not reported (always more than the block weighs); then it drops out of the hole. While the
  block lies on the bench, the bench closes the hole from below.
- In front of the right arm stands an open steel bin (130 × 110 mm, walls 35 mm high).
- Each arm has its own tool station (a black box with brush seals on a grey pedestal) beyond its end of the bench. Both
  arms start with their stock fingers (T00). At its station an arm gets the stock fingers back (`request_tool T00`) or
  has one of your designs printed and mounted (`request_tool D:<name>`): the active arm goes to its own station. The
  prints of both arms count toward one limit; a design used on both arms is printed twice. No object here can be held
  by a vacuum cup.

Success is judged on the episode:

- **Driven out with the block held up:** when the pin first moves more than 1 mm along the hole, the block's lower face
  is more than 10 mm above the bench top. A pin that comes loose while the block lies on the
  bench does not count, and it cannot be pressed in again: even a light guarded touch on the pin can loosen it there.
- **Out of the block:** at some time the pin has come all the way out of the block (its centre more than half its
  length plus 1 mm beyond either face of the block along the hole's axis, or more than 6 mm off that axis).
- **In the bin:** at the end the pin lies in the bin: its centre inside the bin's walls and below their tops.
- **Block on the bench:** at the end the block lies flat on the bench, either way up (its lower face within 3 mm of the
  bench top, tilted less than 5°), outside the bin.
- **Released and still:** for at least the last 1 s of the episode the pin lies in the bin and the block on the bench as
  above, nothing of either arm or its tool touches the pin or the block (a touch counts from 0.1 N on the pin, which
  weighs 0.15 N, and from 0.5 N on the block), and both are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** neither the pin nor the block ever touches the floor (counted from 0.5 N).

At the start the pin is in the block, not in the bin.

What differs from scene to scene: where the block lies and how it is turned, where the bin stands, how far down the
hole the pin sits (and so its length) and the force it takes to push it out. The force is hidden: it is not reported in
either mode. The depth is hidden in the standard mode; the privileged mode reports the pin's length, which gives it.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the bench top is at z = 0.80; the right arm's base is at
  (0, −0.32, 0.812) and the left arm's at (0, +0.32, 0.812), each on a riser plate. Quaternions are (w, x, y, z).
- `observe` reports the active arm in its usual fields (joints, TCP, hand pose, jaw opening, tool, wrist force/torque)
  and both arms under `arms` (`right`, `left`); `arm` names the active one. In the contact names, the left arm's links
  and tools are `robot:L.<link>` and `tool:L.<tool>`. Each hand carries a wrist camera: `wrist` (right) and
  `wrist_left`.
- `move_hand` moves the working point (TCP) of the active arm's mounted tool: for the stock fingers the centre between
  the pads, for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's
  axis). The tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; at
  `yaw_deg = ψ` a finger tool's jaws close along world (−sin ψ, cos ψ, 0). Both arms face +x, so `move_hand` accepts a
  yaw within 170° of 0. `tilt_deg` (at most 75°) tilts the tool axis about the jaw axis: at yaw ψ, a positive tilt
  leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- Each hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit; stopped by something while opening, they push outward the same way.
- A station's box opening is 250 mm along world x and 150 mm along world y and the box is 270 mm deep; the hand enters
  it from above pointing down, its long axis along world x, with the jaws fully open. A design too wide for
  that opening is refused before it is printed.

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
