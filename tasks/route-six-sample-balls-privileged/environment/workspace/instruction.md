# Route six sample balls

You operate two simulated Franka Panda arms in a live episode. You drive them yourself, request by request.
Each station can print and mount tools of your own design. There are no resets.

## The task

Send all six sample balls into the wells of their own colors in one gravity-fed batch.

Six equally sized balls sit in a row of upright cells. Look through the top slot to see their colors.
A painted patch on the front of each cell repeats its initial sample color. The row is divided
into three pairs. Each pair has its own bronze plate with an orange handle at the end of a link.
The three handles are staggered. Drawing one toward the right arm (world −y) clears only its pair.
A fixed backstop encloses the rear edges. There is no return spring, feeder reset
or vacuum seal.

The rack opens into a gap above two banks of wells. A fixed horizontal steel tie spans the columns
on the −y side of the gap. The wells in each bank sit at different distances from the row of outlets.
Each pair belongs in the same bank, in reverse order along x. Match colors to identify the wells. The fixed cameras
include views of the handles, the feed slot, both banks and the gap.

Both arms face +x. The left arm is on the +y side. Use `use_arm left` or `use_arm right` to select
the active arm. The other arm holds its drive targets. The arms can collide. World +z is up.
The API uses meters and degrees for hand motions and radians for joint angles. The rack location, cell spacing, handle positions,
color order and well layout vary. Each slide’s damping and each ball’s surface friction vary and are hidden.

The judge samples the motion at 30 Hz.

- Draw each plate until its trailing edge reaches the row of ball centers by the time the first
  center of its own pair passes below the underside of that plate. All six centers must cross this
  common plane within 0.20 s of the first.
- All centers must pass below the rack outlets before or at the first sample of any center below
  the well rims. All must pass below the rims within 1 s of the first center passing below the plate.
  From each ball's own passage below the plate onward, its center must never rise more than one ball
  radius above its lowest height so far.
- From the first sample below rim level, each ball center must stay below the rim and inside the
  inner rectangle of the matching well. A ball that misses cannot be picked up and sorted again.
- Keep all six in their wells for at least the final 1 s. Throughout that second each center must
  be one radius above its well floor within 1.5 mm. Both arms and any tools must release all nine
  moving parts, with no attachment or positive contact force on them. The balls and plates must remain
  at or below 5 mm/s and 0.10 rad/s.
- All moving parts must remain dynamic under gravity, with only the three declared slides, no pose
  writes after reset and no gaps longer than 0.040 s in the trace.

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
