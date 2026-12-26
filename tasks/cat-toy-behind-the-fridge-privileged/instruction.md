# Cat toy behind the fridge

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

The cat toy rolled behind the refrigerator, out of sight. Put it in the pet bed.

The robot stands on a low pedestal (0.30 m) in the entryway of a house (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac
Sim 5.1, PhysX: real contacts, gravity on), just east of the kitchen's fridge, its base turned to face south-west.

- The fridge (fixed in its place) stands with its back to the kitchen's north wall. Between its back and the wall there is
  a narrow gap: 35–45 mm at the floor, where a skirting board 96 mm high stands out from the wall (its face is at
  y = 3.450), and 10 mm more above it (the wall's face is at y = 3.460). The fridge's back is reported in the privileged
  mode only; otherwise measure it with the cameras. The gap is open on the fridge's east side, at x = 0.497, toward the
  robot. The hand (63 mm wide) does not fit into it.
- The cat toy, a fabric mouse about 70 × 35 × 25 mm (without its thin tail, which does not count) that slides on the
  floor, lies somewhere in the gap, out of sight of the fixed cameras: in the privileged mode `observe()` gives no pose
  for it while it is in the gap (its centre less than 20 mm east of the fridge's open side); it shows up once it is out.
- Further back in the gap, also out of sight, the fridge's water supply line (a thin hose) lies across the floor, with at
  least 30 mm of free floor between the toy and the line. It must never be touched by the robot or its tools, and the toy
  must not touch it either.
- A pet bed lies on the floor south of the robot.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands east of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.
- North of the robot are a door (its leaf at y = 3.49, its frame at y = 3.47) and the wall; south-east of it stands a
  kitchen counter, 0.85 m high (x from 1.35 to 1.85, y up to 2.74). `request_tool` and the changes of the arm's
  configuration that `move_hand` makes by itself do not avoid them, nor the fridge: a tool change that starts beside the
  gap goes past the door, one that starts south of the robot past the counter, and it can push hard there or fail. The way
  over the counter is free by `move_joints` with the hand about 1.2 m up and a tool that hangs at most 0.3 m below it.

Success is judged on the episode:

- **In the bed:** at the end the toy touches only the pet bed (nothing of the robot or its tool), and its centre lies
  inside the bed's outline shrunk by 30 mm.
- **Released and still:** for at least the last 1 s of the episode the toy touches only the bed and is still (speed
  below 1 cm/s).
- **Retrieved:** at some moment the whole toy was out of the gap (its footprint east of the fridge's open side).
- **Clean:** during the whole episode the toy touches nothing but the floor, the walls, the doors, the fridge, the pet
  bed, the robot and its tools (not the water line).
- **Line untouched:** the robot and its tools never touch the water line.

A touch of the line by the robot or its tools counts from 0.5 N, a touch of the toy from 0.19 N (it weighs 0.196 N).
At the start the first three conditions do not hold; the last two hold and must stay so.

What differs from scene to scene: the gap's width (35 to 45 mm at the floor), how deep the toy lies in the gap (hidden,
in either mode: 90 to 140 mm from the open side to its centre) and how it is turned (a little, as the gap allows), and
so where the water line lies (always behind the toy).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the floor is at z = 0; the robot base is at
  (1.15, 3.05, 0.30), on its pedestal, and the robot faces south-west (yaw −135°). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0) and its y axis along (sin ψ, −cos ψ, 0). Because the robot faces yaw −135°, `move_hand` accepts a
  yaw within 170° of −135 (that is, any yaw except 35…55). `tilt_deg` tilts the tool axis about the jaw axis: at yaw ψ,
  a positive tilt leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in either direction
  (closing or opening).
- A guarded move (`--stop N`) stops when the tool pushes on anything with more than N newtons (N at least 1). In the
  privileged mode only, `observe` lists what the robot and its tool touch, with the force, under `recent_contacts` (the
  toy is named `toy`, the water line `water_line`).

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
