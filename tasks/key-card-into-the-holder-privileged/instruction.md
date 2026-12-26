# Key card into the holder

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Pick up the hotel key card from the glass desk and put it in the card holder.

The robot stands on a pedestal in a hotel room (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), at the east side of the room's desk, facing west over it.

- On the desk lies a glass top (10 mm thick, top surface at z = 0.830) in a wooden frame that stands 5 mm proud of the
  glass all round. On the glass lies a white plastic hotel key card (85.6 × 54 × 0.8 mm, 5–6 g), flat,
  inside a low wooden frame that is fixed to the glass: 6 mm wide, 3 mm high, 1.5 mm from the card's edges all round.
- North of it, on the glass, stands a heavy dark card holder with one slot (3 mm wide, 64 mm long, 32 mm deep) that leans
  back, away from the robot.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands south of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Seated:** at the end the card stands in the slot: its lower end at least 20 mm below the slot's mouth, within
  1.5 mm of the slot's mid-plane, its centre within 6 mm of the middle of the slot (along the slot), and its plane within
  8° of the slot's plane.
- **Released and still:** for at least the last 1 s of the episode the card touches only the holder, nothing of the
  robot or its tool touches it, the vacuum is off, and it is still (speed below 1 cm/s).
- **Never dropped:** the card never touches the floor.
- **Holder stays:** the holder never moves more than 20 mm or tips more than 5°.

A touch counts from 0.04 N, a little less than the card weighs. The first two conditions do not hold at the start.

What differs from scene to scene: where the card and its frame lie and how they are turned, where the holder stands and
how it is turned, how far the slot leans back (15–18°), and the card's mass.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (−4.28, 0.10, 0.86), on its
  pedestal, and the robot faces −x (west). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). Because the robot faces −x, its wrist is mid-range at `yaw_deg` near 180: `move_hand` accepts a
  yaw within 170° of 180 (that is, any yaw except −10…10). `tilt_deg` (at most 75° either way) turns the tool about the
  jaw axis (the hand's y axis): a positive tilt raises the tool's +x side, so the tool axis leans toward the tool's +x.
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
