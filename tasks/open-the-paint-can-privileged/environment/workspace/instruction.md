# Open the paint can

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the paint can and put the lid on the newspaper.

The robot stands on a pedestal in a garage (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), in front of a wooden workbench (top z 0.90), facing north (+y) over it.

- On the bench, on a black rubber mat, stands a small steel paint can (about 70 mm across, 85 mm tall) held in a bench
  clamp: the can does not move. Its lid is pressed into the can's rim (the chime): the lid rests on an inner ledge and
  the outer bead is lower, which leaves a narrow slot (about 3 mm) under the lid's outer edge, all round. The lid is a
  thin painted steel disc (3 mm thick, slippery) with a ring-shaped plug that goes down into the can. Where and how
  tightly the press fit holds it is not reported.
- A newspaper (420 × 300 mm) lies flat on the bench to the east of the can.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands east of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

The press fit is a declared mechanism: a few snap spots round the rim that resist only pulling the lid off, and let go
when pulled harder than their strength. The lid also collides with the chime as a real part.

Success is judged on the episode:

- **Off the can:** at the end the lid does not touch the can, and its centre is at least the lid's radius plus the
  can's radius plus 10 mm from the can's axis (horizontally).
- **On the newspaper:** at the end the whole lid lies on the newspaper: its centre is within the newspaper's half-size
  minus the lid's radius (in the newspaper's own frame), it touches only the newspaper, and the bottom of its plug is
  within 8 mm of the newspaper's top.
- **Upright:** at the end the lid lies top side up, tilted less than 10°.
- **Newspaper in place:** the newspaper has moved less than 50 mm.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the lid, and
  it is still (speed below 1 cm/s).
- **Never dropped:** the lid never touches the floor.

A touch counts from 0.3 N (the lid weighs 0.34 N). At the start the lid is on the can, so the first two conditions do
not hold yet.

What differs from scene to scene: the can's diameter (64 to 72 mm, the lid's with it), where the newspaper lies (within
25 mm along x, 20 mm along y), and the press fit (hidden: not reported in either mode): the number of snap spots (3 to
5), where they are round the rim and how strong they are (15 to 25 N each).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (3.20, 3.02, 0.86), on its
  pedestal, and the robot faces +y (north). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). Because the robot faces +y, its wrist is mid-range at `yaw_deg` near 90: `move_hand` accepts a
  yaw within 170° of 90 (that is, any yaw except −100…−80). `tilt_deg` tilts the tool axis about the jaw axis: at yaw
  90, a positive tilt leans the tool's lower end toward +y.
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
