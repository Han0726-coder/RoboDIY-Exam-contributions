# Blue book from the packed shelf

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the blue book from the middle of the tightly packed shelf and put it on the desk, lying flat.

The robot stands on a pedestal in an attic study (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), on the east side of the study desk, facing west over it.

- On the desk stands a small wooden bookcase, open at the front (toward the robot), holding one row of twelve hardcover
  books standing upright, spines toward the robot, packed side by side with almost no play. The blue book is the
  tallest of the row, somewhere near the middle; there is a gap behind the row, between the books and the back panel.
  Between the tops of the books and the shelf's top board there is only a narrow gap, and its height is not reported.
- The rest of the desk (north and south of the bookcase, and in front of it) is free.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands north of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **On the desk:** at the end the blue book touches only the desk (not the robot's pedestal or the tool-station
  cabinet, which stand about 70 and 30 mm from the desk's east edge), its centre lies off the shelf (more than
  20 mm in front of the shelf's front, or more than 50 mm beside its sides) and on the free part of the desk (x 2.50
  to 3.25, y −4.65 to −3.12).
- **Flat:** at the end it lies on a cover: the normal of its covers is within 15° of vertical.
- **Released and still:** for at least the last 1 s of the episode it touches only the desk, nothing of the robot or
  its tool touches it, and it is still (speed below 1 cm/s).
- **Neighbours stay:** at the end every other book touches only the shelf and other books, has moved less than 25 mm
  and is tilted less than 12° (it may lean into the empty place).
- **Clean:** during the whole episode the blue book touches nothing but the shelf, the other books, the desk, the robot
  and its tools (never the floor). A brush against the robot's pedestal or the tool station does no harm.

A touch counts from 0.5 N (all contact forces between the two bodies added up). The task is not solved at the start.

What differs from scene to scene: which book of the row is the blue one (the 5th to the 8th from the south), the
thickness, height, depth and weight of every book (the blue one is always the tallest), the gap behind the row, where
the bookcase stands on the desk, and the headroom between the blue book and the top board (not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (3.54, −3.60, 0.86), on its
  pedestal, and the robot faces −x (west). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). Because the robot faces −x, its wrist is mid-range at `yaw_deg` near 180: `move_hand` accepts a
  yaw within 170° of 180 (that is, any yaw except −10…10). `tilt_deg` tilts the tool axis about the jaw axis: at yaw
  180, a positive tilt leans the tool's lower end toward −x.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in either
  direction (closing or opening).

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
