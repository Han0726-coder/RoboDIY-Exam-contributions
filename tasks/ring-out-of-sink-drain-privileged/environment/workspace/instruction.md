# Ring out of the sink drain

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

A ring fell into the bathroom sink drain. Get it out and put it in the ring dish.

The robot stands on a pedestal in a bathroom (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), in front of a white pedestal sink, facing −y (the sink and the wall).

- The sink's round basin drains through a 38 mm opening (its top at z = 0.700) into a vertical pipe of the same bore.
  At its bottom the pipe turns into a horizontal trap arm, also 38 mm across, running toward the wall (−y) and closed by
  a cleanout cap about 58 mm from the drain's axis. How deep the pipe goes differs between scenes.
- A gold ring (outer diameter 24 mm, inner 18 mm, 3 mm thick, 5–8 g) fell in and stands on its edge somewhere in the trap
  arm. You cannot see into the trap arm: the ring's pose is not reported, in either mode.
- A small glazed ring dish stands on the cabinet top beside the sink, on the robot's left (+x).
- A grey tool-station cabinet with a black box on top (red rim stripes) stands behind the robot to its left. The robot
  starts with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has
  one of your designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **In the dish:** at the end the ring's centre is within 42 mm (horizontally) of the dish's centre (so also a ring that
  lies or leans against the dish's wall counts), its lowest point is between 3 mm below the top of the dish's floor and
  the dish's rim, and it touches only the dish.
- **Out of the drain:** at the end the ring's centre is above the sink's deck (z = 0.860).
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the ring,
  and it is still (speed below 1 cm/s).
- **Dish in place:** the dish never moves more than 30 mm or tips more than 10°.
- **Never dropped:** the ring never touches the floor.

A touch counts from 0.04 N, a little less than the weight of the lightest ring.

At the start the ring is neither in the dish nor out of the drain.

What differs from scene to scene, none of it reported: the depth of the drain pipe (88–100 mm from its opening down to the
top of the trap arm; the arm's floor lies 38 mm lower), where along the trap arm the ring stands
(it rests in the seam of a slip joint 33.5–37 mm from the drain's axis), and the ring's mass and friction.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (4.09, 9.20, 0.86), on its
  pedestal, and the robot faces −y. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's (or a closed finger pair's) x axis
  points along world (cos ψ, sin ψ, 0). Because the robot faces −y, its wrist is mid-range at `yaw_deg` near −90:
  `move_hand` accepts a yaw within 170° of −90 (that is, any yaw except 80…100). `tilt_deg` (at most 75° either way)
  turns the tool about the jaw axis (the hand's y axis): a positive tilt raises the tool's +x side.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaw
  drive pushes with up to its force limit in either direction (closing or opening).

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
