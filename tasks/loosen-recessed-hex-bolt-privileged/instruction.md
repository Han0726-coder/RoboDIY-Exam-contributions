# Loosen a recessed hex bolt

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Loosen the hex bolt at the bottom of the recessed pocket in the gearbox housing by one full turn.

The robot stands on a pedestal in a maintenance bay, next to a machine table (Isaac Sim 5.1, PhysX: real contacts,
gravity on).

- A cast-iron gearbox housing (green-grey paint) stands on the machine table; it does not move. On its top is a round
  boss with a narrow blind pocket. At the bottom of the pocket, deep below its rim, the hex head of a bolt sits on a
  washer. A narrow inspection slot in the side wall of the boss shows the head; the robot's fingers do not fit through
  it.
- The bolt is tight. It turns only in its loosening direction, and only against a torque of a few newton-metres (below
  that it does not move at all); in the tightening direction it is seated and does not turn. With a right-hand thread
  it loosens counter-clockwise seen from above (positive rotation about +z), with a left-hand thread clockwise.
- A black tool-station box with yellow rim stripes stands on a cabinet beside the robot. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Bolt loosened:** from the start of the episode to its end, the bolt head has turned by a net 360° or more in its
  loosening direction.
- **Pocket undamaged:** the robot and its tool never press on the gearbox housing (block, boss, pocket wall and floor,
  rim, washer) with more than 150 N. The push on the housing is averaged over 1/30 s, and the median over any
  0.1 s counts. While the tool also touches the bolt, no more than the arm's own push is counted.
- **Released and still:** for at least the last 1 s of the episode, nothing of the robot or its tool touches the bolt
  or the housing (a touch counts from 0.5 N), and the bolt is still (angular speed below 0.1 rad/s).

The bolt is not loosened at the start.

What differs from scene to scene: where the housing stands on the table and how it is turned, the depth of the pocket,
the orientation of the hex head, the size of the hex head (a standard metric size across flats, with its head height
and washer), the torque the thread needs, and the thread hand (right or left). The hex size, the thread torque and the
thread hand are hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.76), on the pedestal; the machine
  table top is at z = 0.70. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- `reached` and `error_mm` in the reply to `move_hand` are about the position only. The angle that the hand really has is
  in `observe` (`hand_quat_wxyz`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, and 21 mm wide and 24 mm thick from 35 mm
  above the tips on. They reach 112 mm below the flange.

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
