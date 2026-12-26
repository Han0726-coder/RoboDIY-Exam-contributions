# TV remote under the sofa

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

The TV remote slid under the sofa, out of sight. Put it in the tray on the coffee table.

The robot stands on a low pedestal (0.30 m) in a living room (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1,
PhysX: real contacts, gravity on), between the sofa and the coffee table.

- North of the robot stands a long leather sofa on six short feet. Its front edge (toward the robot) runs along
  y = 8.786; the gap between the floor and the sofa's underside at the front is about 60 mm, too low for the hand.
- The TV remote (180 × 48 × 18 mm, 0.12 kg, a smooth plastic case) lies flat on the floor somewhere under the sofa, out
  of sight. Where exactly is not reported: in the privileged mode `observe()` gives no pose for it while it is under
  the sofa (its centre less than 20 mm in front of the front edge); it shows up once it is out. Its buttons face up.
- South-east of the robot stands the coffee table (top z 0.387) with a rimmed wooden tray on it: outer 244 × 100 mm,
  inner 236 × 92 mm, a 16 mm rim, a 2 mm floor. The remote fits inside only lying along the tray's length (within about
  14°).
- A grey tool-station cabinet with a black box on top (red rim stripes) stands south-west of the robot. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **In the tray:** at the end the remote touches only the tray (nothing of the robot or its tool, not the table, not
  the floor; a touch counts from 0.5 N), its whole footprint (180 × 48 mm at its final pose) lies inside the tray's inner
  rectangle, and it rests on the tray's floor with its buttons up: its underside within −2 to +5 mm of the floor's top,
  tilted less than 8°.
- **Released and still:** for at least the last 1 s of the episode it touches only the tray and is still (speed below
  1 cm/s).
- **Tray stays:** at the end the tray has moved less than 25 mm and turned less than 10° from where it stood when you
  started, and it touches only the coffee table and the remote (again from 0.5 N).
- **Sofa stays:** the sofa's centre, seen from above, is never more than 30 mm from where it stood when you started.
- **Cleared:** at some moment the remote's whole footprint was in front of the sofa's front edge.

At the start only the tray and the sofa are as they should be.

What differs from scene to scene: where the remote lies under the sofa (hidden, in either mode: its centre anywhere
between x = 2.42 and 2.74, 136 to 150 mm behind the front edge, its length along the sofa's front but turned 5 to 15°
either way, so that its far side is 168 to 196 mm behind the edge), and the tray's place (within 12 mm) and turn on the
table.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the floor is at z = 0; the robot base is at
  (3.02, 8.16, 0.30), on its pedestal, and the robot's base faces +x (east). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). The robot faces +x, so `move_hand` accepts a yaw within 170° of 0 (any yaw except the 20° behind
  it, around ±180). `tilt_deg` tilts the tool axis about the jaw axis: at yaw 0, a positive tilt leans the tool's lower
  end toward +x.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in either
  direction (closing or opening).
- A guarded move (`--stop N`) stops when the tool touches anything; in the privileged mode `observe` also lists what the
  robot and its tool touch, under `recent_contacts`.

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
