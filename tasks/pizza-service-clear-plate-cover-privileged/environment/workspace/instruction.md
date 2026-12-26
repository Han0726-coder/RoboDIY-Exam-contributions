# Pizza service: clear the board, plate the pizza, cover it

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

The warming dome is standing on the pizza board. Clear the board, move the pizza from the baking sheet onto the board,
then cover the pizza with the warming dome.

The robot stands on a cart in a home kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), at the east end of the kitchen island, facing west over the island top.

- On the island, in front of the robot: a dark rimmed baking sheet (a little larger than the pizza, with a low rim all
  round) holding a pepperoni pizza, and north of it a round wooden pizza board. The pizza is a rigid disc a little
  smaller than the sheet, with a raised crust; it lies flat on the sheet's floor, inside the rim. The sheet is hot: it
  must not be lifted or tipped (sliding it is allowed).
- On the board, centred, stands a steel warming dome, open at the bottom and resting on its rim. On its top is a
  polished steel knob with a ring groove round it; the knob is slippery (friction coefficient 0.1 against anything).
  The dome is wide enough to cover the pizza with some room.
- South of the robot: an empty low square side table, where the dome can wait.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands north of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode (a touch counts from 0.5 N):

- **Pizza on the board:** at the end it touches only the board, its centre is within 40 mm of the board's centre, its
  underside is between 3 mm below and 12 mm above the board's top face, and it is tilted less than 10°.
- **Covered:** at the end the dome touches only the board, its rim is between 2 mm below and 4 mm above the board's
  top face, it is tilted less than 5°, and it covers the whole pizza: the horizontal distance between the dome's and the
  pizza's centres plus the pizza's radius is at most 167 mm (the dome's inner radius).
- **Released and still:** for at least the last 1 s of the episode both of the above hold, nothing of the robot or its
  tool touches the pizza or the dome, and both are still (speed below 1 cm/s).
- **Clean:** during the whole episode the pizza touches nothing but the baking sheet, the board, the dome, the robot
  and its tools (not the island top, the floor or anything else of the kitchen).
- **Sheet stays:** the baking sheet is never lifted more than 5 mm or tipped more than 5°.
- **Board stays:** the board never moves more than 30 mm or tips more than 5°.
- **Dome kept:** during the whole episode the dome touches nothing but the board, the side table, the pizza, the robot
  and its tools.
- **Board cleared first:** before the pizza first touches the board, the dome has been carried off the board (for at
  least 0.5 s it touched only the robot or its tool) and has stood still on the side table, touching only the table, for
  at least 1 s; when the pizza first touches the board, the dome no longer touches the board.

Neither of the first two conditions holds at the start.

What differs from scene to scene: where the sheet lies on the island and where the pizza lies in it, the pizza's size
(264–302 mm across) and rotation, the board's exact place (the dome stands on it, centred), the dome's rotation, the
dome's mass (a light dome or a
heavy cast one) and the grip of the sheet's floor on the pizza. The dome's mass and the sheet's grip are hidden: they
are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (0.40, −7.42, 0.78), on its
  cart, and the robot faces −x (west). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). Because the robot faces −x, its wrist is mid-range at `yaw_deg` near 180: `move_hand` accepts a
  yaw within 170° of 180 (that is, any yaw except −10…10; the default, 0, is refused, so always give one).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in either direction
  (closing or opening).
- The arm cannot move the hand in a straight line past its own base: go round the front of the base (over the island).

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
