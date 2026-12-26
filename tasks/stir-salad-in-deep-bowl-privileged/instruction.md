# Stir the salad

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Stir the salad in the deep bowl until the tomato and the cucumber are mixed, without spilling any. The kitchen is
busy: someone may bump the bowl while you work.

The robot stands on a pedestal in a kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), north of the kitchen island (top z ≈ 0.87), facing south (−y) over it.

- On the island in front of the robot stands a deep salad bowl (blue stoneware outside, cream inside): a straight inner
  wall, 190 mm across from the floor to the rim, 200 mm deep inside (its inner floor 22 mm above its base), a 6 mm wall;
  5 kg on rubber feet (μ 1.0). It is a free body standing on the island (not fixed).
- In the bowl: 24 red tomato cubes (17 mm, 4.5 g) and 24 green cucumber chunks (22 × 22 × 10 mm, 4 g), all rigid and
  slippery (μ 0.35), lying on its floor about one to two layers deep. They start unmixed: the tomato on one side of a
  line through the bowl's axis, the cucumber on the other.
- The bowl's lid lies on the island to the robot's left of the bowl (toward +x), on its lip: a blue stoneware disc
  224 mm across and 6 mm thick (450 g) with a knob 32 mm across and 35 mm tall on top, and a tapered lip ring hanging
  8 mm under the disc (186 mm across at the disc, 170 mm at its lower edge) that fits just inside the bowl's rim and
  centres the lid on it. This task does not ask for the lid.
- A disturbance (declared): once your robot has started working in the salad, a padded yellow block, like a
  passer-by's hip, may push the bowl along the island by a few centimetres. When it happens, from which side and how far
  are not given and differ between scenes. It happens at most once per episode. It starts only while your tool's working
  point is out of the bowl (above its rim or away from it) and nothing of the robot touches the bowl, and it stops pushing
  as soon as the bowl meets your robot or tool, or you finish. After you finish, none starts.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands east of the robot (to its left). The robot
  starts with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has
  one of your designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

The mixing index M: for every piece, the fraction of its 6 nearest pieces (3D distance between centres) that have the
other colour, averaged over all 48 pieces. The unmixed start gives M ≈ 0.02; a random mix gives about 0.5.
More stirring can also lower M again.

Success is judged on the episode:

- **Mixed:** at the end M ≥ 0.30.
- **Nothing spilled:** at the end every piece's centre is inside the bowl (within its inner radius + 3 mm of its axis,
  between its inner floor − 3 mm and its rim's top), and no piece ever leaves the bowl (its centre farther than the
  outer wall + 10 mm from the axis). A piece that goes through the solid wall does not count (a fault of the simulation: it
  never came within 100 mm of the rim's height).
- **Bowl in place:** at the end it stands upright (tilted less than 5° over the last 1 s) and has moved less than 30 mm
  on the island from where it came to rest after the bump (1.5 s after the block has drawn back, or where the push stopped if the
  episode ends before that; from its start if there was no bump). What moved it before the bump does not count.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the bowl or
  the lid (a touch counts from 0.5 N) or any piece (from 0.03 N; a piece weighs 0.04 N); every piece moves slower than
  2 cm/s, the bowl and the lid slower than 1 cm/s.

The start fails the mixing condition.

What differs from scene to scene: the bowl's place on the island (within 30 mm), the direction of the line that
separates the tomato from the cucumber, how the pieces lie, and the bump (hidden in either mode: when, from which side,
how far).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (−0.78, −6.50, 0.86), on its
  pedestal, and the robot faces −y (south). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a finger tool's jaws close along world
  (−sin ψ, cos ψ, 0) and the tool's x axis points along (cos ψ, sin ψ, 0). Because the robot faces −y, its wrist is
  mid-range at `yaw_deg` near −90: `move_hand` accepts a yaw within 170° of −90 (that is, any yaw except 80…100).
  `tilt_deg` tilts the tool axis about the jaw axis: at yaw ψ, a positive tilt leans the tool's lower end toward
  (cos ψ, sin ψ, 0). There is no roll: the jaw axis stays horizontal.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in
  either direction (closing or opening); `observe` reports the jaw opening.
- A guarded move (`--stop N`) stops when the tool pushes on anything, a salad piece too, with more than N newtons.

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
