# Tofu dinner

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Oil the frying pan on the stove, put the block of silken tofu from the cutting board into the pan without crushing it,
cut it in the pan into three equal pieces, and finally cover the pan with its lid (it lies on the prep table next to the
board). The kitchen is busy: a cook may bump the pan.

The robot stands on a pedestal in a restaurant kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX:
real contacts, gravity on), in the aisle between the six-burner gas range (on its left, +y) and the steel prep table (on
its right, −y), facing +x.

- On the front-middle burner's grate stands a frying pan: a flat cooking floor 220 mm across, a 45 mm flared wall to a
  rim 270 mm across, the handle toward −x; 1.4 kg; a free body (not fixed). Its cooking floor is 4 mm above its base.
- On the prep table lies a wooden cutting board (320 × 220 × 18 mm, 1.2 kg, a free body) with a block of silken tofu on
  it: 120 × 55 × 30 mm, 200 g, lying flat.
- Next to the board (toward +x) lies the pan's lid, on its lip: a light-grey disc 290 mm across and 5 mm thick (0.70 kg)
  with a knob 32 mm across and 35 mm tall on top, and a tapered lip ring hanging 10 mm under the disc (256 mm across at
  the disc, 240 mm at its lower edge) that fits just inside the pan's 270 mm rim and centres the lid on it.
- A cook (declared disturbance): once the whole tofu rests in the pan, a padded orange block, like a busy cook's hip, may
  push the pan a few centimetres along the range. When it happens, in which direction and how far are not given and
  differ between scenes. It happens at most once per episode, only while your tool's working point is away from the pan
  (more than 0.30 m to the side of its axis or more than 0.25 m above its rim) and nothing of the robot touches it, and it stops
  pushing as soon as the pan meets your robot or tool.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands on the floor 0.71 m ahead of the robot.
  The robot starts with its stock fingers (T00). At the station the robot gets the stock fingers back
  (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`). No object here can be
  held by a vacuum cup.

Declared models (how the simulation treats oil, tofu and cutting):

- **Oil:** the station oils the TPU95A surfaces of a printed tool (TPU stands in for a silicone brush; PA12 and the stock
  fingers carry no oil). Oil is left on the pan's cooking floor wherever an oiled surface touches it: the region its
  contact points span (plus 3 mm) is marked oiled. The floor shows a golden sheen, in 12 mm squares, where it is oiled (a
  square shines only when all of it is). Coverage is measured on the cooking floor within 100 mm of the pan's axis.
- **Tofu:** the block is modelled as 12 slices of 10 mm along its length, bonded together. Silken tofu is wet and weak:
  it **crumbles** where the contact pressure of the robot or a tool on it stays above its crush strength for 0.2 s or
  more (pressure = the force of one tool body square to one side of the block, divided by that side's area on all the
  slices it touches), and a slice that falls faster than 0.55 m/s crumbles too. The wetness (how slippery it is) and the
  strength of this block are not given. They differ between blocks: a wetter block is weaker. A crumbled piece falls apart
  into its slices.
- **Cutting:** a printed edge (a tool's contact on the block's top narrower than 3 mm, measured square to the edge; the
  edge may lie up to 2° from square across the block) pressing at least 1 N down across at least 40 mm of the block's
  55 mm width cuts the block at the slice boundary nearest to the edge; until the tool's working point (TCP) is more than
  10 mm above the block's top, its contacts with the two slices beside that cut do not count toward crushing (the slices
  are rigid: a blade pressed on down shoves a piece aside). Three equal pieces = cuts after slices 4 and 8 (40 mm from
  each end).

Success is judged on the episode:

- **Oiled:** at the end at least 90 % of the pan's cooking floor within 100 mm of its axis is oiled.
- **In the pan:** every slice of the tofu lies in the pan: its centre within 80 mm of the pan's axis, its underside
  −2 to +4 mm from the cooking floor, tilted less than 10°.
- **Not crushed:** the tofu never crumbles.
- **Three equal pieces:** at the end the block is cut exactly at the two boundaries 40 mm from its ends, nowhere else, and
  each cut was made in the pan (every slice's centre within 110 mm of the pan's axis and below its rim).
- **Covered:** at the end the lid sits on the pan: its centre within 10 mm of the pan's axis, the underside of its disc
  −2 to +5 mm from the pan's rim (it rests on the root of the handle, a little above the rim), tilted less than 3°,
  touching the pan.
- **Pan in place:** the pan moves less than 25 mm (and less than 5 mm up or down) from where it came to rest after the
  bump (from its start if there was none) and never tilts 5° or more. Bumped or not, do not push it around.
- **Nothing dropped:** no slice of the tofu and not the lid ever falls below z = 0.80 (off the table or the stove).
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches the tofu, the
  pan or the lid (0.5 N or more counts as a touch), and every slice and the lid move slower than 1 cm/s.

At the start the pan is not oiled, the tofu lies whole on the board and the lid on the table.

What differs from scene to scene: the tofu's wetness and its crush strength (hidden, in either mode), the bump (hidden, in
either mode: when, which way, how far), the pan's place on the burner (within 15 mm), the board's on the table (within
30 mm), the tofu's on the board (within 30 mm, turned up to 15°) and the lid's (within 12 mm).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (3.61, 16.66, 0.86), on its
  pedestal, and the robot faces +x. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a finger tool's jaws close along world
  (−sin ψ, cos ψ, 0) and the tool's x axis points along (cos ψ, sin ψ, 0). The robot faces +x, so `move_hand` accepts a
  yaw within 170° of 0 (any yaw except the 20° behind it, around ±180). `tilt_deg` tilts the tool axis about the jaw
  axis: at yaw ψ, a positive tilt leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed
  on something wider than the commanded opening they push with a force that grows with the difference, up to the
  tool's force limit; `observe` reports the jaw opening.
- A guarded move (`--stop N`) stops when the tool pushes with more than N newtons. The tofu does not
  count as a held part: while you grip it, your grip on each slice (both jaws together) counts toward N, and the tofu
  touching the pan or the board does not stop the move. Only in the privileged mode does `observe` list what the robot
  and its tool touch, under `recent_contacts` (the tofu's slices are `tofu_0` … `tofu_11`).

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1500 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
