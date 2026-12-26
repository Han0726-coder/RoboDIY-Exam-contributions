# Olives from the stoneware jar

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Get three olives out of the narrow-neck stoneware jar into the bowl, then close the jar again with its lid.

The robot stands on a pedestal in a kitchen (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), in the aisle north of the kitchen peninsula (counter top z 0.900), facing south (−y) over it.

- On the counter stands an opaque glazed stoneware jar, 177 mm tall: a round body (88 mm outside, 80 mm inside, its inner
  floor 8 mm above the counter) that narrows over a rounded shoulder into a 25 mm long neck with a rolled lip. The neck's
  inner diameter is not reported in either mode (it is narrow and differs between scenes). The jar is a free body
  standing on the counter (not fixed).
- A loose cork stopper closes the jar: a plug in the neck, a flange resting on the lip and a wooden knob (18 mm across)
  on top; a free body.
- Six olives (23–28 mm long, 16–22 mm thick, 4.5–6 g) lie in a pile on the jar's floor, about 14–16 cm below the lip.
  They are slippery (brine on the skin). You cannot see through the jar's wall. Once the lid is off, a camera close above
  the mouth sees the floor through the neck: almost black in the picture, clear in the depth image. In the privileged
  mode, too, `observe()` gives no pose for an olive while it is inside (its centre within the jar's body and below its
  lip); it shows up once it is out.
- A bowl stands on the counter west of the jar.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands north-east of the robot. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Three in the bowl:** at the end at least 3 olives are in the bowl: each one's centre is within the bowl's rim radius
  minus 10 mm of its axis and below the rim's top, and it touches only the bowl and/or other olives.
- **Nothing spilled:** at the end every olive is in the bowl or inside the jar (its centre within 45 mm of the jar's axis
  and below its top), and no olive ever touches the floor.
- **Jar and bowl in place:** at the end the jar stands upright (tilted less than 10°) and has moved less than 30 mm, and
  the bowl stands upright (tilted less than 15°) and has moved less than 50 mm. At no moment of the episode is the jar
  tilted by 45° or more: the olives are taken out through the neck, not poured out.
- **Lid back:** at the end the lid sits on the jar: its centre within 3 mm of the jar's axis, the underside of its flange
  within −1.5 to +2.5 mm of the lip's top, tilted less than 6°, touching only the jar. At some moment it must have been
  more than 30 mm away from the jar's mouth.
- **Released and still:** for at least the last 1 s of the episode nothing of the robot or its tool touches any olive,
  the jar, the bowl or the lid, and all of them are still (speed below 1 cm/s).

A touch counts from 0.5 N (on the lid from 0.49 N, on an olive from 0.04 N: their weights). These conditions do not all
hold at the start.

What differs from scene to scene: the neck's inner diameter and how slippery the olives are (hidden, in either mode),
which olive shapes are in the jar, their sizes and masses, and therefore how they lie in the pile, and the jar's and the
bowl's places (within 20 mm).

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (−1.85, 4.15, 0.86), on its
  pedestal, and the robot faces −y (south). Quaternions are (w, x, y, z). An olive's local x axis is its long axis.
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a finger tool's jaws close along world
  (−sin ψ, cos ψ, 0). Because the robot faces −y, its wrist is mid-range at `yaw_deg` near −90: `move_hand` accepts a
  yaw within 170° of −90 (that is, any yaw except 80…100). `tilt_deg` tilts the tool axis about the jaw axis: at yaw ψ,
  a positive tilt leans the tool's lower end toward (cos ψ, sin ψ, 0). There is no roll: the jaw axis stays horizontal.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in either direction
  (closing or opening); `observe` reports the jaw opening.
- A guarded move (`--stop N`) stops when the tool pushes on anything with more than N newtons. Only in the privileged
  mode `observe` lists the contacts of the last instant (`recent_contacts`).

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
