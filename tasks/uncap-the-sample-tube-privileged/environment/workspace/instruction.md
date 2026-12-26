# Uncap the sample tube with two arms

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Unscrew the orange cap of the sample tube in the rack and put the cap in the cap tray; the tube must stay upright in its
rack hole.

Two robot arms stand side by side on a lab bench in a molecular-biology lab (Isaac Sim 5.1, PhysX: real contacts,
gravity on), both facing +x: the right arm and, to its left (toward +y), the left arm. `use_arm right` or
`use_arm left` selects the arm that the following requests drive (the right arm at the start); the other arm keeps its
last pose and keeps squeezing whatever its jaws hold. The two arms are real bodies: keep them out of each other's way.

- In front of the arms, a blue rack holds five 50 mL tubes in one row along world y, close together: only narrow gaps
  separate their bodies. Four tubes are open. One carries an orange, knurled screw cap on its neck.
- The capped tube stands loose in its hole: it cannot tilt or come out of the rack, but it turns freely about its own
  axis. Turned on its own, the cap simply drags the tube round with it.
- The cap's thread is either right-hand (it loosens counter-clockwise seen from above) or left-hand (it loosens
  clockwise), and nothing visible tells them apart. The cap is screwed down to its seat: turned the tightening way it
  does not move relative to the tube at all; turned the loosening way it turns against a friction torque. The thread
  lets go once the cap has turned 540° (1.5 turns) relative to the tube in its loosening direction. The cap does not
  rise on the thread: after the thread has let go, the cap still sits on the neck and must be lifted off it.
- A green cap tray stands on the bench to the right of the rack.
- Each arm has its own light-grey tool-station cabinet with a black box on top (orange rim stripes) beside it. Both arms
  start with their stock fingers (T00). At its station an arm gets the stock fingers back (`request_tool T00`) or has
  one of your designs printed and mounted (`request_tool D:<name>`): the active arm goes to its own station. The prints
  of both arms count toward one limit; a design used on both arms is printed twice.

Success is judged on the episode:

- **Cap unscrewed:** the thread has let go (the cap turned at least 540° relative to the tube in its loosening
  direction).
- **Cap in the cap tray:** its centre inside the tray's inner footprint and below the tray's rim, its lowest point
  within 4 mm of the tray's floor (in any orientation).
- **Tube upright in its rack hole:** the tube's axis within 1.5 mm of its hole's axis, its bottom within 2 mm of where
  it started, tilted less than 3°.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of either arm or its
  tool touches the cap or the tube, no vacuum is on, and both are still (speed below 1 cm/s, angular speed below
  0.1 rad/s).
- **Nothing dropped:** neither the cap nor the tube ever touches the floor.

A touch counts from 0.4 N (a little less than either part weighs). The conditions on the cap do not hold at the start.

What differs from scene to scene: where the rack and the tray stand, which hole holds the capped tube, how the tube is
turned at the start, the cap's thread hand and its friction torque. The thread hand and the friction torque are hidden:
they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the bench top is at z = 0.80; the right arm's base is at
  (0, −0.32, 0.812) and the left arm's at (0, +0.32, 0.812). Quaternions are (w, x, y, z).
- `observe` reports the active arm in its usual fields (joints, TCP, hand pose, jaw opening, tool, wrist force/torque)
  and both arms under `arms` (`right`, `left`); `arm` names the active one. In the contact names, the left arm's links
  and tools are `robot:L.<link>` and `tool:L.<tool>`. Each hand carries a wrist camera: `wrist` (right) and
  `wrist_left`.
- `move_hand` moves the working point (TCP) of the active arm's mounted tool: for the stock fingers the centre between
  the pads, for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a finger tool's jaws close along world
  (−sin ψ, cos ψ, 0). Both arms face +x, so `move_hand` accepts a yaw within 170° of 0. `tilt_deg` (at most 75°) tilts
  the tool axis about the jaw axis: at yaw ψ, a positive tilt leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- Each hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening,
  and closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit.
- A station's box opening is 250 mm along world x and 150 mm along world y and the box is 270 mm deep; the hand enters
  it from above pointing down, its long axis along world x, with the jaws fully open. A design that is too wide for
  the opening is refused before it is printed (`max_reach_mm` in `./robot spec`); a tool that reaches more than about
  240 mm below the wrist flange touches the box.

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
