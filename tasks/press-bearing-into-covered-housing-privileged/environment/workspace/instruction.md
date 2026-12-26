# Bearing housing service: cover off, bearing in, cover on

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the cover off the bearing housing, press the new bearing into the housing bore, then put the cover back and screw
it down.

The robot stands on an assembly bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A black press fixture plate on the bench carries a grey cast-iron bearing housing, bolted down: it does not move. A
  raised rim round its top forms a recess; in it a steel cover closes the bore. The cover lies flush with the rim top,
  with very little side play, so nothing can get under its edge; lifted or lowered tilted, it binds in the recess. A
  paper label is stuck on the cover's top; a vacuum cup does not seal where its lip lies on paper.
- Two slotted cheese-head screws hold the cover down. Their heads sit just below the cover top, in two open slots at
  the cover's edge; each has a screwdriver slot across it. Each screw is either right-hand (it loosens counter-clockwise
  seen from above) or left-hand (it loosens clockwise), and nothing visible tells them apart. Both are screwed down to
  their seat: turned the tightening way, a screw does not move at all; turned the loosening way, it turns against a
  friction torque. The cover is free to lift only after both screws have been loosened by at least two full turns
  (720°); it is held again once it is seated and both screws are turned back to their seat. The screws stay in the
  housing.
- Under the cover is the bore the bearing goes into, down to a shoulder inside it; a smaller hole continues below the
  shoulder. The bore is made for a press fit: spring-loaded shoes in its wall grip the bearing's outer ring (like a
  tolerance ring), so the bearing does not drop all the way in and has to be pressed down to the shoulder. The chamfered
  mouth and a short plain lead-in at the top let it in freely. The bore is lightly oiled.
- A blue parts tray holds the bearing, lying flat in a round pocket that fits it closely; its top face is just below
  the top of the tray. The bearing is a 6204 deep-groove ball bearing (steel, with black shields between the inner and
  the outer ring), the same part in every scene. Either side may be up. A vacuum cup does not seal on
  it (recessed shields, open bore).
- A grey tool-station cabinet with a black box on top (orange rim stripes) stands next to the bench. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Bearing seated:** at the end, its lower face is within 0.3 mm of the bore shoulder, its axis within 0.5 mm of the
  bore axis, and its tilt below 0.5°.
- **No brinelling:** like a real bearing, it must not be pressed through its balls. The axial force that the robot or a
  tool puts on the bearing, directly or through the cover, within 16 mm of its axis (the inner ring and the inner part of
  the shields: pressing on its face, and pushing it by friction in its bore) must never exceed 40 N, averaged over any
  1/30 s window (short blows count by their impulse). Force on the outer ring (16 mm or more from the axis) is not limited.
- **Cover closed:** on its seat within 0.4 mm, its axis within 1 mm of the housing's, tilted less than 1°, its slots
  over the screws (yaw within 5.5°, modulo 180°).
- **Screws tight:** both turned back to within 30° of their seat after having been loosened (the cover held again).
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches the bearing or the cover (a touch counts from 0.5 N), no vacuum holds one, and both are still (speed
  below 1 cm/s, angular speed below 0.1 rad/s).
- **Never dropped:** neither the bearing nor the cover ever touches the floor.

At the start the cover is closed, but the screws have not been loosened yet and the bearing lies in its tray.

What differs from scene to scene: where the housing and the tray stand on the bench, the bearing's rotation about its
axis, the cover's rotation and the orientation of the screw slots, the force needed to press the bearing in, the depth
of the shoulder in the bore, the screws' friction torque, the spot of the paper label, and each screw's thread hand.
The press force, the shoulder depth, the friction torque and the thread hands are hidden: they are not reported in either
mode. Nor is the label spot, but the cameras show it.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.872), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and
  reach 112 mm below the flange; they open to 80 mm. A finger tool's jaw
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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
