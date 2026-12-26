# Breakfast tray: toast, tea, egg and juice

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Make the breakfast tray ready: take the infuser out of the teapot and put the lid back on, put the toast on the plate,
the brown egg in the egg cup and the teaspoon on the tray, and open the juice bottle, its cap in the bin.

The robot stands on a riser plate on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on). On the counter
round it, from the tool station's side round to the other (the carafe stands between the teapot and the toaster):

- **The tray:** a wooden tray with a low rim. On it a white plate with a blue rim, a small blue egg cup and the cup place
  (a dark cork disc let into the wood). Nothing on the tray moves.
- **The juice bottle:** an orange bottle in a wooden holder; it does not move. On its mouth a red crown cap, a disc with a
  skirt crimped round the mouth that flares out at its lower edge. Its paint is glossy (friction coefficient 0.15). Under
  the flare a slot 6 mm high is left above a glass collar round the neck. The neck is 25 mm across; hidden under the cap,
  the mouth ends in a bead 27 mm across. The crimp lets go only of a pull straight up, above a force that is not
  reported; tilting or turning the cap does not loosen it. Next to it stands an open grey bin.
- **The egg box:** an open grey box with six eggs in two rows of three, each on a seat in its cup, with posts between the
  cups almost as tall as the eggs. One egg is brown; the five white ones do not move. The eggs stand 8 mm apart at their
  widest, half way up, and are wet (friction 0.15, combined as the lower of the two materials'). The brown egg's shell
  cracks if it is squeezed too hard (the force of the robot and its tool on it: the forces of both jaws add up); how hard
  is not reported.
- **The teapot:** a white teapot with blue bands; it does not move. A flat lid without a knob lies on its rim, wider than
  the stock fingers open, with a small level patch in the middle; steam holds it down until it is pulled harder than the
  steam holds. In the pot, on the bottom, stands a steel mesh tea infuser with a small upright wire loop on top (14 mm
  across inside, 2 mm wire). The wet leaves stick it down until it is pulled up harder than they hold. Neither force is
  reported. Beside the pot lie a round cork rest, a place for the lid while it is off, and a blue drip bowl.
- **The toaster:** a two-slot toaster; it does not move. In its slot nearer the robot stands a slice of toast that
  did not pop up, well below the toaster's top, with 7 mm free either side of it. The guard wires hold it until it is
  pulled up harder than they hold; how hard is not reported.
- **The carafe:** a glass carafe full of water (2 kg with the water), free on the counter, with a narrow neck. Tipped
  more than 10° it spills. A steel teaspoon (140 mm long, its handle 2.5 mm thick and 7 to 11 mm wide) lies inside, its
  bowl on the bottom, its handle leaning against the wall some way.
- **The tool station:** a cabinet with brush seals, striped in orange, beside the counter. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).
  A design can be a suction cup (see
  the printer's documentation): of all the parts only the teapot's lid is smooth and level enough for a cup to seal on.

Success is judged on the episode. At the end:

- **Infuser in the drip bowl:** it stands out of the teapot in the blue bowl: its middle within 35 mm of the bowl's
  centre, its lowest point at most 5 mm above the bowl's floor, tilted at most 15°.
- **Lid on the teapot:** its underside is within 1 mm of the teapot's rim, tilted at most 1.5°, its middle within 4 mm of
  the teapot's axis.
- **Toast on the plate:** the slice is out of the toaster and touches the plate, its middle within 50 mm of the plate's
  centre, its lowest point at most 3 mm above the plate's floor.
- **Egg in the egg cup:** the brown egg's middle is within 10 mm of the cup's axis, its underside within 6 mm of the
  height of the cup's seat (25 mm above the tray's floor), tilted less than 30°.
- **Cap in the bin:** the crimp has let go and the cap's middle is within 50 mm of the bin's middle along x and along y,
  at most 45 mm above the bin's floor.
- **Spoon on the tray:** the spoon is out of the carafe, its centre of mass over the tray inside the rim (within 140 mm of
  the tray's middle along x, 210 mm along y) and at most 25 mm above the tray's floor.

And over the whole episode:

- **Egg not cracked:** the force of the robot and its tool on the brown egg (all contacts together, so the forces of both
  jaws add up; as a median over any 0.1 s) never exceeds what its shell takes.
- **Not spilled:** the carafe never tips beyond 10° and ends within 30 mm of where it stood.
- **Nothing dropped:** the lid, the infuser, the slice, the brown egg, the cap and the spoon never touch the counter or
  the floor. A touch counts from 0.1 N, a little less than the weight of the cap.
- **Released and still:** for at least the last 1 s of the episode all the parts are in their places, nothing of the robot
  or its tool touches any of them (from 0.1 N), and each moves at most 2 mm.

You may do the jobs in any order the scene allows.

What differs from scene to scene: where everything stands on the counter (by a centimetre or so), where the infuser stands
on the pot's bottom and which way its loop faces, where the slice stands along its slot, which egg is brown. Hidden, not
reported in either mode: how hard the steam, the wet leaves, the guard wires and the crimp hold and how hard the brown egg
can be squeezed. Which way the spoon leans in the carafe also differs; look through the glass.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is
  fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- A move without `--stop` whose straight line would take the hand within 0.20 m of the robot's base axis goes round it,
  if the tool touches nothing but the part it holds and is above all the fixtures (the reply then has a `note`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit; stopped by something while opening, they push outward the same way.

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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
