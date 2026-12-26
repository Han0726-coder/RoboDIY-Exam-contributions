# Injection tray: drawer, vial, crimp cap and swab jar

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Lay out the injection tray: take the orange-capped vial out of the drug drawer, pull its crimp cap off into the sharps bin and
stand it open in the tray's vial ring, lay the swab roll from the steel jar in the kidney dish, and leave the jar and the
drawer closed.

The robot stands on a riser plate on a bench in a hospital's medication room (Isaac Sim 5.1, PhysX: real contacts, gravity
on). On the bench round it, nearest the tool station first:

- **The decapping block:** a small dark block that does not move: a base plate with a round mark where the vial stands, a
  stop behind the mark, and above it a steel fork, open toward the robot. A vial slid in from the front, standing on the
  plate, passes with its neck between the fork's two tines; they then lie over its shoulder and keep it down when its cap
  is pulled up. Between the tines and the cap's edge a slot about 7 mm high is left.
- **The sharps bin:** a small open yellow box.
- **The drug cabinet:** a low white cabinet, its front toward the robot, with one mint-green drawer. The drawer's front is
  smooth and flush, without a handle; along its lower edge a lip hangs down, 5 mm thick and open behind, 24 mm above the
  bench. The drawer sticks: it starts to slide only when it is pulled harder than a force that is not reported. In it
  stands a foam box with nine vials in three rows of three, 7 mm apart, with divider pins almost as tall as the vials in
  the corners between them.
- **The vials:** amber glass, 23 mm across, with a shoulder, a narrow neck and a crimped aluminium cap 22 mm across, 81 mm
  tall in all. One has an orange disc on its cap, the others blue or grey ones. The cap's skin is smooth (friction
  coefficient 0.15) and its lower edge is curled in under the vial's mouth. The crimp lets go only of a pull straight up on
  the cap while the fork holds the vial, above a force that is not reported. The glass breaks when the robot and its tool
  push or squeeze a vial too hard (all their contacts on it together); how hard is not reported.
- **The steel jar:** a narrow, deep jar that does not move, 80 mm across outside and 52 mm inside, its floor 167 mm below its
  rim. A flat steel lid without a knob lies in the rim, flush with it. A paper label sticks on one side of the lid. On the
  jar's floor lies one cotton swab roll, 40 mm long and 16 mm thick, tied round its middle with a blue thread that makes a
  waist there (13 mm across, 12 mm long). Beside the jar lies a round teal mat, a place for the lid while it is off.
- **The tray:** a steel tray with a low rim; on it a white ring for the vial and a blue kidney dish. Nothing of it moves.
- **The tool station:** a cabinet with brush seals, striped in orange, beside the bench. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm). A design
  can be a suction cup (see the printer's documentation): of all the parts only the jar's lid is smooth and level enough
  for a cup to seal on, and not where its paper label is.

Success is judged on the episode. At the end:

- **Open vial in the ring:** the orange-capped vial, its cap off, stands in the tray's ring: its axis within 3 mm of the
  ring's, its bottom within 2 mm of the tray's floor, tilted at most 5°.
- **Cap in the sharps bin:** the crimp has let go and the cap's middle is within 45 mm of the bin's middle along x and
  along y, at most 60 mm above the bin's floor.
- **Swab in the kidney dish:** the swab roll's middle is over the dish's floor, at most 20 mm above it.
- **Lid on the jar:** the lid sits in the jar's rim again: its underside within 1 mm of its seat, tilted at most 1.5°, its
  middle within 2.5 mm of the jar's axis.
- **Drawer shut:** it is at most 3 mm open.
- **Other vials in their box:** each of the eight stands in its own cell: within 5 mm of where it stood in the drawer,
  sideways and in height, tilted at most 10°.

And over the whole episode:

- **Glass whole:** the force of the robot and its tool on any one vial (all contacts added up, so the forces of both jaws
  count together; the median over any 0.1 s) never exceeds what the glass takes. Forces on
  the orange cap itself do not count here.
- **Open vial upright:** from the moment the crimp has let go, the vial never tilts more than 20°.
- **Nothing dropped:** the vials, the cap, the lid and the swab roll never touch the bench or the floor. A touch counts from
  0.5 N; of the cap and the swab roll, which weigh only 0.1 N, from 0.05 N.
- **Released and still:** for at least the last 1 s of the episode everything is in its place, nothing of the robot or its
  tool touches any of the parts (the drawer included; the same forces count as a touch), and each moves at most 2 mm.

You may do the jobs in any order the scene allows.

What differs from scene to scene: where everything stands on the bench (by a centimetre or so), a small turn of the
cabinet, which cell the orange-capped vial stands in and the colours of the others, where on the lid the label is. Hidden,
not reported in either mode: how hard the drawer sticks, how hard the crimp holds and what the glass takes. In the standard
mode, how the swab roll lies in the jar can be seen only once the lid is off.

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
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit; stopped by something while opening, they push outward the same way.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
