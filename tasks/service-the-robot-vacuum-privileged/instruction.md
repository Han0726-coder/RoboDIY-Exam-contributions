# Robot vacuum service: brush guard, roller, hair ring and front wheel

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the robot vacuum: take the ring of hair off its brush roller and the pebble out of its front wheel's socket, both into
the bin, and put the wheel, the roller and the brush guard back.

The robot stands on a riser plate on a table at home (Isaac Sim 5.1, PhysX: real contacts, gravity on). On the table round it:

- **The vacuum:** a round robot vacuum cleaner lies on its back in a low stand, its underside up. It does not move.
- **The brush guard:** an orange plate with a rib on its middle and two narrow windows, let into the underside over the brush.
  Two spring latches hold it, 100 mm apart, one on each side of the rib: each is a blue button at the bottom of a slot (7 x 14
  mm) in a small orange tower. Only while both buttons are pushed down far enough at the same time does the guard let go; it
  then springs up by a few millimetres and can be lifted straight off. Soon after that point the buttons reach a hard stop,
  and pressing on against it forces them. How hard they push back is not reported.
- **The brush roller:** under the guard, in a bed with only 2 mm of room beside the green bristles. The bristles are soft and
  must not be squeezed; the only firm places to hold it are the two bare white collars, one at each end of the bristles.
  One end of the roller is a square that sits in the square socket of the drive (the black hub at the end of the bed nearer to the robot),
  the other end is a round shaft that lies in an open cradle. The roller comes up only after it has been slid along the bed out of the
  drive, away from the robot, and it goes in again only with its square turned to the socket's. The drive does not turn. Stripping the hair releases twist in the shaft, so the square shifts relative to the collars.
  Its new angle is hidden in both modes. A mismatched square stops at the mouth. Feel the axial reaction at the wrist and
  watch whether the roller advances. Back off before turning it and trying again. In line, it slides in with a gentle 2–5 N push.
- **The ring of hair:** a tight brown ring wound round the bare shaft end of the roller, with a gap of 4.6 mm between it and the
  collar. It grips the shaft until it is pushed or pulled along the shaft harder than it holds, which is not reported; then it slides.
  It must be pushed on both sides of the shaft: on one side only it cants and jams.
- **The front wheel:** a dark square unit with a pair of grey wheels, flush with the underside, in a socket with 2 mm of gap all round.
  Nothing sticks out to grip. Between the two wheels a steel axle bridge crosses the unit, with a pocket on either side of it; the
  bridge is open underneath. The unit is snapped in: it comes out only when it is pulled harder than the snap holds, which is
  not reported, and it clicks in again when it is pressed home. Its old plastic hooks flex first. Pull equally at both sides of
  the axle bridge at once. Lift slowly and watch the two edges rise together. A difference in height or a rising wrist torque
  warns of tilt. Lower it and recenter while the hooks are intact.
- **The pebble:** a small stone at the bottom of the narrow well under the wheel, about 40 mm below the underside.
- **The roller stand:** a wooden stand beside the vacuum with two V-blocks for the roller. The thinner one fits the groove between the
  roller's square end and its collar and keeps the roller from sliding; two cheeks stand close beside the ring of hair. Under
  the end of the shaft stands the red bin.
- **The mat:** a blue felt mat, a place for the guard and the wheel meanwhile.
- **The tool station:** a black box beside the table. The robot starts with its stock fingers (T00). At the station the robot gets the
  stock fingers back (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`). A tool must
  pass through the station's opening (250 x 150 mm). No part is smooth enough for a suction cup.

Success is judged on the episode. At the end:

- **Guard on:** it lies in its recess, within 0.8 mm of its seat's height, its middle within 2 mm of its place, tilted at most
  1.5°, and both latches have clicked: when the guard is pushed down against their springs to within 0.4 mm of its seat, they catch and hold it.
- **Roller in the drive:** it lies in its bed with its square end at least 5 mm deep in the drive's socket (8.5 mm when it is all the
  way in), its axis within 1.5 mm of its place and tilted at most 2°.
- **Wheel clicked in:** the unit is in its socket, its top within 0.8 mm of the underside, its middle within 3 mm of its place,
  tilted at most 2°, and it has clicked: pressed home against its spring to within 0.4 mm, it catches. The wheel and the guard are
  the same after half a turn: either way round counts.
- **Hair ring and pebble in the bin:** the middle of each is inside the bin, at most 30 mm above its floor.

And over the whole episode:

- **Latches not forced:** the robot never pushes on either latch button with more than 60 N. What counts is the smaller of the
  contact force on the button and the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median
  over any 0.1 s, at any time in the episode.
- **Bristles not squeezed:** the robot never presses on the bristles with more than 15 N (all its contacts on them
  together, so the forces of both jaws add up; median over any 0.1 s).
- **Wheel hooks intact:** more than 2.5° of tilt from the socket while snapped in permanently breaks a hook. On return,
  the same tilt breaks a hook when the downward push exceeds 10 N. This applies as soon as the wheel centre is over the opening
  and its lowest edge reaches the rim (within the 0.3 mm contact skin). The push
  is the net vertical contact force from the hand and its tool, both jaws included, measured as a median over 0.1 s.
- **Drive socket intact:** pushing the square against the socket out of line with more than 12 N along the bed permanently
  rounds the socket. Out of line means the square shank at the tip would overlap a flat of the straight bore. The force
  is the net contact push along the bed from the square onto the socket during interference, as a median over 0.1 s.
  Both force medians use three consecutive 1/30 s samples. Either kind of damage fails the run. Service stages still count.
- **Nothing dropped:** no part touches the floor. Parts may be put down on the table.
- **Released and still:** for at least the last 1 s of the episode all of this holds, nothing of the robot or its tool touches a
  part, and every part is still (below 10 mm/s and 0.1 rad/s).

You may do the jobs in any order the scene allows. Partial progress counts the wheel as put back only once the pebble is in the
bin, the roller only once the ring of hair is in the bin, and the guard only after the roller.

What differs from scene to scene: where the vacuum, the stand with the bin and the mat are and how they are turned (by a centimetre or
so and a few degrees), the fixed socket angle, the amount and direction of shaft twist released as the hair clears, and where the pebble lies in the well. Hidden, not reported in
either mode: how hard the latches push back, how hard the hair grips the shaft, how hard the wheel's snap holds, how hard the
wheel and the guard must be pressed until they click.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the table top (z =
  0.80); +x points forward from the robot, +y to its left. Quaternions are (w, x, y, z).
- The brush lies roughly along world x, the drive at its end nearer to the robot.
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x. At `yaw_deg = ψ` a tool's x axis (for a finger tool, across the finger's width) points
  along world (cos ψ, sin ψ, 0) and a flange tool's y axis along world (sin ψ, -cos ψ, 0). `tilt_deg` tilts the tool axis
  about the jaw axis. A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
