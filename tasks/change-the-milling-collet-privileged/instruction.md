# Milling spindle: broken cutter, collet and new cutter at a set height

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change the collet and the broken cutter of the milling spindle: lock the spindle, undo the collet nut, put the stub of the
broken cutter, the old collet and the steel chip under it into the scrap bin, seat the new collet on the spindle's key, set
the new cutter 25 mm above the collet's face, tighten the nut again and unlock the spindle.

The robot stands on a workshop bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- The spindle of a small milling machine stands in a grey-blue bench fixture, its nose upwards, inside a fixed yellow guard
  ring that is higher than anything on the nose: nothing there can be reached from the side.
- The spindle turns easily in its bearings. A lock button (red) sits at the bottom of a narrow, deep hole in the round boss
  beside the fixture block (red tag next to it). Pushed down against its spring far enough, the button clicks and the
  spindle is locked; the button then stays a little lower than before. Pushed until it clicks once more (after it has come
  back up), it unlocks the spindle. While the spindle is not locked it simply turns with the nut.
- The collet nut lies on the spindle's face: a round steel nut without flats, with a round hole in the middle and four
  short slots in its top face that are closed at both ends. It has a right-hand thread and is tight: it breaks loose
  counter-clockwise (seen from above) at a torque you have to find, then turns easily, and is off its thread after one and
  a half turns. Only then can it be lifted; there is a green mat to lay it on. Laid flat on the spindle's face again and
  turned clockwise, it catches its thread, which draws it to the middle, and it stops at its seat after about one and a
  half turns.
- Under the nut sits the old collet (brown): a slit steel sleeve whose face is flush with the spindle's face. Its rim
  surrounds a round counterbore, and in the middle of that stands the stub of the broken cutter: 8 mm across, its top
  level with the collet's face, only 5 mm of it above the counterbore's floor. The stub is stuck and comes out straight
  up. With the stub out, the collet's bore is open; a little way below the counterbore it has a groove all round. The old collet is stuck in the
  spindle too. There is nothing on its outside to hold; pulled straight up hard enough it comes out.
- A blue steel chip lies on the ledge at the bottom of the spindle's bore, 45 mm below the spindle's face, under the old
  collet. A new collet pushed onto it would not reach its seat.
- The new collet (bright steel, the same diameters as the old one, a little longer) stands upright in a collar on a grey
  tray. It has one slit along its whole outside. A red key in the wall of the spindle's bore has to go into that slit; a
  red mark on the spindle's face shows on which side of the bore the key is. The new collet drops in freely at first; for
  the last 12 mm it is a tight fit and has to be pressed down until its lower end stands on the ledge. Its face is then
  flush with the spindle's face.
- A blue rack holds four cutters, their fluted heads up. The new one has a gold head; the three with grey heads belong to
  other jobs and must not be touched. A cutter has a smooth 8 mm shank and a wider, sharp fluted head. There is no stop in
  the collet's bore: once the collet is seated, the cutter stays in it where it is put, held by a light friction.
- A red scrap bin stands on the bench. A grey tool-station cabinet with a black box on top (orange rim stripes) stands next
  to the bench. The robot starts with its stock fingers (T00). At the station the robot gets the stock fingers back
  (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`). No object here can be
  held by a vacuum cup.

Success is judged on the episode:

- **Scrap in the bin:** the centres of the stub, the old collet and the chip inside the bin's inner footprint, below the bin's
  rim.
- **New collet seated:** its lower end within 0.3 mm of the ledge, its axis within 1 mm of the spindle's, tilted less than 1°,
  its slit over the key (within 10°).
- **New cutter at its height:** its top stands 25 mm (± 0.5 mm) above the new collet's face and within 1.5 mm of the spindle's
  axis; it is tilted less than 1.5°.
- **Nut tight:** the nut was off its thread, and at the end it is on its thread again, within 20° of its seat, its underside
  within 0.5 mm of the spindle's face.
- **Spindle free:** the spindle was locked at some time, and at the end it is unlocked.
- **Nothing overloaded** (at any time in the episode; each force averaged over 1/30 s, as the median over any 0.1 s): the
  robot and its tools never press on the lock button with more than 60 N (the push on it) and never push or pull the new
  collet along its axis with more than 120 N (friction counts); neither they nor the nut nor the guard ring touch the
  fluted head of the new cutter with more than 5 N (the forces at all contacts, so of both jaws, add up).
- **Other cutters untouched:** nothing touches the three grey cutters with more than 0.5 N (averaged over 1/30 s).
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool
  touches a part (nut, stub, collets, chip, new cutter), no vacuum holds one, and the nut, the new collet and the new cutter
  are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

The order of the steps is not judged, but partial progress is counted in the order of the first paragraph.

What differs from scene to scene: where the fixture, the tray, the rack and the bin stand and how the fixture is turned, the
directions of the key, of the new collet's slit and of the nut's slots, which place in the rack holds the new cutter, where the
chip lies on the ledge and how it is turned, and the forces. The force at which the button clicks, the nut's break-away torque,
the forces that pull the stub and the old collet out and press the new collet in, and the friction that holds the cutter are
hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the bench top is at z = 0.800; the robot base is at (0, 0, 0.812),
  on a 12 mm plate. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below
  the flange; they open to 80 mm.
- The jaws act like springs (`set_jaws`) and cannot be commanded below 0, so a thin part is held with little force: closed
  all the way on an 8 mm part, each jaw pushes with about 24 N, not with the tool's grip limit.
- One simulated second takes about 2 to 5 s of wall time: the wall clock can run out before the simulated time does.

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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2300 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
