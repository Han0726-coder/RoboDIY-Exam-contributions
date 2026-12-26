# Thaw the frozen cells: dewar, cryo tube, warm medium and dish

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Get the frozen cells ready for plating: move the red-lidded cryo tube from the dewar into the thaw block and open its lid
there, close the dewar again, stand the middle flask of warm medium on the cork mat, and lay the petri dish's lid beside
the dish.

The robot stands on a riser plate on a laboratory bench (Isaac Sim 5.1, PhysX: real contacts, gravity on). On the bench
round it:

- **The dewar:** a round aluminium vessel with a dark collar; it does not move. A heavy blue stopper sits flush in the
  collar, wider than the stock fingers open. In the middle of its top is a T-slot, 12 x 30 mm (a white mark shows one
  end of its long direction): under the 4 mm top plate it widens to a round chamber, 34 mm across and 9 mm deep. A seal
  holds the stopper until it has been pulled 20 mm up; put back, it lies loose in the collar. Beside the dewar lies a
  black rubber mat, a place for the stopper. How heavy the stopper is and how hard its seal holds are not reported.
- **The cryo tubes:** deep in the dewar, about 100 mm below its rim, three small snap-lid tubes stand in the wells of a
  metal insert. Two have blue lids and do not move; the one with the **red lid** is yours. A tube is 9 mm across, its rim
  and its lid 12 mm; standing in a well, its neck is clear of the metal for 10 mm under the rim. Frost holds the red-lidded
  tube until it is pulled up harder than the frost holds (not reported).
- **The thaw block:** a metal block with tubes in rows of four, white lids, all but one of its wells full; those tubes do
  not move. Along a row (world x) 4 mm are free between the rims, between the rows (world y) 8 mm. The free well is in the
  column farthest from the robot. A tube that stands in it, seated and still, sits snugly: it comes out again only when
  it is pulled up with about 20 N.
- **The tube's lid:** closed on the rim, hinged on one side; on the other side a thin tab (5 mm wide, 3 mm long,
  0.8 mm thick) sticks out. The lids of the block's tubes have their tabs toward the robot (-x). The latch lets go when the
  tab is pushed up hard enough (not reported), once and for good; then the lid swings on its hinge to a stop at 110°, and
  past upright it stays open.
- **The water bath:** a covered steel tank; it does not move. Under the cover stand three flasks of red medium in spring
  clamps, side by side, on the tank's floor. The water is 50 mm deep and drawn opaque: it hides the lower ends of the
  flasks. The cover has one rectangular opening, over the middle flask. The middle flask's clamp holds it
  until it is pulled up harder than the clamp holds (not reported); the other two do not move. Beside the bath lies a round
  cork mat.
- **The petri dish:** a glass dish with agar, loose on a blue silicone mat. Its flat glass lid is wider than the stock
  fingers open, and condensation sticks it to the dish: pulled straight up it holds on harder than the dish weighs; turned
  on the dish by about 2°, or slid on it by half a millimetre, it lets go; a light press does not free it, a hard one can slide it. How hard it sticks,
  pulled or turned, is not reported.
- **The tool station:** a cabinet with brush seals, striped in orange, beside the bench. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm). A design
  can be a suction cup (see the printer's documentation): of all the parts only the petri dish's lid is smooth enough for
  a cup to seal on; the stopper is rough, the tubes are frosted, the flask is wet and round.

Success is judged on the episode. At the end:

- **Dewar closed:** the stopper's top is within 2 mm of the collar's top, its middle within 4 mm of the dewar's axis,
  tilted at most 2°.
- **Tube in the thaw block:** the red-lidded tube's axis is within 2 mm of the free well's, its bottom within 2 mm of the
  height at which it stands on the well's floor, tilted at most 5°.
- **Tube open:** its latch let go while the tube stood in the free well (as above), and its lid is open more than 90°.
- **Flask on the cork mat:** its base is within 1 mm of the mat's top and its middle within 25 mm of the mat's middle,
  tilted at most 3°.
- **Dish open:** the petri dish's lid lies on the bench beside the dish: its middle at least 95 mm from the dish's middle,
  its lowest point at most 3 mm above the bench. The dish is within 15 mm of where it stood, tilted at most 5°.

And over the whole episode:

- **Dish stays down:** the dish never comes more than 2 mm off its mat.
- **Flask never tipped:** the middle flask never tilts more than 20°.
- **Neighbours left alone:** the robot and its tools never push on the tubes and flasks that stay with more than 15 N (the
  push on each of them, averaged over 1/30 s, all added up, as the median over any 0.1 s). Jaws opened against tubes on both
  sides push on both: the two pushes add up here, but cancel in the wrist sensor.
- **Nothing dropped:** the stopper, the red-lidded tube, the flask and the dish never touch the bench or the floor; the
  dish's lid never touches the floor. Here and below a touch counts from 0.5 N, on the light tube with its lid from 0.3 N, on
  the dish's lid from 0.2 N.
- **Released and still:** for at least the last 1 s of the episode all the parts are in their places, nothing of the robot
  or its tool touches any of them, and each moves at most 1 mm.

You may do the jobs in any order the scene allows.

What differs from scene to scene: where everything stands on the bench (by a centimetre or so), which way the stopper's
slot points, how the three tubes stand round in the dewar, which of them has the red lid and which way its tab points,
which well of the thaw block is free. Hidden, not reported in either mode: the stopper's weight and seal, how hard the
frost, the tube lid's latch and the flask's clamp hold, how hard the petri dish's lid sticks.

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
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed
  on something wider than the commanded opening they push with a force that grows with the difference (about 3 N on each
  side per millimetre), up to the tool's force limit; stopped by something while opening, they push outward the same way.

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
