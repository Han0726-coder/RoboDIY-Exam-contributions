# Coolant pump overhaul: bearing, gasket and drain plug

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Overhaul the coolant pump: open the drain plug at the bottom of its pocket, take the cover off, replace the gasket and the
shaft bearing under it (the old ones into the scrap bin), put the cover back and screw it down, then close the drain plug
again.

The robot stands on a pump maintenance bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A teal pump body is bolted to the bench. Its round steel cover lies flush in a recess of the pump's top, with very little
  side play: it has no edge to grip, and lifted or lowered tilted it binds on the recess wall. A paper label is stuck on its
  top; a vacuum cup does not seal where its lip lies on paper.
- A boss cast onto the pump body beside the cover has a narrow, deep pocket. At its bottom sits the drain plug, a hex bolt
  head on a washer; a narrow inspection slot in the boss wall shows it. While the drain plug is closed, the vacuum left in
  the housing holds the cover down. The drain plug is either right-hand (it loosens counter-clockwise seen from above) or
  left-hand (it loosens clockwise), and nothing visible tells which. It starts at its seat: turned the tightening way it does
  not move at all; turned the loosening way it turns against a friction torque. Loosened by at least one full turn (360°),
  it vents the housing.
- Two slotted cheese-head screws hold the cover down. Their heads sit just below the cover top, in two open slots at the
  cover's edge; each has a screwdriver slot across it. Each screw is either right-hand or left-hand, and nothing visible
  tells them apart. Both are screwed down to their seat: turned the tightening way, a screw does not move at all; turned the
  loosening way, it turns against a friction torque. The cover comes free as soon as the drain plug is open (one full turn
  or more) and both screws are loosened by at least two full turns (720°) at the same time; closing the drain plug does not
  hold it again, but both screws turned back to their seat do, once it is back on its seat. The screws stay in the pump.
- Under the cover, the old gasket (a black flat rubber ring) lies in a groove in the cover's seat face, its top a little
  below the seat face. On the side of the drain boss a removal notch cuts through the groove's outer wall and runs deeper
  than the groove; the cameras do not show it. The old gasket is not stuck: hooked under its outer edge at the notch and
  lifted, it comes out.
- Inside the gasket groove is the shaft bore, in line with the cover's axis; the shaft is already out. In it sits the worn
  bearing (rusty brown), its top a little below the seat face: nothing of its outside can be reached, only its own round
  bore is open. It stands on a shoulder; a smaller, deep hole continues below. The bore is made for a press fit:
  spring-loaded shoes in its wall grip a bearing's outer ring (like a tolerance ring). The worn bearing comes out when it is
  pulled straight up hard enough; the new one does not drop in, it has to be pressed down to the shoulder. Only the
  chamfered mouth and a short plain lead-in at the top let a bearing in freely.
- A grey parts tray holds the new gasket (green, the same size as the old one), lying on three pins, and the new bearing
  (bright steel, the same size as the worn one: a 6203 deep-groove ball bearing), lying flat on a hollow stub with a low
  collar round it. A red scrap bin stands on the bench.
- A grey tool-station cabinet with a black box on top (green rim stripes) stands next to the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Old gasket and worn bearing in the scrap bin:** the centre of each inside the bin's inner footprint, below the bin's rim.
- **New bearing seated:** its lower face within 0.3 mm of the bore's shoulder, its axis within 0.5 mm of the bore axis, its
  tilt below 1°. Either face may be down.
- **Inner ring not overloaded:** like a real bearing, the new one must not be pressed through its balls. The net axial force
  that the robot or a tool puts on it within 13.5 mm of its axis (the inner ring and the shields: pressing on its face, and pushing
  it by friction in its bore) must never exceed 40 N, averaged over any 1/30 s. Force on the outer ring is not
  limited.
- **New gasket seated:** in the groove, its axis within 0.4 mm of the groove axis, lying on the groove floor (within 0.4 mm),
  tilted less than 1.5°. Either side may be up.
- **Cover closed:** on its seat (within 0.4 mm), its axis within 1 mm of the pump's, tilted less than 1°, its slots over the
  screws (its yaw within 6° of the pump's, modulo 180°).
- **Screws tight:** both turned back to within 30° of their seat after having been loosened (the cover held again).
- **Drain plug opened and closed:** at some time it was loosened by at least one full turn (360°), and at the end it is back
  within 30° of its seat.
- **Drain pocket undamaged:** the robot and its tool never press on the drain boss (rim, outside, slot, pocket wall and
  floor, and the washer under the plug) with more than 150 N. What counts is the smaller of the net contact force on the boss and
  the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median over any 0.1 s, at any time
  in the episode. Moments in which the tool is jammed on the drain plug (contact force on the plug above 5000 N) do not
  count.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool
  touches a part (cover, gaskets, bearings) or the drain plug, no vacuum holds one, and the cover, the new gasket and the new
  bearing are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

At the start the old gasket and the worn bearing are in the pump, the new ones on the tray, and every fastener is at its seat.
The order is free where the parts leave it free; partial progress counts the steps in the order of the first paragraph (gasket
before bearing when they come out, bearing before gasket when they go in), up to the first one that is missing.

What differs from scene to scene: where the pump, the tray and the bin stand and how the pump is turned, the orientation of
the screw slots and of the drain plug's head, the depth of the drain pocket, the friction torques, the depths of the gasket
groove and of the bearing's shoulder, how hard the press fit holds the worn bearing and resists the new one, the spot of the
paper label on the cover, and the thread hand of the drain plug and of each screw. The friction torques, the groove and
shoulder depths, the pull-out and press forces, the label spot and the thread hands are hidden: no reply states them in
either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a 12 mm riser plate on the bench.
  Quaternions are (w, x, y, z).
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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
