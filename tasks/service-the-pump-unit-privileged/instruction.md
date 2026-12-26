# Pump unit service: vent plug, gasket, circlip, pulley and key

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the pump unit; two jobs are due in one visit. On its valve: open the vent plug, replace the gasket under the cover
(the old gasket into the scrap bin), put the cover back, screw it down and close the vent plug. On its drive shaft: take off
the guard cap, the circlip, the worn pulley and the old key, then fit the new key and the new pulley, pressed down to its
seat.

The robot stands on a maintenance bench in a pump room (Isaac Sim 5.1, PhysX: real contacts, gravity on). In front of it a
grey base plate carries both halves of the unit: the blue valve body in the middle and, to the robot's right, the vertical
drive shaft in its blue stand; an oil drip tray and a hose lie between them.

The valve:

- The valve's round steel **cover** lies flush in a recess of the valve top, with very little side play: it has no edge to
  grip, and lifted or lowered tilted it binds on the recess wall. A paper label is stuck on its top; a vacuum cup does not
  seal where its lip lies on paper.
- A boss cast onto the valve body beside the cover has a narrow, deep vent pocket. At its bottom sits the **vent plug**, a
  13 mm hex bolt head on a washer; a narrow inspection slot in the boss wall shows it. The valve is on a vacuum line: while
  the vent plug is closed, the line vacuum holds the cover down. The plug starts at its seat; loosened by at least one full
  turn (360°), it vents the valve.
- Two slotted **cheese-head screws** hold the cover down. Their heads sit just below the cover top, in two open slots at the
  cover's edge; each has a screwdriver slot across it. They are screwed down to their seat.
- The vent plug and each screw are either right-hand (loosening counter-clockwise seen from above) or left-hand (loosening
  clockwise), and nothing visible tells which. Turned the tightening way at its seat, a fastener does not move at all; turned
  the loosening way, it turns against a friction torque. All three stay in the valve. The cover is free to lift only while the
  vent plug is open (one full turn or more) and both screws have been loosened by at least two full turns (720°); it is held
  again when it is back on its seat and both screws have been turned back the tightening way to their seat.
- Under the cover, the **old gasket** (a black flat rubber ring) lies in a groove in the cover's seat face, its top a little
  below the seat face. At one point a removal notch cuts through the groove's outer wall and runs deeper than the groove. The
  old gasket is not stuck: hooked under its outer edge at the notch and lifted, it comes out.
- The **new gasket** (green, the same size) lies on three pins in a grey tray. A red scrap bin stands on the bench.

The drive shaft (everything on it comes off upwards; from the top):

- A **guard cap**, a round aluminium cup with a deep, narrow well (24 mm across, 36 mm deep) in its top. At the bottom of the
  well sits a 13 mm hex nut (6.5 mm tall) on the shaft's threaded end, which stands up through the nut and ends just above it.
  The nut is captive in the cap: it turns in it but stays with it. It turns only one way, the way that loosens it, and resists
  with a friction torque; its thread may be right- or left-handed. The cap is held until the nut has been turned two full
  turns (720°) the loosening way; then it lifts off with its nut.
- Under the cap, on the pulley's top face, a **circlip** sits in a groove of the shaft: a dark spring-steel ring, 1.2 mm thick,
  with two lugs side by side, each with a 2 mm square hole (6 mm apart). It comes out of the groove once both lugs have been
  spread at least 0.7 mm each from their rest places, against their spring force; let go, they spring back.
- The worn brown **pulley**: a flat rim 64 mm across with a narrower hub boss under it, which goes down into a round socket in
  the stand. Under the rim there is a gap of 10 mm above the socket's wall. The pulley is a press fit on the shaft: along the
  last 10 mm above its seat it moves only against a steady force. Pulleys are oiled and slippery.
- Under the pulley, in the narrow ring between the shaft and the socket's wall (12 mm wide), the old **key** stands upright in
  a pocket of the socket's floor: a steel bar 4 x 8 mm and 13 mm tall, 4.5 mm of it proud. It is lightly held in the pocket.
  The pulley's boss has a slot across its underside that goes over the key.
- Beside the stand: a brass rack with the bright **new key**, standing in a pocket just like the shaft's; the bright **new
  pulley**, the same as the old one, standing on its boss on the bench (a white line on its top and rim marks where its slot
  is; the dark circle on its top marks its hub, 18 mm from the axis); an open blue parts tray; a light grey mat.

A tool station (a black box with green rim stripes on a grey pedestal) stands beside the bench. The robot starts with its
stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).

Success is judged on the episode. The valve, at the end:

- **Old gasket in the scrap bin:** its centre inside the bin's inner footprint, below the bin's rim.
- **New gasket seated:** in the groove, its axis within 0.4 mm of the groove axis, lying on the groove floor (within 0.4 mm),
  tilted less than 1.5°.
- **Cover closed:** on its seat (within 0.4 mm), its axis within 1 mm of the valve's, tilted less than 1°, its slots over the
  screws (its yaw within 5° of the valve's, modulo 180°).
- **Screws tight:** both turned back to within 30° of their seat after having been loosened (the cover held again).
- **Vent plug opened and closed:** at some time it was loosened by at least one full turn (360°), and at the end it is back
  within 30° of its seat.

The drive shaft, at the end:

- **Old big parts on the mat:** the guard cap and the old pulley are on the light grey mat (the middle of each over the mat and
  at most 60 mm above it).
- **Old small parts in the parts tray:** the circlip and the old key are in the blue tray (the middle of each inside its walls
  and at most 15 mm above its floor).
- **New key in:** it stands in the pocket of the shaft's socket: its foot within 1.5 mm of the pocket's floor and of the
  pocket's middle, leaning at most 10°.
- **New pulley seated:** the middle of its underside within 0.8 mm of the socket's floor, its axis within 1 mm of the shaft's,
  tilted at most 2°, its slot over the key (within 15°).

During the whole episode:

- **Pressed on its hub only:** the new pulley's rim is thin cast metal. The robot must never push on its top face outside the
  hub (more than 18 mm from its axis) with more than 40 N up or down in total, averaged over any 0.1 s.
- **Nothing dropped:** no part ever touches the floor.
- **Released and still:** for at least the last 1 s of the episode all the end conditions above hold, nothing of the robot or
  its tool touches a part or the vent plug, no vacuum is on, and all parts are still (speed below 1 cm/s, angular speed below
  0.1 rad/s).

The two jobs may be done in either order; only the count of stages reached follows the order above (the valve's, then the drive
shaft's). The circlip, the guard cap and the nut do not go back on. Except for the closed cover, none of the placing and fitting
conditions holds at the start.

What differs from scene to scene: where the valve, the stand, the trays, the bin, the rack, the new pulley and the mat are; how
the valve, the rack and the new pulley are turned; the orientation of the screw slots, of the vent plug's head and of the nut;
the depth of the vent pocket and of the gasket groove; the spot of the paper label on the cover; where round the shaft the key
stands and the circlip's lugs point; the thread hand of the vent plug, of each screw and of the nut; the friction torques; how
hard the circlip springs back, how hard the old pulley pulls off and the new one presses on, and how hard the old key sits. The
thread hands and all these torques and forces are hidden: they are not reported in either mode. Nor is the label spot, but the
cameras show it.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench top
  (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads, for your
  designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The tool axis points
  straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at
  `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with
  the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist flange. The
  stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they open to 80 mm. Each
  finger of a finger tool has its own position drive: `set_jaws` sets the opening, and closed on something wider than the
  commanded opening the fingers push with a force that grows with the difference, up to the tool's force limit; stopped by
  something while opening, they push outward the same way.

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

- At most 8 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
