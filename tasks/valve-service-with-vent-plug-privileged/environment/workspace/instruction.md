# Valve service: vent plug, gasket and cover

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the valve: open the vent plug at the bottom of the vent pocket, replace the gasket under the valve cover (old
gasket into the scrap bin, new one into its groove), put the cover back and screw it down, then close the vent plug
again.

The robot stands on a valve maintenance bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A blue valve body is bolted to the bench. Its round steel cover lies flush in a recess of the valve top, with very
  little side play: it has no edge to grip, and lifted or lowered tilted it binds on the recess wall. A paper label is
  stuck on its top; a vacuum cup does not seal where its lip lies on paper.
- A boss cast onto the valve body beside the cover has a narrow, deep vent pocket. At its bottom sits the vent plug, a
  hex bolt head on a washer; a narrow inspection slot in the boss wall shows it. The valve is on a vacuum line: while
  the vent plug is closed, the line vacuum holds the cover down. The vent plug is either right-hand (it loosens
  counter-clockwise seen from above) or left-hand (it loosens clockwise), and nothing visible tells which. It starts
  at its seat: turned the tightening way it does not move at all; turned the loosening way it turns against a friction
  torque. Loosened by at least one full turn (360°), it vents the valve.
- Two slotted cheese-head screws hold the cover down. Their heads sit just below the cover top, in two open slots at
  the cover's edge; each has a screwdriver slot across it. Each screw is either right-hand (it loosens counter-clockwise
  seen from above) or left-hand (it loosens clockwise), and nothing visible tells them apart. Both are screwed down to
  their seat: turned the tightening way, a screw does not move at all; turned the loosening way, it turns against a
  friction torque. The cover is free to lift only while the vent plug is open (one full turn or more) and both screws
  have been loosened by at least two full turns (720°); it is held again when it is back on its seat and both screws have been turned back the tightening way to
  their seat. The screws stay in the valve (they are not taken out).
- Under the cover, the old gasket (a black flat rubber ring) lies in a groove in the cover's seat face, its top a
  little below the seat face. At one point a removal notch cuts through the groove's outer wall and runs deeper than
  the groove. The old gasket is not stuck: hooked under its outer edge at the notch and lifted, it comes out.
- The new gasket (green, the same size) lies on three pins in a grey parts tray. A red scrap bin stands on the bench.
- A grey tool-station cabinet with a black box on top (green rim stripes) stands next to the bench. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one
  of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Old gasket in the scrap bin:** its centre inside the bin's inner footprint, below the bin's rim.
- **New gasket seated:** in the groove, its axis within 0.4 mm of the groove axis, lying on the groove floor (within
  0.4 mm), tilted less than 1.5°.
- **Cover closed:** on its seat (within 0.4 mm), its axis within 1 mm of the valve's, tilted less than 1°, its slots
  over the screws (its yaw within 5° of the valve's, modulo 180°).
- **Screws tight:** both turned back to within 30° of their seat after having been loosened (the cover held again).
- **Vent plug opened and closed:** at some time it was loosened by at least one full turn (360°), and at the end it is
  back within 30° of its seat.
- **Vent pocket undamaged:** the robot and its tool never press on the vent boss (rim, pocket wall, slot) with more than
  150 N (the push on it, averaged over 1/30 s, as the median over any 0.1 s). The pocket floor and the washer do not count.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches a part or the vent plug, the vacuum is off, and the cover and the new gasket are still (speed below 1 cm/s, angular
  speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

A touch counts from 0.5 N, on a gasket from 0.05 N (about its weight).

At the start the cover is closed, the vent pocket is undamaged and nothing has been dropped; the other conditions do not hold.

What differs from scene to scene: where the valve, the tray and the bin stand and how the valve is turned, the
orientation of the screw slots and of the vent plug's head, the depth of the vent pocket, the friction torques, the
depth of the gasket groove, the spot of the paper label on the cover, and the thread hand of the vent plug and of each
screw. The friction torques and the thread hands are hidden: they are not reported in either mode. The label spot is not
reported either, but the label can be seen.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1200 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
