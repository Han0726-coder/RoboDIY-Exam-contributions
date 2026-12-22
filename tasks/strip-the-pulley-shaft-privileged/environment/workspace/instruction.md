# Pulley shaft strip-down: nut, circlip, pulley, key

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Strip the drive shaft (guard cap, circlip, pulley, key) and fit the new key and the new pulley, pressed down to its
seat.

The robot stands at a fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a short drive shaft stands upright in a blue stand that is bolted to the bench. Everything on
  the shaft comes off upwards. From the top:
- A **guard cap**, a round aluminium cup with a deep, narrow well (24 mm across, 36 mm deep) in its top. At the bottom of
  the well sits a 13 mm hex nut (6.5 mm tall) on the shaft's threaded end, which stands up through the nut and ends just
  above it. The nut is captive in the cap: it turns in it but stays with it. It turns only one way, the way that loosens
  it, and resists with a friction torque; its thread may be right- or left-handed. The cap is held until the nut has been
  turned two full turns (720°) the loosening way; then it lifts off with its nut.
- Under the cap, on the pulley's top face, a **circlip** sits in a groove of the shaft: a dark spring-steel ring, 1.2 mm
  thick, with two lugs side by side, each with a 2 mm square hole (6 mm apart). It comes out of the groove once both lugs
  have been spread at least 0.7 mm each from their rest places, against their spring force; let go, they spring back.
- The worn brown **pulley**: a flat rim 64 mm across with a narrower hub boss under it, which goes down into a round
  socket in the stand. Under the rim there is a gap of 10 mm above the socket's wall. The pulley is a press fit on the
  shaft: along the last 10 mm above its seat it moves only against a steady force. Pulleys are oiled and slippery.
- Under the pulley, in the narrow ring between the shaft and the socket's wall (12 mm wide), the old **key** stands
  upright in a pocket of the socket's floor: a steel bar 4 x 8 mm and 13 mm tall, 4.5 mm of it proud. It is lightly held
  in the pocket. The pulley's boss has a slot across its underside that goes over the key.
- Beside the stand: a brass rack with the bright **new key**, standing in a pocket just like the shaft's; the bright
  **new pulley**, the same as the old one, standing on its boss on the bench (a white line on its top and rim marks where
  its slot is; the dark circle on its top marks its hub, 18 mm from the axis); an open blue parts tray; a grey mat.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).

Success is judged on the episode:

- **Old big parts on the mat:** at the end the guard cap and the old pulley are on the grey mat (the middle of each over
  the mat and less than 60 mm above it).
- **Old small parts in the tray:** the circlip and the old key are in the blue tray (the middle of each inside its walls
  and less than 15 mm above its floor).
- **New key in:** it stands in the pocket of the shaft's socket: its foot within 1.5 mm of the pocket's floor and of the
  pocket's middle, leaning less than 10°.
- **New pulley seated:** its underside within 0.5 mm of the socket's floor, its axis within 1 mm of the shaft's, tilted
  less than 1°, its slot over the key (within 6°).
- **Pressed on its hub only:** the new pulley's rim is thin cast metal. The robot must never push on its top face outside
  the hub (more than 18 mm from its axis) with more than 40 N up or down in total, averaged over any 0.1 s.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches any of these parts, and all of them are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

The circlip, the guard cap and the nut do not go back on. None of the placing and fitting conditions holds at the start.

What differs from scene to scene: where the stand, the rack, the new pulley, the tray and the mat are, how the rack and
the new pulley are turned, where round the shaft the key stands and the circlip's lugs point, the nut's rest angle, which
way the nut loosens and how hard it turns, how hard the circlip springs back, how hard the old pulley pulls off and the
new one presses on, and how hard the old key sits. The nut's loosening way and torque and all these forces are hidden:
they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. Each finger of a finger tool has its own position drive: `set_jaws` sets the opening, and closed on
  something wider than the commanded opening the fingers push with a force that grows with the difference, up to the
  tool's force limit; stopped by something while opening, they push outward the same way.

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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up. The robot then holds
  still for 2 s, and the state it ends in is judged.

## Rules

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
