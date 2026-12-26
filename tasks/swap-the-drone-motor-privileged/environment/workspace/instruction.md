# Drone motor swap: propeller, plug, screws and new motor

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Swap the drone's worn motor for the new one: propeller nut and propeller off, the motor's plug out, both deep screws undone,
the worn motor into the scrap bin, the new motor into its seat, then close everything again.

The robot stands on an electronics service bench (Isaac Sim 5.1, PhysX: real contacts, gravity on). One arm of a large camera
drone is clamped in a blue fixture in front of it, the motor at its end pointing upwards. A brake holds the motor's bell: its
shaft does not turn.

- **The propeller nut** (brass, hexagonal) sits on the propeller's hub; the end of the motor's shaft stands up through it.
  It is either right-hand (it loosens counter-clockwise seen from above) or left-hand (it loosens clockwise): drones have
  both, and nothing visible tells which. It starts at its seat: turned the tightening way it does not move at all; turned the
  loosening way it turns against a friction torque, more than the stock fingers can hold on its flats. After one and a half
  turns (540°) it is off its thread and lies loose on the hub. The blue parts dish is for it. Set down on the hub of a
  propeller that is on, either face down, its thread catches again. A loose nut that was not taken away from the hub catches
  after 30° the tightening way. Then it needs the same turns back to its seat.
- **The propeller** has two thin blades and a smooth, slippery hub. The hub stands on a small shoulder of the shaft, a narrow gap
  above the motor's bell. The propeller sticks on the shaft: it comes off when it is pulled up hard enough. Only the hub
  may be loaded; the blades break easily. It is used again: the grey mat is for it. Its bore has a flat, like the shaft: it goes
  down only with flat on flat. A blue dot on the hub is on the side of the bore's flat, a blue dot on each motor's bell on
  the side of its shaft's flat.
- **The lid** (light grey, with a blue mark near its hinge) lies flush in the top of the arm, over a small bay. It has no edge to grip,
  only two narrow slots near its free edge, on the motor's side. A clip holds it shut; pulled up hard enough at the free edge it
  lets go, and the lid turns up on its hinge and over past upright, where it stays. Pressed down again it clicks shut.
- **The motor's plug** (blue) sits in a socket in the bay. Its leads are not modelled: the plug is a part of its own. A latch holds it: the
  white tab on one of its sides must be pressed (with 3 N or more) all the while it is pulled, and even then the socket grips it
  with some force. Three red capacitors stand close beside its opposite side. The green rest on the bench has a
  hole for the plug. Going back in, the plug slides against friction; home, with its tab free
  and on the side away from the capacitors, it clicks.
- **The two clamp screws** are hex socket screws at the bottom of two narrow, deep wells in the arm, one on each side of the motor. At
  most one of them is left-hand, and nothing visible tells which. Both start at their seat and turn like the nut. They stay in
  the arm. The arm's clamp lets go of the motor's base when both are loosened by at least one full turn (360°) and the plug
  is out; it holds the motor again when a motor stands in the seat and both screws are back at their seat.
- **The worn motor** (red ring) stands in a round seat in the arm, with little room round it. When the clamp is open only its magnets hold it
  down: it comes out when it is pulled up hard enough. Its base ring, down in the seat, is firm and overhangs its foot a little.
  Its bell and its shaft must not be gripped or pressed: that ruins the bearing and the magnets. The red scrap bin is for it.
- **The new motor** (green ring) stands on a white plate on the bench, turned some way. Its base has a flat; the seat has the
  same flat at its bottom, on the side of the white line on the arm. A white line on each motor's bell points to its flat.
- A black tool station stands next to the bench. The robot starts with its stock fingers (T00). At the station the robot gets the
  stock fingers back (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`). No
  object here can be held by a vacuum cup.

Success is judged on the episode:

- **Worn motor in the scrap bin:** its middle inside the bin's inner footprint and below its rim.
- **New motor seated:** its underside within 0.3 mm of the seat, its axis within 0.5 mm of the seat's, tilted at most 1°, its
  flat within 5° of the seat's.
- **Screws tight:** both back within 30° of their seat, the clamp holding the new motor.
- **Plug clicked in:** pushed home (within 1 mm), its latch closed.
- **Lid shut:** its clip closed.
- **Propeller on:** its hub within 0.5 mm of the new motor's shoulder, its axis within 1 mm of the seat's, tilted at most 1.5°, its
  blue dot up.
- **Nut tight:** on its thread, within 30° of its seat.
- **Nothing damaged**, at any time in the episode: the robot and its tool never press on the bells and shafts of the motors with more
  than 40 N in all, nor on the propeller's blades (further than 13 mm from its axis) with more than 5 N, averaged over any
  0.1 s (the forces of both jaws add up; a knock of a single 1/30 s does not count); as long as the propeller has not come off its shaft, they never push up under the
  blades with more than 10 N, however briefly; they never press on the capacitors with more than 5 N, nor on the drone's arm (its
  top, the seat, the wells, the bay and its socket) with more than 150 N (for both: the push, averaged over 1/30 s, as the median over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool
  touches a part (nut, propeller, plug, motors), the lid or a screw, and every part is still (speed below 1 cm/s, angular
  speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

What differs from scene to scene: where the drone's arm stands and how it is turned, which way the propeller points and how the
nut and the screws' sockets are turned, how each motor's shaft is turned in its base, how the new motor is turned, and where the dish, the
mat, the plate with the new motor, the plug's rest and the bin are. Hidden (not reported in either mode): the thread hand of the
nut and of each screw, their friction torques, how hard the propeller sticks on its shaft, the force of the lid's clip, how hard
the socket grips the plug and resists it on the way in, and how hard the magnets hold the worn motor.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on the bench, whose top is at
  z = 0.78. The drone's arm runs away from the robot, roughly along world x. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide
  and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they open to 80 mm.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2100 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
