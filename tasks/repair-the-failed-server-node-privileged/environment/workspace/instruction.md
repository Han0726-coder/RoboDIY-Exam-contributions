# Server node repair: cable, cover, memory and jumper

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Repair the server node: unplug its blue network cable, take the cover off, replace the failed memory stick (red mark) by
the new one (green mark) and put the failed one into the red bin, move the jumper from pins 1-2 to pins 2-3, then put the
cover back, screw it down and plug the blue cable in again.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- The server node, a flat steel box, lies on the bench in front of the robot and does not move. Its cover, a flat
  light sheet, lies in a shallow recess of the box's rim, about 1 mm deep, with sloped sides and a little more than 1 mm of
  play; the rest of its thickness, not quite 2 mm, stands above the rim. It is far wider than the jaws open and lies flat all
  round: there is nothing to grip, and the heads of its two screws keep it from being pushed off sideways. A paper label is
  stuck on it; a vacuum cup does not seal where its lip lies on paper. Yellow tape on the bench marks a free place for the cover.
- In the node's side wall facing -y is a row of four network ports, each with a patch cable that runs straight out and then
  bends down onto the bench. A cable is solid only up to 50 mm behind the end of its plug's boot, which is its straight part;
  the bend after that is only drawn, and a tool goes through it. One cable is blue (never at an end of the row). Its plug sits
  in its jack behind a tapered boot; the plug's latch is a springy pad on top of the boot, next to the wall. The jack holds the plug until the latch
  is pushed down with at least 3 N, and only while it is; then the plug comes out when it is pulled harder than the jack
  grips it. Pushed all the way in again with nothing pressing on its latch, the plug latches with a click. The boots are
  slippery, the cables are not. Fingers have 8 mm between two cables. A grey cable rest on the bench is a place to lay
  the plug down: on it the plug lies at the height of the ports.
- Two slotted captive screws hold the cover, one at the middle of each long side, in open notches of the cover. Each is
  either right-hand (it loosens counter-clockwise seen from above) or left-hand (clockwise), and nothing visible tells
  which. Both are at their seat: turned the tightening way, a screw does not move at all; turned the loosening way, it
  turns against a friction torque. The screws stay in the node.
- An interlock behind the blue cable's port holds the cover too. The cover is free only when the blue plug is out of its
  jack and both screws have been loosened by at least one full turn (360°). It is held again once it is back in its recess and
  both screws are back at their seat.
- Under the cover, four memory sticks stand side by side in their slots, 10 mm apart. The failed one has a red mark along
  its top edge (never an outer one). At each end of its slot is a white lever with a tab that reaches outward: pushed
  down, the tab turns the lever outward against a spring. The stick is let go only while both levers are open far
  enough at the same time; then it pops up a few millimetres, the levers stay open and it can be drawn straight up.
- The new stick, with a green mark, stands in a blue stand on the bench. It goes into the emptied slot either way round.
  Over its last few millimetres the slot's contacts push back; pressed all the way down, upright (within 2°) and with its
  ends inside the slot's, both levers snap shut and hold it.
- In a narrow lane between a heatsink and a row of capacitors stands a header of three pins in a row along y; pin 1 is the
  one nearest the ports. A yellow jumper cap sits on pins 1 and 2 and grips them.
- A red bin stands on the bench. A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The
  robot starts with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or
  has one of your designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening
  (250 x 150 mm; `./robot spec` says how far it may reach to each side).

Success is judged on the episode:

- **Cable unplugged and plugged in again:** at some time the blue plug is at least 16 mm out of its jack; at the end it is
  latched in it, at most 1.5 mm from its first position. The latch clicks only within 1.0 mm of that position: a plug that
  rests between 1.0 and 1.5 mm is not latched.
- **Cover taken off and closed:** at some time the cover's centre is at least 100 mm to the side of its seated position; at the end it
  is seated: its centre within 2 mm, its height within 0.8 mm, tilted at most 1°, turned at most 2° (modulo 180°).
- **Screws tight:** at the end both are within 30° of their seat and the cover is held again, after having been free.
- **Failed stick in the red bin:** its middle inside the bin's inner footprint, below the bin's rim.
- **New stick latched:** held in the failed stick's slot, its lower edge within 1 mm of a seated stick's height, tilted at
  most 3°.
- **Jumper on pins 2-3:** at some time the cap was lifted at least 6.5 mm above the header's base; at the end its middle is within
  0.5 mm of the point between pins 2 and 3, its bottom within 0.5 mm of the base, turned at most 10° from the header's
  line, tilted at most 5°.
- **Nothing forced:** the robot and its tool never press on either lever of the failed stick's slot with more than 40 N, and
  the blue plug never presses on the floor of its jack with more than 50 N (each the push on it, averaged over 1/30 s, as the
  median over any 0.1 s). The plug tips over the jack's edge like a lever, so the floor carries more than you press from above:
  about 1.5 times a push on the latch, about 5 times a push on the cable 60 mm from the wall. The wall just below the ports
  belongs to the floor: pushing the plug against it counts too.
- **Nothing dropped:** no part ever touches the floor of the bay.
- **Released and still:** for at least the last 1 s of the episode all the conditions on the end hold, nothing of the robot
  or its tool touches a part, no vacuum is on, and every part is still (speed below 1 cm/s, angular speed below 0.2
  rad/s).

A touch counts from 0.5 N, or from the part's own weight if that is less.

What differs from scene to scene: where the node, the cable rest, the stand and the bin are and how the stand is turned,
which port holds the blue cable, the other cables' colours, which stick has failed, where the header stands, how the
screws' slots are turned, the spot of the paper label, each screw's thread hand, the screws' friction torque, how hard the
jack grips the plug, how far the levers must open and how stiff they are, how hard the slot pushes back, and how hard the
jumper cap grips its pins. The label's spot, the thread hands, the torque, the opening angle and the forces are hidden:
they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
