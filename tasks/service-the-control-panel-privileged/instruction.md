# Control panel service: fuse, battery, switches, plug and reset

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the control unit: open its lid, replace the blown fuse and the dead coin cell, set the address switches to the
lid's label, plug the connector in, restart the controller with its reset button, then close the lid and screw it down
again.

The robot stands on an electronics service bench (Isaac Sim 5.1, PhysX: real contacts, gravity on). A machine's control
unit, a low light-grey steel enclosure, is fixed on the bench in front of it.

- **The lid** lies flush in the enclosure's rim, with little side play: it has no edge to grip. Two slotted screws hold
  it, one in an open notch at the middle of each short side, their heads just below the lid's top. Each screw is either
  right-hand (it loosens counter-clockwise seen from above) or left-hand (it loosens clockwise), and nothing visible
  tells which. Both start at their seat: turned the tightening way a screw does not move at all; turned the loosening
  way it turns against a friction torque. The lid comes free once both screws are loosened by at least one full turn
  (360°); it is held again when it is back on its seat and both screws are back at theirs. The screws stay in the
  enclosure. The lid is smooth sheet metal except for a paper label; a vacuum cup does not seal where its lip lies on
  paper, and the lid is the only thing here that it can hold. A yellow taped rectangle on the bench is free for the lid.
- **The label** on the lid shows the address: four black squares in a row, one for each address switch. The blue mark is
  at the side of switch 1, the red bar along the ON side: a square next to the red bar means ON, one away from it OFF.
- **The fuse box** (black, left, near the robot) carries three rows of blade fuses, crowded together inside a rim, with
  narrow gaps between the ends of their heads and hardly any between their sides. One is blown: its head is scorched
  black on top. Its socket holds it with a pull-out force you do not know; the good fuses are fixed. A grey card on the
  bench holds three loose spare fuses of three different ratings (the colour of the head is the rating), one of them the
  blown fuse's. The red scrap bin stands beside it.
- **The battery** sits on the green circuit board, in a round holder that is open toward the board's far edge. The
  holder's wall bends inward over the cell's back edge, a spring clip presses on the cell from above, off to one side, and
  the wall has a narrow notch at its back; a tall coil stands close behind the notch. The cells are thin and smooth. The
  old cell (red mark) is pushed out through the open side; past the board's edge lies a small red tray for it. The new
  cell (green mark) lies on the board in front of the holder, off to one side; pushed in, it lifts the clip.
- **The address switches** are four small slide switches in the black module: white knobs in narrow windows, a little
  below its top. The red bar on the module marks their ON side and the blue mark is at switch 1, as on the label. A knob
  pushed past the middle of its travel snaps over to the other end.
- **The connector**, a green terminal plug, stands on the bench. Its socket is at the bottom of a narrow slot between two
  tall blocks, the long side of the plug along the slot. The plug has a groove down one of its broad sides; the socket
  has a key rib on one of its two long walls that fits only this groove. Which wall it is differs from scene to scene.
- **The reset button** sits at the bottom of a deep, narrow hole in the top of the grey module with the white mark. It
  travels 0.6 mm against a spring to a hard stop, which it reaches at 3 N. Held in for 3 s without a break, it restarts
  the controller, but only if at that moment the right spare fuse, the new cell, the address and the connector are all in
  place; otherwise nothing happens, and it can be pressed again later. A green lamp on the module lights when the
  controller has started.
- A black tool station stands next to the bench. The robot starts with its stock fingers (T00). At the station the robot
  gets the stock fingers back (`request_tool T00`) or has one of your designs printed and mounted
  (`request_tool D:<name>`).

Success is judged on the episode:

- **Blown fuse in the scrap bin:** its centre inside the bin's inner footprint and below its rim, its lowest point within
  6 mm of the bin's floor.
- **New fuse seated:** the spare of the blown fuse's rating in the emptied socket: its head's underside within 1.0 mm of
  the socket's axis and within 0.8 mm of the fuse box's top, tilted less than 3°, its width within 5° of the socket's.
- **Old cell in the tray:** its centre inside the red tray beside the circuit board, below the board's top.
- **New cell seated:** its centre within 1.0 mm of the holder's, flat (tilted at most 5°) on the board (within 0.5 mm),
  the clip's pad resting on it (lifted by at least 0.1 mm).
- **Address set:** all four switches as on the label, each knob within 0.8 mm of that end of its 4 mm travel.
- **Connector in:** its lowest corner at least 8 mm below the socket's mouth, its centre within 1.0 mm of the socket's
  axis, tilted less than 3°.
- **Controller started:** the reset button was held at least 0.45 mm in for 3 s without a break while the right spare
  fuse, the new cell, the address and the connector were in place as above.
- **Lid closed:** it was taken off (at some time at least 100 mm from its seat), and at the end it is on its seat: height
  within 0.5 mm, centre within 2.5 mm, tilted less than 1°, turned at most 2° (a half turn does not matter).
- **Screws tight:** after both had been loosened, both are back within 30° of their seat and hold the lid.
- **Nothing broken:** the robot and its tool never press on a switch knob or on the reset button with more than 20 N (the
  push on it, averaged over 1/30 s, as the median over any 0.1 s), and never load a cell with more than 30 N (all their
  contact forces on it added up, so a squeeze counts the forces of both jaws; the highest sum in each 1/30 s, as the
  median over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches a part (lid, fuses, cells, clip, connector), a screw, a switch or the reset button, the vacuum is off,
  and every part is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor. Here and above, a touch counts from 0.08 N (a cell weighs 0.1 N).

What differs from scene to scene: where the enclosure stands and where exactly each station stands in it, how the fuse
box is turned, which fuse is blown and its rating, the order of the spares, the address and the switches' positions at the
start, the place of the label on the lid, the orientation of the screw slots, and where the card, the bin, the connector and
the new cell are. Not reported in either mode: the thread hand of each screw and their friction torque, the blown
fuse's pull-out force, the force of the cell clip, how deep the switch knobs sit and how hard they snap over, the side of
the socket's key rib, and how deep the reset button sits.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on the bench, whose top is at
  z = 0.78. The enclosure stands square to the world axes, its long side along y. Quaternions are (w, x, y, z).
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

- At most 7 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
