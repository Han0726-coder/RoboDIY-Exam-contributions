# Microscope preparation: vial, coverslip, slide and stage

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Prepare the marked slide for viewing: take it out of the staining dish, lay a coverslip on it, put it under the
microscope's stage clips, open the oil vial, and close the dish again.

The robot stands on a microscopy lab's bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A flat, blue enamel staining dish is clamped to the bench. Its white lid has a smooth, flat top, no handle, and a skirt
  that hangs outside the dish's wall; it is wider than the stock fingers open, both ways. It sticks on the dish's rim: it
  comes off only when pulled up hard enough. A blue-green mat beside the dish is a place to put it.
- In the dish, five microscope slides stand on their long edges in the slots of a narrow rack, close together. Each
  has a label field at one end; the marked slide's is orange, the others' are white. The marked slide is never an outer
  one. Each slide carries a stained sample in its middle, on one of its two faces, inside a printed dark blue square
  frame.
- A flat black mounting jig on the bench has a shallow recess, in which one slide fits lying flat.
- A brown vial of immersion oil stands in a tight metal block. Its red cap is smooth and tight; its lower edge stands
  out over the vial's neck, a little above the vial's shoulder. The cap comes off only when pulled up hard enough. A
  white tray stands beside the block.
- A blue magazine holds a stack of four square glass coverslips at the bottom of its well. They are thin and lie loose
  on each other. A coverslip is a little smaller than the printed frame. It breaks when it is loaded with more than 4 N.
  Laid on a slide it only rests there: it can slip when the slide is jerked or tilted.
- An upright microscope faces the robot. Its objective hangs close above the middle of the stage, under a wide nosepiece
  and the head. Two sprung clips lie on the stage, their tips toward the robot; a slide pushed in from the front goes under
  them, up to the two small pins of a stop between them.
- A tool-station cabinet with a black box on top (orange rim stripes) stands next to the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode. At the end:

- **Slide at the stop:** the marked slide lies on the stage, its sample side up, its underside within 0.5 mm of the
  stage's top, tilted less than 2°. Its back long edge is within 1 mm of both pins of the stop. Lengthwise its middle is
  within 3 mm of the objective's axis. Both clips press on it, each with more than 0.2 N.
- **Coverslip in the frame:** exactly one coverslip lies on the slide's sample side, flat (its underside within 0.3 mm of
  the slide, tilted less than 1.5° to it), with all four corners inside the printed frame.
- **Spare coverslips:** the other three are still in the magazine's well, within 3 mm of its middle.
- **Cap in the tray:** the middle of the cap is over the tray, its lowest point below the tray's rim.
- **Lid on the dish:** the lid is back on the rim (within 1 mm of its height at the start, tilted less than 1.5°), its
  middle within 3 mm of the dish's.
- **Neighbours in the rack:** the four other slides stand in their slots, each moved by at most 3 mm and turned by at most
  8° since the start.

And during the episode:

- **Slide in the jig:** at some time the marked slide lay flat in the jig's recess, its sample side up (within 0.5 mm of
  the recess's floor, tilted less than 1.5°).
- **Coverslips whole:** no coverslip was ever loaded with more than 4 N (the push on it, averaged over 1/30 s, as the
  median over any 0.1 s). What counts is the push of the robot and its tool, or of any one other thing, whichever is
  largest; if the tool has jaws, the forces of both jaws add up, each at its highest in the 1/30 s.
- **Objective untouched:** nothing ever touches the objective.
- **Nothing dropped:** no part ever touches the floor.
- **Released and still:** for at least the last 1 s of the episode all conditions on the end state hold, the robot and
  its tool touch no part, no vacuum is on, and every part is still (speed below 1 cm/s, angular speed below 0.1 rad/s).

In the last three a touch counts from 0.5 N, or from a part's own weight if that is less.

What differs from scene to scene: where the dish, the mat, the jig, the vial, the tray, the magazine and the microscope
stand and how the dish, the jig and the magazine are turned, which slot the marked slide stands in, which way each slide
faces and at which end its label is, and how high the coverslips lie. Hidden, and reported in neither mode: how hard the
lid sticks, how hard the vial's cap holds, and how hard the stage clips press.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on the bench, whose top is at
  z = 0.80. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads, for
  your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With `yaw_deg = 0` the
  jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist flange.
  The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below
  the flange; they open to 80 mm.
- The tool station's opening is 250 mm (along the jaw axis) by 200 mm.
- A suction seal can also break under a push. If the cup presses on a part that lies on something hard, while the seal
  closes or afterwards, the seal can break at once, most easily with a small cup. `vacuum_holding` shows it only when the
  part has stayed 4 mm behind the hand.
- A guarded move stops late: even at the lowest limit (1 N) and the lowest speed, a coverslip on the cup that is lowered
  onto the slide until the hand stops can already have been pressed with more than 4 N.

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
