# Bicycle hub: lock ring, worn sprockets and spacer

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change the two worn sprockets of the bicycle hub: take the axle cap, the lock ring, both sprockets and the spacer off, fit the
new sprockets with the spacer between them, and put the lock ring and the cap back.

The robot stands at a workbench in a hobby room (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a bicycle's rear hub is clamped upright in a red bench clamp, its splined body pointing up. The larger
  grey sprockets stay on it. The bare axle stands out in the middle. Everything comes off upwards. From the top:
- The **axle cap**, glossy black and 20 mm across, is pushed onto the axle's end and holds on by friction. A slot runs all round it,
  2.5 mm high at its innermost, where the cap is narrowest; above the slot the head's underside is bevelled towards the rim.
- The **lock ring**, a flat steel ring with six notches on its inside, holds the sprockets down. Between its inside and the axle there are
  only 4 mm, and the axle stands 30 mm above it. It has an ordinary right-hand thread: it loosens counter-clockwise seen from above,
  against a friction torque. After one and a half turns (540°) from its seat it is off its thread and can be lifted.
- The worn **smallest sprocket** (dark, 42 mm across, 3 mm thick, 13 teeth) and, under the spacer, the worn **second sprocket** (dark, 52 mm
  across, 3 mm thick, 16 teeth, with four windows between its hub and its rim). They fit tightly on the splines: along the last 1.5 mm
  above its place a sprocket moves only against a steady force. In a sprocket's round bore stands one wide tooth, which fits only
  the wide groove of the splined body (a white mark points to it). Two narrower grooves, a quarter turn either side of
  it, stay empty. The worn sprockets' bores are rough with rust; all teeth are greasy.
- Between the two sprockets lies the **spacer**, a thin golden light-alloy ring (36 mm across, 1.5 mm thick), held down lightly by old
  grease. It is used again. The gap between the two sprockets is only as high as the spacer is thick.
- A green tray holds the bright **new sprockets**, one on each stub, the same as the worn ones but oiled all over. Next to it lies
  a grey mat with a low wooden post on it, a little narrower than the spacer: room to put down what is used again. A blue scrap
  bin stands on the other side of the hub.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Worn sprockets in the scrap bin:** the middle of each inside the bin's walls and below its rim.
- **Sprockets and spacer on the hub, flat and in the right order:** from below, the new second sprocket on the hub's shoulder, the spacer on
  it, the new smallest sprocket on the spacer, each within 0.3 mm of its height (0, 3 and 4.5 mm above the shoulder) and tilted
  at most 1°; the sprockets' axes within 1.2 mm of the axle's, the spacer's within 1.5 mm; each sprocket's wide tooth in the wide groove
  (its yaw within 10° of the groove's). Sprockets, spacer and lock ring may lie either face up.
- **Lock ring tight:** back on its thread, turned to within 20° of its seat, within 0.4 mm of its height (7.5 mm above the shoulder), its axis
  within 1.2 mm of the axle's, tilted at most 1°. The thread takes the ring when it lies flat on the sprockets, centred to
  within 1.2 mm and within 0.3 mm of its height: sprockets that are not all the way down keep it off its thread. Then it has to be
  turned clockwise as far as it was unscrewed. If it is turned back (counter-clockwise) 20° or more past the point
  where the thread took it, it is off again: lift it by more than 3 mm and lay it down again, or the thread does not take it.
- **Axle cap home:** pushed on until it is within 0.5 mm of where it was, its axis within 1.2 mm of the axle's, tilted at most 3°.
- **Teeth spared:** the robot and its tools never push on the teeth of a sprocket (worn or new; everything outside the circle through
  the bottoms of the teeth) with more than 40 N, at any time in the episode. All contacts add up, those of both jaws too; what counts
  is the force averaged over 1/30 s, as the median over any 0.1 s.
- **Spacer not bent:** they never push on the spacer with more than 15 N, added up and counted in the same way: a squeeze
  counts with the forces of both jaws.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches any of these parts, and all of them are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

Partial progress is counted in the order of the work (cap off, ring off, worn smallest sprocket in the bin, spacer off, worn second
sprocket in the bin, then the new parts from below); a step done before its turn counts only once the steps before it are done.

What differs from scene to scene: where the hub, the tray, the mat and the bin are, how the hub and the new sprockets are turned, how the lock
ring's notches stand, how hard the cap pulls off and pushes on, how hard the lock ring turns, how hard each worn sprocket
sits and each new one goes on, and how hard the grease holds the spacer. All these forces and the torque are hidden: they are not
reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide
  and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they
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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up, or at the first request
  after its simulated time is used up (`time_s` in `./robot observe`). The robot then holds still for 2 s, and the state
  it ends in is judged.

## Rules

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
