# Muffin tray from the oven

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Pull the hot muffin tray out of the toaster oven onto its open door, touching it only with a tool and without bending it.

The robot stands on a riser plate on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A toaster oven (340 mm deep, 460 mm wide, 250 mm tall, on 15 mm feet: its top is 265 mm above the counter) stands on
  the counter, its opening toward the robot (-x). Its cavity is 380 mm wide and only 180 mm tall (from 35 to 215 mm
  above the counter); its rack's top is 85 mm above the counter (nothing passes between its wires). The door is open: it
  lies 2 mm below the rack and reaches 250 mm out in front of the oven.
- On the rack, its front edge 30 to 60 mm inside the opening, sits a muffin tray (200 mm deep, 280 mm wide, its sheet
  32 mm above the rack; 1.4 kg with six muffins in two rows of three). Its front margin has a handle slot 18 mm (along
  x) by 30 mm (along y), its middle 20 mm behind the tray's front edge. The tray has just come out of a 180 °C oven:
  the robot's own fingers and arm must never touch it.
- Baked-on grease holds the tray on the rack: it slides only while it is pulled with more than a few newtons on top of
  its friction (friction 0.3 on the rack and the door); how hard is not reported. Its thin rim bends if the tray is
  pulled or pushed with more than 25 N. A guarded move that starts with the tool already touching the tray also counts
  the tray's contact with the rack and the door (its weight, about 14 N; up to 20 N while it is pulled, more as it
  comes down onto the door): `wrist_wrench` shows the pull.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the counter. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`). A tool must fit through the station's opening: from the
  hand's axis it may reach at most 72 mm to each side along its x and 122 mm along its y; a wider one is not printed.
  No object here can be held by a vacuum cup.

Success is judged on the episode:

- **On the door:** at the end the tray lies on the open door, entirely out of the oven: its back edge at least 5 mm in
  front of the oven's front, its front edge on the door, its underside within 3 mm of the door's top, tilted less than
  5°.
- **Never touched:** the robot's own fingers and arm never touch the tray (only a printed tool may; a touch counts from
  0.5 N).
- **Not bent:** the tray is never pulled or pushed with more than 25 N (the push of the tool on it, averaged over 1/30 s,
  as the median over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode it stays so, nothing of the robot or its tool
  touches it (from 0.5 N), and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** the tray never touches the counter or the floor (from 0.5 N).

The tray is in the oven at the start, so not all of these conditions hold then.

What differs from scene to scene: where the oven stands, how far inside it the tray sits, and how hard the grease
holds it. The last is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the
  bench top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with `yaw_deg =
  90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's width),
  point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is fixed to
  the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit; stopped by something while opening, they push outward the same way.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 400 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
