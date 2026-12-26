# Unplug the network cable

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Unplug the blue network cable from the switch and leave its plug on the bench.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- An 8-port network switch (105 mm deep, 160 mm wide, 33 mm tall) lies on the bench in front of the robot, its ports
  in one row along y in its front face, facing the robot (−x), 14.5 mm apart, their axis 15 mm above the bench. It
  does not move.
- Every port holds a patch cable. Each plug sits 15 mm deep in its jack behind a snagless boot: the boot is 24.5 mm
  long, 12.4 mm wide and 9.5 mm tall at the jack, 8.4 mm wide and 8 mm tall at its tail. Behind the boot the cable
  (6.5 mm thick) runs straight toward the robot for 50 mm and then bends down onto the bench (the bend is
  only drawn: a tool passes through it). Between two cables there are 8 mm; between two boots, 2.1 mm at the jack and
  6.1 mm at their tails.
- One cable is blue (never at either end of the row): the one to unplug. The plug's latch is under the boot's hood:
  a pad on the top of the boot from 1.5 to 9 mm in front of the jack, 11 mm wide and 3 mm proud of the boot. The jack
  holds the plug until its latch is pressed (pushed down with at least 3 N), and only while it is pressed; then the
  plug comes out when it is pulled out harder than the jack grips it. How hard the jack grips it is not reported. The
  boot and its hood are slippery (friction 0.15); the cable's jacket is not (0.5).
- Pressing hard on a plug, its boot or its cable from above bends the jack's contacts: the jack's floor must never
  carry more than 50 N. The plug levers in its jack, so the floor carries more than the push: about 1.3 times a push on
  the latch, 2.5 to 6 times a push on the cable, and more the further the plug is out. Lifting the cable loads the floor
  too: with the cable gripped, 1 to 2 mm of the hand up or down can be too much, and the wrist sensor does not feel
  what friction carries. The load is reported in the privileged mode only, as is the push on the latch.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150
  mm). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Plug out, on the bench:** at the end the blue plug is at least 20 mm out of its jack (along −x) and lies on the
  bench (touching it).
- **Jack safe:** the jack's floor never carries more than 50 N (the plug's push on it, averaged over 1/30 s, as the
  median over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode the plug is out, nothing of the robot or its tool
  touches it (a touch counts from 0.39 N, the plug's weight), and it is still (speed below 1 cm/s, angular speed below
  0.2 rad/s).

The first and the third condition do not hold at the start (the plug is in its jack).

What differs from scene to scene: where the switch stands, which port holds the blue cable, the other cables'
colours, and how hard the jack grips the plug once its latch is pressed (hidden: it is not reported in either mode).

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis, at most 75°. A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the
  opening, and closed on something wider than the commanded opening they push with a force that grows with the
  difference (about 3 N per jaw for each millimetre), up to the tool's force limit. Closed all the way on the 6.5 mm
  cable, each jaw pushes with about 19 N, not with the limit.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 500 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
