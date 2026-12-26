# Take the memory module out of its slot

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Release the memory module from its slot on the circuit board and put it in the anti-static tray.

The robot stands at an ESD workbench in an electronics service cell (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A circuit board (200 × 120 mm) stands on four 10 mm standoffs on the bench; it does not move. On it stand four DIMM
  slots side by side; the second of them holds a memory module (133 × 31 mm, 2.6 mm thick with its chips), its
  lower edge 5 mm down in the slot's groove.
- At each end of that slot a latch lever stands against the module's end. Its tab, on top, reaches 18 mm outward past
  the lever's foot, about 9 mm above the slot: pressed down, the lever turns outward about its foot (at most 35°); let
  go, a spring shuts it. The levers' feet are 146 mm apart; their tabs end about 182 mm apart.
- The module is let go only while both levers are open far enough at the same time; how far is not reported (each
  lever's spring then pushes back with 0.01 to 0.02 N m). Then a spring in the slot lifts it 4 mm; lifted 6 mm, it
  slides out of the groove freely.
- A black anti-static tray (inside 170 × 50 mm, 19 mm deep) stands on the bench.
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench, out of the fixed cameras'
  view: its middle at (−0.02, −0.60), its rim at z = 1.10. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 mm along the
  tool's y, 150 mm along its x).

Success is judged on the episode:

- **Released:** at some time both latches let the module go.
- **Out of the slot:** at some time its lower edge is 10 mm or more above the slot's top (or it is 30 mm away from it).
- **In the tray:** at the end it lies or stands in the tray: its centre within 20 mm (along the tray) and 25 mm (across
  it) of the tray's middle, its lowest corner at most 4 mm above the tray's floor.
- **Levers not forced:** the robot and its tool never press on either latch lever with more than 25 N (the push on it,
  averaged over 1/30 s, as the median over any 0.1 s).
- **Released and still:** for at least the last 1 s of the episode it stays so, nothing of the robot or its tool touches
  it (a touch counts from 0.29 N, its weight), and it is still (speed below 1 cm/s, angular speed below 0.1 rad/s).

None of these conditions holds at the start.

What differs from scene to scene: where the board stands and how it is turned, where the tray stands and how it is
turned, how far both levers must open to let the module go (12° to 20°) and how stiff their springs are. The last two
are hidden: they are not reported in either mode.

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
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening,
  and closed on something wider than the commanded opening they push with a force that grows with the
  difference, up to the tool's force limit.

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
