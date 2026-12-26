# Ribbon cable out of the connector

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Open the connector's latch and pull the ribbon cable out of the connector.

The robot stands at an ESD workbench in an electronics service cell (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A circuit board (120 × 90 mm, its long side along world x) stands on four 8 mm standoffs on the bench in front of
  the robot. On it, a flat-cable connector: a housing 6 mm deep (along x), 30 mm wide and 3 mm tall, and on its top a
  flip latch, a plate 11 mm deep and 0.8 mm thick that overhangs the housing by 2.5 mm at its front (+x) and at its back
  (−x). The plate's long top edges are chamfered; it is smooth (friction coefficient about 0.1). Posts at its two ends
  stand a little above it. In front of the latch and behind it, 13 mm from its long edges and parallel to them, a guard
  bar (38 mm long, 1.5 mm thick, 6 mm tall) stands on the board; the cable passes under the front one.
- The latch opens by turning up about one of its two long edges (the front one or the back one; they look the same).
  Which one, and how stiff it is, are not reported.
- A flat ribbon cable (24 mm wide, 0.5 mm thick) goes 4 mm into the housing's front and lies on the board along +x; near
  its outer end a pull tab (14 mm wide, 1 mm thick) stands 7 mm up from it. While the latch is closed the connector
  clamps the cable: pulled then (moved more than 1 mm), the cable tears. Any movement counts, also when a tool drags or
  presses on the cable; it adds up, and no message reports a tear. Once the latch is open 70° or more, the cable slides
  out with a light pull (about 0.4 N).
- A tool station (a black box with brush seals on a grey pedestal) stands beside the bench. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 × 150
  mm). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Latch open:** at some time the latch has turned 70° or more open.
- **Cable out:** at the end the cable is 10 mm or more out of the housing (from where it started).
- **Not torn:** the cable never moved more than 1 mm while the latch was still clamping it.
- **Released:** for at least the last 1 s of the episode the cable stays so, nothing of the robot or its tool touches
  the latch or the cable (a touch counts from 0.1 N on the latch and 0.2 N on the cable, their weights), and the cable
  moves no more than 1 mm.

At the start only "Not torn" holds.

What differs from scene to scene: where the board stands (± 15 mm along x, ± 20 mm along y), which edge the latch turns
about, and how stiff it is (0.08 to 0.12 N m). Those two are hidden: they are not reported in either mode.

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
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit.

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
