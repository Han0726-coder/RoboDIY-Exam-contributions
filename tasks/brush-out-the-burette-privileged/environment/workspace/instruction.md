# Brush out the burette

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Brush the dried residue off the inside of the burette, all the way round.

The robot stands at a bench in a biology lab set for a titration (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A burette is clamped upright on a lab stand over a titration flask: a thick-walled, graduated glass column (18 mm
  across, 230 mm long), its open end up, the column's bottom 150 mm and its rim 380 mm above the bench, with a closed
  stopcock and a tip below the column. The stand's rod stands 100 mm behind it and rises 232 mm above the rim. The clamp holds it firmly.
- Its bore is 12 to 14 mm across: how wide exactly is not reported. Its inner floor (the closed stopcock) is 4 mm above
  the column's bottom.
- A band of dried brown residue, 35 to 50 mm tall, sticks to the inner wall somewhere between 15 and 80 mm below the rim;
  where exactly is not reported.
- A tool station (a grey cabinet with a black box on top, orange rim stripes) stands beside the bench. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening
  (250 × 150 mm). No object here can be held by a vacuum cup.

Brushing: the residue is cut into 12 sectors round the bore (sector k spans 30k° to 30(k + 1)° from world +x towards +y)
and rows about 5 mm tall (4.6 to 5.4 mm). A cell counts as brushed when the robot or its tool touches the burette's inner
wall with more than 0.2 N while the tool's working point (TCP) is within the bore, off the burette's axis in that
sector's direction, the touch is on that side too (within 45° of the TCP's direction), and the touch's lowest point lies
in that row: a tall brush brushes only the row at its lower end.

Success is judged on the episode:

- **Brushed:** at least 90 % of the residue's cells have been brushed.
- **Gentle:** the robot and its tool never push the burette with more than 80 N (the push on it, averaged over 1/30 s, as
  the median over any 0.1 s): touch the glass, do not ram it.

None of the residue is brushed at the start.

What differs from scene to scene: where the stand stands and how it is turned, how wide the bore is (12 to 14 mm) and
where the residue band lies. The last two are not reported in either mode; the band shows through the glass, and looks the same after it has been brushed.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
