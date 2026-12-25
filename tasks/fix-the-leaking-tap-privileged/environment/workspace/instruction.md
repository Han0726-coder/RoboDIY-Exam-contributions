# Leaking tap: handle, headgear and washer

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Stop the tap leaking: take off its handle and its headgear, replace the worn washer on the valve seat (the old one into the
scrap bin) and put everything back.

The robot stands on the vanity top of a bathroom (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- In front of the robot a chrome pillar tap stands beside a basin, its spout over the basin. Its body is fixed; the water is
  off. Everything in it comes off upwards. From the top:
- A round blue **cap** (22 mm across) lies flush in the top of the handle, snapped in. It is a thin disc (2 mm) on three small
  feet: under it there is a gap of 2.5 mm. It has one notch at its rim, 7 mm wide and 6 mm deep, open to that gap. Pulled up
  hard enough it snaps out; laid back flush in its recess, with the handle screwed on, it snaps in again when it is pressed
  down firmly on its top.
- Under the cap a narrow well (11 mm wide, 35 mm deep) goes down the middle of the handle. At its bottom sits the handle's
  **screw** (a 9 mm head with a 2 mm slot; an ordinary right-hand thread). It is captive: it turns in the handle but stays with
  it. Turned two full turns (720°) counter-clockwise it is out of the spindle; the handle is clamped until then.
- The **cross handle**, wet chrome and slippery, has a slim hub (30 mm across) and four arms (their ends 32 mm from the axis). It
  sits on the splined end of the spindle, where limescale holds it: over the last 10 mm above its place it moves only against
  a steady force, off as well as on. It goes on at any angle.
- Round the spindle, down inside the tap's round collar (37 mm wide, 20 mm deep), is the **headgear**: a brass barrel with the
  spindle standing up out of it and a captive 24 mm hex nut (9 mm tall) round the spindle. The nut turns only against a friction
  torque, and starts at its seat, where it stops. Its thread may be right- or left-handed (it depends on whether this is
  the hot or the cold tap), and nothing visible tells which. Loosened by two full turns (720°) it lets the headgear go, which then
  lifts out of its bore (the nut stays on it). Set back into the bore and standing still on its landing, its thread catches again;
  the nut then has to be turned back to its seat.
- Under the headgear a smooth bore (30 mm wide) goes 40 mm down to the valve seat, a thin raised brass ring (19 mm wide inside,
  22 mm outside). On it lies the **worn washer**, a flat black rubber ring (24 mm across, 2.5 mm thick, its hole swollen shut to
  9 mm), slimy and lightly stuck. The seat's edge is easily damaged.
- Beside the tap: a teal parts dish for the parts that go back on; a grey scrap bin; a white holder with the **new washer**, a red
  ring (24 mm across, 3 mm thick, a 12 mm hole).
- A tool station (a black box with brush seals on a cabinet) stands beside the vanity. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed
  and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).

Success is judged on the episode:

- **Old washer in the scrap bin:** its middle inside the bin's walls, below the rim.
- **New washer on the seat:** its axis within 1 mm of the seat's, lying on the seat ring (within 0.5 mm), tilted less than 1.5°.
- **Headgear tight:** its collar within 0.5 mm of its landing, its thread caught, and its nut within 30° of its seat.
- **Handle screwed on:** after having been off, the handle is within 0.5 mm of its place on the spindle and its screw, turned in
  with the handle in place, is within 30° of its seat.
- **Cap in:** after having been out, the cap is snapped in again, within 0.5 mm of flush in its recess and tilted less than 3°.
- **Seat undamaged:** the robot and its tool never press on the seat ring, directly or through a washer they touch, with more
  than 60 N; **tap undamaged:** nor on the rest of the tap's body with more than 150 N. Both are read from the contact log at
  30 Hz, as the median over any 0.1 s.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool
  touches any of these parts, and all of them are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

None of the conditions on the parts holds at the start.

What differs from scene to scene: where the tap, the dish, the bin and the washer holder are; how the handle, the cap's
notch, the screw's slot and the nut are turned; the thread hand of the headgear and how hard its nut turns; how hard the screw
turns; how hard the handle pulls off and presses on; how hard the cap snaps out and in; and how hard the worn washer sticks. The
thread hand and all these torques and forces are hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up. The robot then holds
  still for 2 s, and the state it ends in is judged.

## Rules

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2300 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
