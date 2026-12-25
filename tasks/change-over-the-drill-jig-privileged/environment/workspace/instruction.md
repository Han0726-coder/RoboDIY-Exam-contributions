# Drill jig changeover: bushing, shim, clamp and pin

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change over the drill jig: open the clamp bolt at the bottom of its pocket, pull the worn drill bushing out of its bore
and drop it into the scrap bin, press the new bushing down onto its shoulder, push the ground shim down to the floor of
its slot, tighten the clamp bolt back to its seat, and set the locating pin so that it stands 12 mm above the floor of
its counterbore.

The robot stands on a setup bench in a tool room (Isaac Sim 5.1, PhysX: real contacts, gravity on). A grey aluminium jig
plate on the bench carries the jig. Nothing on it moves except the four loose parts (two bushings, shim, pin), the clamp
bolt and some spring-loaded pads.

- **The clamp.** A tall black boss with a yellow tag has a narrow, deep pocket in its top; at the bottom sits the clamp
  bolt, a hex bolt head on a washer. A window in the boss wall shows it. Two black draw bars run from this boss, one to
  the locator block and one to the bushing boss: the one bolt clamps both. The bolt is either right-hand (it loosens
  counter-clockwise seen from above) or left-hand (it loosens clockwise), and nothing visible tells them apart. It
  starts at its seat: turned the tightening way it does not move at all; turned the loosening way it turns against a
  friction torque. The clamp opens once the bolt is loosened by at least one full turn (360°), and closes again when it
  is turned back to within 30° of its seat.
- **The bushing boss.** A round black boss has a round guide well in its top. At the bottom of the well, below a small
  step, is the bore with the worn drill bushing (dark; a thin-walled steel tube) standing on the bore's shoulder, its top
  level with the step. While the clamp is closed it grips the bushing in the bore: it cannot be pulled out. With the
  clamp open the worn bushing is still stuck (old oil and swarf): pulled straight up, it lets go above a certain force.
- **The new bushing** (brass-coloured) stands in a low blue ring. It has the length of the worn one and is slightly
  larger outside. Spring-loaded shoes in the bore wall grip it, so it does not drop in: from the mouth of the bore down
  it has to be pressed, onto the same shoulder.
- **The locator block.** A black block has a narrow vertical slot running along world x. A pressure pad in one slot wall
  makes the slot narrower than the shim. While the clamp is closed the pad is locked and a shim stops on it; while the
  clamp is open the pad is spring-loaded, and the shim can be pushed down past it to the slot floor. When the clamp
  closes, the pad is locked where it is and clamps the shim.
- **The ground shim**, a thin steel plate, stands in a slotted blue stand.
- **The pin boss.** A lower black boss has a wide counterbore in its top. In the counterbore's floor is the bore for the
  locating pin, with a spring-loaded shoe in its wall a little below its mouth: the pin has to be pressed past it, and it
  then holds the pin. The bore is deeper than the pin needs: nothing in it stops the pin at the right height.
- **The locating pin**, a short steel pin with chamfered ends, stands in a tall blue stand, in a narrow well: its top is
  level with the top of the stand.
- **The scrap bin** is the open red box beside the plate.
- A grey tool-station cabinet with a black box on top (blue rim stripes) stands next to the bench. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Clamp opened:** at some time the clamp bolt was loosened by at least one full turn (360°).
- **Worn bushing scrapped:** at the end the worn bushing lies in the scrap bin, its centre inside the bin's walls and
  below its rim.
- **New bushing seated:** its underside is within 0.3 mm of the bore's shoulder (its top is then level with the step), its
  axis within 0.5 mm of the bore's axis, and it is tilted less than 1.5°.
- **Shim seated:** its lowest point is at most 0.6 mm above the slot floor (and no more than 1.0 mm below it), the whole
  shim lies inside the slot, and it is tilted less than 3°.
- **Clamp closed:** at the end the clamp bolt is back within 30° of its seat, and when the clamp last closed both the shim
  and the new bushing were seated as above.
- **Pin set to height:** its top face is 12.0 ± 0.3 mm above the counterbore floor, its axis within 0.3 mm of the bore's
  axis, and it is tilted less than 2°. Pressed deeper or left higher, it fails.
- **Clamp pocket undamaged:** the robot and its tool never press on the clamp boss (rim, pocket wall, window) with more
  than 300 N. The force is read from the contact log at 30 Hz, as the median over any 0.1 s window: a press that lasts
  counts, a single-step spike does not.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool
  touches a bushing, the shim, the pin or the clamp bolt, and these parts are still (speed below 1 cm/s, angular speed
  below 0.1 rad/s).
- **Never dropped:** none of the four parts ever touches the floor.

The task is not solved at the start: every part is still in its first place and the clamp is closed.

What differs from scene to scene: where the locator block, the three bosses, the stands and the bin stand, the rotation of
the shim and of the bin, the length of the bushings and the depth of the guide well, the width of the slot (a little), the
depth of the clamp pocket and the orientation of the bolt head, the bolt's thread hand and friction torque, how hard the
worn bushing is stuck, the forces of the springs, and the depth of the counterbore. The thread hand, the friction torque,
the force that frees the worn bushing, the spring forces, the slot width and the counterbore depth are hidden: they are
not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.872), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The tool
  axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange
  tool's x axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  narrower than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit; stopped by something while opening, they push outward the same way.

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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
