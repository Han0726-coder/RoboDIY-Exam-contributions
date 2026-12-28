# Fixture changeover with a clamp bolt

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change over the fixture: loosen the clamp bolt at the bottom of its pocket so the locator's pressure pad is free, push
the ground shim into the slot of the locator block, tighten the clamp bolt back to its seat so the shim is clamped, and
set the dowel pin into its hole in the locating boss so that it sticks out 12 mm above the counterbore floor.

The robot stands on a fixture-setup bench in a tool room (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- An aluminium tooling plate on the bench carries the fixture; nothing on it moves except the two parts, the pad,
  the clamp bolt and the shoe in the dowel bore.
  - A black locator block has a narrow vertical slot running along world x. A spring-loaded pressure pad in one slot
    wall clamps a shim: where the pad is, the slot is narrower than the shim, so a shim does not drop in by itself; it
    has to be pushed down past the pad to the slot floor. A narrow brass cross-key with a relieved folding root stands up from the
    floor. Both long edges of the shim have a central relief. The key's longitudinal setting is hidden and changes
    between fixtures. Its exposed brass witness on the +y rim shares its x centre. Sight the witness or feel both
    of its side faces and take their midpoint. Centre the relief over that line before pressing. A shim that stops
    proud can be lifted and centred again. A continued push can permanently fold the key.
  - The pad is held by a clamp: a black draw bar runs from the locator's end to a tall clamp boss. At the bottom of a
    narrow, deep pocket in the boss sits the clamp bolt, a hex bolt head on a thin dished copper thrust washer; a narrow inspection slot in the
    boss wall shows it. The clamp bolt is either right-hand (it loosens counter-clockwise seen from above) or left-hand
    (it loosens clockwise), and nothing visible tells them apart. It starts at its seat: turned the tightening way it
    does not move at all; turned the loosening way it turns against a friction torque. While the clamp bolt is at its
    seat the pad is locked (it does not yield at all). Once the bolt has been loosened by at least one full turn (360°), the
    pad is free (spring-loaded: it yields to a shim pushed down past it). It stays free until the bolt is turned back
    to within 30° of its seat; then the pad is locked again where it is: with a seated shim, that clamps the shim.
  - A black locating boss has a wide counterbore in its top; at the floor of the counterbore is the dowel bore (with a
    soft bronze lead-in at its mouth) and, in its wall a little below the mouth, a spring-loaded pressure shoe that holds the
    pin, so the pin has to be pressed past it. The bore is deeper than the pin needs: nothing in it stops the pin at the
    right height.
  - Two blue stands: one holds the ground shim (a thin steel plate) upright in a slot, the other holds the dowel pin (a
    short steel pin with chamfered ends) upright in a hole.
- A grey tool-station cabinet with a black box on top (blue rim stripes) stands next to the bench. The robot starts
  with its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one
  of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Clamp opened:** at some time the clamp bolt was loosened by at least one full turn (360°), which freed the pad.
- **Shim seated:** its lowest point is within 0.6 mm above the slot floor (and no more than 1.0 mm below it), the
  whole shim lies inside the slot (to 1 mm), and it is tilted less than 3°. Either long edge may be down.
- **Shim clamped:** at the end the clamp bolt is back within 30° of its seat and the pad is locked, and it was last
  locked while the shim was seated. The shim must go from unseated to seated after that opening and before relocking.
  If it was already seated, open the clamp, lift the shim clear of the seat and reseat it.
- **Pin set to height:** its top face is 12.0 ± 0.3 mm above the counterbore floor (the bore mouth), its axis within
  0.3 mm of the bore axis, and it is tilted less than 2°. Either end may be up. Pressed deeper or left higher, it
  fails.
- **Clamp pocket undamaged:** the robot and its tool never press on the clamp boss (its rim, its outside, the wall, the
  slot and the floor of its pocket) with more than 150 N (the push on it, averaged over 1/30 s, as the median over any
  0.1 s). The clamp bolt, its washer and the draw bar do not count as the boss.
- **Thrust washer intact:** keep the total robot and tool push on the washer at or below 95 N. Its dished edge flattens
  permanently above that load. When entering the pocket, the rise in upward wrist force at the washer is a warning.
  Lift enough to unload it before turning.
- **Register key intact:** the shim must never push on the brass floor key with more than 22 N. If the notch misses,
  the shim stops short and the wrist force rises. A folded key leaves a dark line across its witness.
- **Bore lead-in intact:** when the robot or tool touches the pin (at least 0.19 N net push in total), an axis tilt
  above 4° together with more than 9 N of pin load on the bronze lead-in scores it permanently. Watch the pin axis
  and feel for a catch at entry. Unload and straighten a caught pin before pushing it farther.
- These three damage limits use net contact-pair pushes averaged over 1/30 s, with the median over every complete
  0.1 s window. The lead-in counts only samples with both the stated tilt and tool contact. A dark fracture mark
  remains on a damaged component or its witness. Unloading before damage allows another attempt.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its
  tool touches the shim, the pin or the clamp bolt (a touch counts from 0.19 N, the weight of the pin), no vacuum is
  on, and the shim and the pin are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Never dropped:** neither part ever touches the floor (a net contact-pair push of 0.19 N or more) or has its centre more than 50 mm below the bench top.

None of these conditions holds at the start.

What differs from scene to scene: where the locator block, the boss, the clamp and the two stands stand on the plate,
the shim's rotation in its stand, the width of the slot (a little), the forces of the two springs, the depth of the
counterbore, the depth of the clamp pocket and the orientation of the bolt head, the bolt's friction torque, and the
clamp bolt's thread hand and the longitudinal register setting. The register setting, slot width, spring forces, counterbore depth, bolt friction torque and thread hand are hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.872), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
