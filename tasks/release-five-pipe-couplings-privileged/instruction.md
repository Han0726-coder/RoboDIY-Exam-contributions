# Release five pipe couplings

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Unplug the five linked pipes together and rest their carrier on both green stands.

Both robots face +x. The left arm sits toward +y. Select the active arm with `use_arm left` or
`use_arm right` (default right). The other arm keeps its last drive targets. The arms can collide.

Five silver pipes share a rigid crossbar with a flat insulating cover. Four rectangular openings in the
cover form two matching rows. Each recess extends beneath the pale outer lip, away from the centre stripe.
The orange markings on both ends show a side section through the empty spaces, at actual scale.
Use the cap and end views to inspect them. All physical ways of holding the assembly are allowed.

Each pipe enters a socket through a colored
spring collar. The pipes are staggered. Each socket has a fixed pair of dark slotted guards.
A rigid hood covers each opening. A raised outer rim stands beyond each hood. Both are fixed.
A collar moves down and sideways on a guide tilted 30 degrees from vertical. The sideways motion is
toward +y or -y and retracts a catch from the pipe. The collars return under spring force. Each collar
unlocks when its top is 3 mm vertically above its own lower-stop height and stays unlocked down to that stop.
The positions and spacing of the recesses, stagger, guard openings, slide directions, stops, collar heights, pipe spacing, diameters and stand location
vary. The spring rates are hidden. None of the moving parts seals under vacuum. World +z is up, distances
in the API are in meters and rotations in radians.

- All five collars must be unlocked together from the first time any pipe shoulder rises 10 mm above its
  seated position until all five have risen at least 10 mm. The shoulder is the top of the thick bottom
  section of each pipe. Every recorded sample in this interval counts, including both endpoints.
  You can try again by lowering all five shoulders below 10 mm of rise, provided no pipe tip has
  cleared its socket. This starts a new crossing attempt.
- Then lift all five lower ends completely above the highest collar's original top.
- Set the assembly down on the two green supports. Both must contact the carrier together in at least one
  sample of the final second. Contact counts above 0.005 N. Throughout that second the pipes must stay
  above the bench, with no attachment or counted robot or tool contact with the assembly. Its speed must
  stay at or below 5 mm/s and its angular speed at or below 0.08 rad/s. Speeds are measured between consecutive recorded poses.
  Leave the assembly undisturbed.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
