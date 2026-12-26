# Program five index dials

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Turn all five dials to their marked settings in one straight stroke, then release them.

A lab panel holds five independent rotary dials. On each dial, a coloured pointer starts at zero
(world +X). Follow the matching dotted arc on the stationary panel from zero to the broad tick.
The arc gives the direction even for a half turn. Align the centreline of the pointer with the centre
of the tick. Each dial carries a circle of metal pins perpendicular to its face.
The three middle faces point up (+Z). Amber faces −Y and white faces +Y. Use the panel, amber_face
and white_face cameras to see the faces directly. Use the dotted arcs to read the direction on each face.

The dial locations and settings vary. The bearings have separate, hidden viscous damping. The dials
can coast after contact. They have no motor, spring or automatic indexing.

Success is judged from the motion recorded at 30 Hz. Each dial starts at 0°. Viewed directly from its pin side, a
positive angle turns counterclockwise on that face and a negative angle turns clockwise. The signed targets have
magnitudes of 45°, 90°, 135° or 180°. Turns accumulate, so +180° and −180° require opposite motions.

- Start the five dials together. At the first sample where any dial has turned more than 30° toward its
  target, every dial must have turned more than 4° in its own required direction. They may finish at
  different times.
- Throughout the episode, no dial may go more than 4° to the wrong side of zero, fall more than 6° behind
  its furthest progress or pass its target by more than 8°. Once all five are within 8° of their respective
  targets at the same sample, they must remain in those bands through the end.
- Use one straight hand stroke from the first sample where any dial is more than 4° from zero until the
  first sample where all five are in their target bands. The hand centre must move between two distinct
  points, stay within 3 mm of the line through them and backtrack at most 2 mm along it from its furthest
  advance. Hand orientation must stay within 5° of its orientation at the start of that stroke. Pauses and
  multiple commands are allowed. The hand can approach and withdraw freely outside the stroke.
- Throughout the last second, all five dials must be within 8° of their targets, moving at most 3 mm/s
  and turning at most 0.05 rad/s. Release them. No attachment may remain, and no robot or tool contact
  with any dial may exceed 0.005 N.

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
