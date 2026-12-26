# Dock the egg tray

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Place just the orange egg in the left tray cup, dock the tray under the shelf and store the closed carton with the other three eggs in their original cups.

The brown carton sits in an open bin. Its lid turns about the rear hinge. The blue tray and covered shelf are on the right. The storage patch is on the left. The carton, tray and shelf locations vary. Egg surface friction is hidden in both modes and varies across scenes. Eggs are rigid, flat-bottomed proxies. There is no fracture model. Lengths use metres, angles use degrees, and world z points up.

The left cup is the one at the smaller world x at the start, when the tray's axes are parallel to the world axes. The tray looks the same after half a turn, so the cup on that side at the end counts too. Each of the four egg centres must be within 18 mm horizontally of its assigned cup centre, 15 to 42 mm above the container origin, with supporting contact over 0.05 N. The origin of the carton and of the tray is the middle of its floor plate, that of the lid the middle of its hinge line, that of an egg its centre. Leave white, blue and green in their starting cups.

For scoring, take the tight bounding box aligned with the tray, including its feet, and extend its top face by 4 mm along the tray’s own upward axis. All eight corners of this envelope must lie under the shelf roof, within its outline. No corner may extend more than 1 mm above the underside of the shelf roof. The carton centre must be within 15 mm horizontally of the centre of the brown storage patch. Both containers must be supported by the bench above 0.05 N and within 5 degrees of upright. Close the lid within 5 degrees of the carton and within 3 mm of the hinge position.

Release all objects. Nothing may stay attached, and neither the robot nor its tool may touch anything with more than 0.05 N. Both the hand flange and the TCP must be at least 200 mm from every movable part origin. Throughout the two-second final hold (at least 1.9 seconds measured), all conditions must hold. During the hold, each part may move at most 2 mm along each world axis and turn at most 2 degrees from its orientation at the start of the hold. The contact thresholds measure support and release, with no peak-force limit during manipulation.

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
