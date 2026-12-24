# Wheelchair front wheel: dust cap, lock nut and bearing

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the worn caster bearing, then refit the original washer, lock nut and dust cap.

A wheelchair fork stands upside down between the blue jaws of the bench vice. Beneath the ribbed aluminium dust cap, the retaining collar has a deep well. Its captive hex nut screws onto the stem, which projects through its centre. The collar comes away with the loose nut. Underneath are a flat, grease-stuck thrust washer on a narrow ledge and the worn bearing. Keep the original hardware. The brown bearing runs roughly. A bright replacement stands on a hollow support, beside the green parts dish. Use the red bin for scrap.

The axis, tray and bin positions and bearing orientations vary. Find the thread hand, torque, cap retention force, washer adhesion, bearing fit and shoulder depth by observation and touch. The stem stays in place throughout.

Complete these operations in order.

1. Remove the dust cap and move its centre at least 35 mm sideways from the stem.
2. Turn the captive nut at least 720° in the loosening direction. Rest its collar in the dish, within 74 mm along its long axis and 28 mm across from its centre, with its underside within 1.5 mm of the floor.
3. Lift the washer and move it at least 35 mm sideways from the stem.
4. Put the worn bearing in the scrap bin. Its centre must clear every inside wall by at least 20 mm and lie 5–22 mm above the floor.
5. Seat the replacement bearing on the shoulder. Centre it within 0.5 mm of the axis, with its lower face within 0.35 mm of the shoulder and tilt at most 0.6°. Axial tool and robot loads on the inner ring, within 13.5 mm of its axis, must average at most 40 N in every 0.1 s window throughout the episode.
6. Lay the washer back on its seat.
7. Refit the collar, start its thread and turn the nut to within 30° of its original seat.
8. Refit the cap and press its crown until the edge snaps on. For steps 6–8, each part must finish within 1.25 mm of the stem axis and 0.8 mm of its seated height, tilted at most 2.5°.
9. Keep every part off the floor throughout (floor contacts above 0.005 N count). Release all parts and turn off vacuum. All final positions must hold for the last 1 s, with no tool or robot contact above 0.005 N on a part. During that second each part may move at most 0.5 mm and rotate at most 1° from its initial pose in the window. Parts must retain dynamic rigid-body physics, gravity and only their declared mechanisms.

World coordinates are metres, with +z upwards. Yaws and wrist turns are in degrees, positive counter-clockwise viewed from above. Heights refer to the underside of each item except for the bearings, whose poses refer to their centres.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
