# Wheelchair front wheel: dust cap, lock nut and bearing

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the worn caster bearing, then refit the original washer, lock nut and dust cap.

A wheelchair fork stands upside down between the blue jaws of the bench vice. Beneath the ribbed aluminium dust cap, the retaining collar has a deep well. Its captive hex nut screws onto the stem, which projects through its centre. The collar comes away with the loose nut. Underneath are a flat, grease-stuck thrust washer on a narrow ledge and the worn bearing. Keep the original hardware. The brown bearing runs roughly. A bright replacement stands on a hollow support, beside the green parts dish. Use the red bin for scrap.

The positions of the stem, of the replacement's support and of the bin vary, and so do the orientations of the bearings. Find the thread hand, torque, cap retention force, washer adhesion, bearing fit and shoulder depth by observation and touch. The stem stays in place throughout.

Complete these operations in order; each counts only once the one before it is done.

1. Remove the dust cap and move its centre at least 35 mm sideways from the stem.
2. Turn the captive nut at least 720° in the loosening direction. Rest the collar in the dish: its axis at most 74 mm (lengthwise) and 28 mm (crosswise) from the centre of the dish, its underside within 1.5 mm of the dish floor.
3. Lift the washer and move it at least 35 mm sideways from the stem.
4. Put the worn bearing in the scrap bin. Its centre must clear every inside wall by at least 20 mm (a bearing that touches a wall may be too close) and lie 5–22 mm above the bin floor.
5. Seat the replacement bearing on the shoulder. Centre it within 0.5 mm of the axis, with its lower face within 0.35 mm of the shoulder and tilt at most 0.6°. The axial load on the replacement's inner ring (within 13.5 mm of its axis) from tools, robot and worn bearing must stay at or below 40 N. Only the vertical parts of the contact forces there count; their sizes add up, averaged over 1/30 s; what counts is the median over any 0.1 s, at any time in the episode.
6. Lay the washer back on its seat. Washer and replacement bearing may lie either way up.
7. Rest the collar on the washer again and turn the nut in the tightening direction: its thread catches after about 10°. Turn it to its original seat, where it stops (within 30°).
8. Refit the cap flat on the collar and press its crown with at least 8 N, so that the edge snaps on. For steps 6–8, the washer must finish within 1.25 mm of the stem axis, collar and nut within 2.2 mm and the cap within 3.4 mm, each within 0.8 mm of its seated height and tilted at most 2.5°.
9. Keep every part off the room floor throughout (contacts above 0.005 N count; the bench is allowed). Release all parts and turn off vacuum. All final positions must hold for the last 1 s, with no tool or robot contact above 0.005 N on a part. During that second each part may move at most 0.5 mm and rotate at most 1° from its initial pose in the window.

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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up, or at the first request
  after its simulated time is used up (`time_s` in `./robot observe`). The robot then holds still for 2 s, and the state
  it ends in is judged.

## Rules

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
