# Door lock change: rose, clamp screw and cylinder

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the door cylinder, cycle the edge bolt and secure the rose.

A paneled door lies outer side up on trestles in the hallway. A round steel security rose sits flush near the edge. Two captive slotted screws hold it down. The raised, ribbed crest in the middle interrupts a seal. Beneath the rose, the brass cylinder face lies flush with its case. Its key bow stands in a narrow recess, with a small service bore on either side. The other recess contains a hex head far below the surface. The matching replacement, with its own key, stands on a teal pad. The red bin is for scrap.

The door, pad and bin positions, profile orientation, screw-head angles and pocket depth vary. Both rose screws have ordinary right-hand threads. The clamp screw’s thread hand, fastener resistance, free key direction and cylinder extraction force are hidden. The cam must turn inside the old shell before the shell can slide out. A light axial pull makes the key slip in its plug. The asymmetric toe on the replacement fits only one way. Both keys operate the same bolt in the same direction. The bolt engages the new plug when the replacement sits at its stop and the clamp seats.

Complete the following operations in order.

1. Back out both rose screws through at least 720° each until the rose releases.
2. Lift the rose free and move its centre at least 80 mm sideways from its recess.
3. Turn the old key at least 84° in the free direction to align the cam.
4. Loosen the clamp screw through at least 720° and release the cylinder.
5. Extract the old cylinder and put its whole shell inside the red bin, below the rim. The floor and rim height tolerance is 1 mm.
6. Seat the replacement at its stop. Its bottom must be within 0.65 mm of the seat depth and 0.75 mm laterally from the axis, with tilt at most 1.5° and profile yaw error at most 3°.
7. Tighten the clamp to within 30° of its seat with the replacement secured and its key still in place.
8. Turn the new key at least 82°. The edge bolt must extend at least 18 mm.
9. Return the new key to within 6° of rest and the bolt to within 2 mm of fully retracted.
10. Refit the rose. Its centre must be within 1 mm laterally, its underside within 0.4 mm of the ledge, its tilt at most 1°, and its screw slots within 4° of alignment modulo a half turn.
11. Retighten both screws to within 30° of their seats, securing the rose.
12. Leave the old shell in the bin, the new one seated and clamped, its key and bolt returned, and the rose secured. For the final continuous second, release vacuum, clear the keys, cylinders, bolt, rose and fasteners, and leave every workpiece moving slower than 0.01 m/s and 0.10 rad/s.
13. Keep robot or tool contact on the door, lock case and either key bow at or below 150 N, judged by the median of three consecutive samples at 30 Hz.
14. Keep every workpiece off the hallway floor throughout. Floor contacts above 0.5 N count.

Coordinates are in metres in the world frame, with Z up. Positive yaw is counter-clockwise seen from above. Screw angles count from the initial seated position. The fasteners stay captive as they turn.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2100 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
