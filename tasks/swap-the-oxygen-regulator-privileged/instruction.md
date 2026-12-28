# Oxygen cylinder: regulator, seal and index pins

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Exchange the faulty regulator and outlet seal, match the index pins, and secure the yoke.

The supply is isolated. A green oxygen cylinder lies in a cradle on the equipment bench. A bar over the old regulator, the yoke, pivots around its captive clamp bolt. The bolt has a hex head at the bottom of a narrow guard with a side inspection window. The rounded regulator has a continuous shoulder. Its foot sits on two vertical index pins. Once the regulator is off, a notch in the outlet gives access to the dark sealing ring.

Two spares stand on the rack. Their foot holes differ. Look through the inspection openings beneath the feet and compare them with the pins. Each orange foot protector has a recessed pull stud. It slides towards the stud end when its snap lets go. The blue-rimmed parts tray holds the clean green ring. Fixture locations, pin pattern, stand assignment, hex orientation and guard depth vary. The thread hand, thread friction and snap forces are hidden. Watch the head through the guard window and feel the wrist reaction to a small test turn. The angular position of the fine brass thread start is also hidden and varies by fixture.

1. Back the clamp bolt out at least 720° in its loosening direction and swing the freed bar at least 65° clear.
2. Lift the old regulator straight up, keeping its tilt below 4° until its foot rises 16 mm clear. Set it upright in the red tray with the whole shoulder footprint inside and the foot within 12 mm of the tray floor.
3. Remove the old seal and leave it inside the dark scrap bin with its centre below the rim. It may lean on a wall.
4. Seat the new seal flat. Centre its axis within 0.5 mm of the groove axis, its bottom within 0.4 mm of the groove floor, and its tilt below 2°. Either face may be up. Keep axial contact load on the upper sealing face at or below 24 N, at any time in the episode.
5. Choose the regulator whose two foot holes match the outlet. Remove its protector and leave it lying flat inside the blue waste bin. Leave the other regulator capped in its stand throughout, with foot displacement at most 3 mm and tilt below 3°.
6. Lower the matching regulator onto both pins and leave its foot covering the whole seal and bearing on it (contact above 0.005 N). Each hole axis at its entrance must be within 0.8 mm of its pin, the foot within 0.55 mm of seat height and tilt below 1.5°. Bring the yoke back to within 10° of its original position while the bolt is still at least one turn (360°) open, then restart the bolt as follows.
   - With the bar back, turn in the loosening direction under a light downward push (0.1–30 N along the vertical axis). The rounded lead spans 10° in the loosening direction. As it takes the push, the head drops 0.4 mm. If the push is outside the range, ease it while the lead is under the head or search around again. Look for the step through the inspection window or feel the axial load ease. Keep the driving axis within 2.5° of vertical while the thread catches. If you continue backwards more than 24° past the start, the head rises onto the crest again. Continue around for another try.
   - Reverse at the drop. After 3° of tightening from the furthest backed-off position, the thread has started. Tightening more than 60° from that position without a start, or tilting past 2.5° while catching, crosses the thread. The head stops advancing and the tightening reaction rises past 1.5 N·m if you keep turning. Back off at least 12° from the jam and search again. Tightening a jammed thread above 2.0 N·m ruins it permanently.
   - The clamp engages with the yoke within 2° of its original position and the bolt within 15° of its seat. Once the regulator is seated, keep the torque on the bolt at or below 5 N·m. Within 1° of the seat the new soft washer begins to take load through the fitted foot. The head twists elastically as the wrist reaction rises. Each degree of tightening beyond the original unloaded seat indicates 0.24 N·m transmitted to the washer. The head marks and inspection window let you read this deflection. Increase the load gradually. Hold 1.9–3.3 N·m continuously for at least 0.30 s, then unload. Above 3.3 N·m the washer is permanently crushed. Backing the bolt out past 15°, or moving the bar out of its 2° clamping range, releases the preload and requires a fresh hold. A ruined thread or washer fails the exchange. Later stages still count.
7. Release all parts and withdraw. Maintain the completed assembly and disposal positions for the final second, with every part below 0.01 m/s and 0.10 rad/s, free of arm and tool contact. Keep every workpiece off the floor throughout (contact threshold 0.5 N).

Throughout the episode, also while you find the thread hand, do not press on the guard (its walls, rim, floor and washer) with more than 150 N. What counts is the smaller of the net contact loads of robot and tool on the guard added together (count both jaws) and the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median over any 0.1 s. Axial push, seal load, floor contact and bolt torque also use the median over 0.1 s. At a thread jam, tightening torque is the turning moment of normal contact on the head flats about the bolt axis. The wrist reads the opposite reaction. Read it with the wrist centred and clear of the guard.

Only the parts themselves and the conditions above set the order of work; partial progress is counted in the order of this list. Lengths are in metres unless marked, with world Z up. Angles are positive counter-clockwise viewed from above.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
