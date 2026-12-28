# Inspect and relock the cash box

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

File the sleeve from under the cash tray, return the loaded tray, relock the box and return the key.

The dark steel cash box stands loose on rubber feet on a wooden desk. It is 260 mm deep, 320 mm wide and 90 mm tall with its lid. Its 36 mm front ledge contains a round recess 23 mm across and 10 mm deep. The lid hinges at the far edge. The brass key starts blade-down in a shallow dish. The box position and yaw, the resting angle of the plug, and the position and angle of the dish vary. Use the cameras, depth and wrist readings.

The thin brass key can snap as soon as its blade enters the plug, including during insertion and withdrawal. **More than 6 N across the key axis or more than 0.8 N·m about that axis snaps it permanently.** The side-load limit uses a rolling 0.1 s median. The torque limit applies to every 1/30 s sample. The side load adds the net transverse pushes on the bow from each robot or tool contact pair, counting the two jaws independently. If the measured jaw opening stops following the closing command, further closure increases the squeeze even when the wrist reads little sideways force. A dark fracture line at the shoulder marks a snapped key. Opposing forces from one rigid driver can produce a turning moment with little net side load. Watch the bow and plug together and feel the wrist's sideways force and twisting moment, especially on meeting a stop or loading the lid. A broken key or bent hinge fails inspection even if the remaining stages are completed.

Complete these stages in order.

1. **Key in.** Match the groove on one flank of the blade to the rib in the plug and lower the shoulder to the stop. A reversed blade stops high. Lift clear, turn and retry. Seated means the shoulder is within 2 mm horizontally and vertically of the centre of the recess floor, the blade is within 20° of the keyed orientation and within 8° of upright. The bow is 2.5 mm thick and 20 mm wide and stands 6 mm above the floor.
2. **Lid open.** Turn the seated key through 85° to release the latch. The hidden direction can be either way and the friction torque is 0.15–0.35 N·m. Probe gently and watch the plug. A hard stop without travel gives a different wrist moment from a turning plug. The open stop is at 92°. Let the lid reach at least 95° on its way to its 110° stop.
3. **Coin tray parked.** A narrow recess shields the lifting bar. The loose coin blocks are on one side, with a combined hidden mass of 0.4–0.9 kg. A small lift with the opposite end still supported lets you feel the change in load and wrist moment. Lower and change where you hold until the tray balances. **Exceeding 8° of tray tilt at any time counts as permanently losing the coins.** Set the entire tray down on the green mat, within 3° of level. Release it with both blocks supported inside its rim and their bases below the rim.
4. **Document filed.** Leave the insert parked while filing the sealed sleeve beneath it. The paper is porous. Only its glossy window holds vacuum. The film underneath releases on the first lift at a hidden 4–8 N. The seal and the sleeve rising with the hand show when it comes free. Place the sleeve fully inside the blue folder, supported and released, within 3° of level.
5. **Coin tray back.** Replace and release it with both coins aboard, within 3° of level on its ledges. Its base centre must be within 10 mm horizontally and 3 mm vertically of its original seat relative to the box.
6. **Lid locked.** Press the lid down. In its final 6° the spring load increases to a hidden 20–35 N at the front edge. Feel the growing push and watch the gap close. **More than 70 N on the lid bends the hinge permanently.** The limit uses the median over any 0.1 s of the net pushes from robot and tool contacts on the lid, added together. Both jaws count separately in a squeeze. Hold the lid within 1.5° of shut, with at least 1 N of downward contact on its front strip or pad, while turning the seated key back through a continuous 85°. The strike is hidden under the front strip beside the bow. Its position varies by up to 25 mm in either direction along the edge. The pad slides along the unloaded strip. A downward front-edge load of at least 1 N seats its slide brake; release the pressure to reposition it. Press gently and compare the gaps under its two ends. The lower end is on the side where the push is too far from the strike. Move the pressure toward the higher end and probe again. Keep the centre of downward pressure on the lid within 12 mm along the edge of the hidden strike throughout the turn. A misplaced press twists the front edge and the latch misses without damage. The tray must be back and the sleeve filed for this stroke. Losing pressure, alignment or seating interrupts the stroke. Turn back to the open stop, reseat as needed, and repeat. When the latch catches the lid stays shut after release. A prematurely locked box can be opened again.
7. **Key in the dish.** Withdraw the key and set it inside the dish, supported by the dish with its shoulder inside the rim. Leave the lid locked and the sleeve and loaded tray in place.

For placements, support contact must exceed 0.05 N for each coin, the sleeve and the key, and 0.5 N for the tray. Release means no vacuum attachment to the placed part and no robot or tool contact of 0.5 N or more with it. Leave every part released, the vacuum off and every part still (below 1 cm/s and 0.1 rad/s) throughout the last 1 s. For that second the box centre must stay within 25 mm of its starting position horizontally and its tilt below 5°; its yaw is free. No workpiece may ever touch the room floor with a 0.1 s median push above 0.5 N. Contact readings for these checks are net pair pushes over the record's 1/30 s samples. The workpieces must remain dynamic with gravity and only declared joints.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the desk
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
