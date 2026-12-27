# Coffee grinder service: hopper, adjusting ring and burr

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the worn upper burr, remove the pebble, and return the grinder to service.

The green grinder is fixed to a café counter. A flat lid sits inside the amber hopper rim. The orange price sticker in its middle is porous. The hopper has four small dogs on the inside of its wall, under the lid, and a bayonet with a stop in one direction. Under the hopper, a recessed metal adjusting ring (the adjuster) has two round holes and a small central port. The adjuster opens a turn and a half from its original position. The hopper and the ring each carry a small index dot. Remember where it points when the part comes free: the part goes back in at that angle. For thread or bayonet entry, bring the part within 4 mm of the axis, under 2.5° tilt, with its underside between 2.5 mm below and 3.8 mm above its original seated height. A part brought back from its mat or tray catches within 9° of its release angle. If it misses, take the part over 40 mm above its original seat or more than 25 mm off axis and bring it back aligned. Alternatively, turn more than 5° towards closed through the entry (1–15° past it). Opening again releases the part at the end of its travel. Allow a third of a second for the guide to settle after it catches.

A round spring-loaded release pin stands on the housing beside the adjuster. Its bearing around the rim varies; look for its brass head from above. The pin stays at that bearing as the ring turns and climbs. Up, it locks the engaged ring in both directions at its current angle. Use the same mounted tool to hold the pin down and turn the ring. At thread release and at burr contact it must touch the ring and bear on the pin (over 5 mN of contact). It releases at 2.5 mm of depression, returns as soon as you lift, and bottoms at 7 mm. The spring force at release is hidden and varies from 5 to 9 N. Feel the rising load at the wrist and watch how far the head moves. You may stop, lift and re-engage at any angle.

Two green mats lie beside the grinder. Park the lid on the mat nearer the robot base and the hopper on the other. The blue parts tray has two supports for the adjuster. A pebble lies down the narrow feed throat. Put it in the small ochre bin. The brownish worn burr lies in its pocket. Dried coffee holds it until the upward pull reaches 32–36 N. Put it in the red scrap bin. A brittle white ceramic replacement rests on a pale stand. Once its notch clears the locating pin, its own weight and a light push suffice to seat it. Reassemble the adjuster, hopper and lid.

The grinder and dishes change position between scenes. The index orientations and the spare burr's orientation also vary. The bayonet direction and thread hand are hidden. A short test turn and the movement of each index show which way opens it. The exact residue force is hidden and can be felt at release. With the replacement installed, the burrs touch at a new, hidden point between 20° and 140° of opening from the original seat. The dots show part rotation. Find contact by turning in small steps until the turning torque rises at the wrist and the ring stops following.

Meet the following conditions. States 1–10 are credited in this order: each must hold at some moment after the one before it was reached. Positions refer to the centre of a part’s underside. For stages 1–6 release each part, with vacuum detached and every robot or tool contact pair on that part at or below 5 mN.

1. Park the lid flat on its mat, within 12 mm of centre, 3 mm of the mat surface and 5° of upright.
2. Unlock and park the hopper on its mat to the same tolerances.
3. Hold the release pin down while turning the ring free, then park it in the blue tray to the same tolerances, measuring height from the supports.
4. Leave the pebble in its bin, within 23 mm of centre and between 1 mm below and 17 mm above its floor.
5. Leave the worn burr in the scrap bin, within 19 mm of centre and in the same height range.
6. Release the replacement with its centre within 1.5 mm of the axis and 0.8 mm of the shoulder, tilted at most 2°, with the notch within 6° of the pin.
7. Engage the adjuster. Hold the release pin down and turn until the burrs touch, within 5° of the hidden stop, after seating the replacement.
8. Open the ring by 90° ± 12° from that stop, measured on the ring itself. Keep it engaged, within 1.5 mm of the axis and 1 mm of its threaded height at the setting, tilted at most 2°. Allow for free movement on reversing the turn. Let the pin rise to within 0.5 mm of its up position and lock the setting.
9. Engage and lock the hopper within 5° of its stop, 1.5 mm of the axis and 1 mm of its seated height, tilted at most 2°.
10. Replace the lid within 3 mm of the hopper axis and 1.5 mm of its land, tilted at most 2°.
11. Throughout the episode keep robot and tool contact loads within 100 N on the grinder body (housing, foot, chute, catch cup, throat, burr pocket with pin, threaded bore), 50 N on the lid and **25 N on the brittle replacement**. For each contact pair take the net push averaged over 1/30 s. Add the loads from both jaws and other contacting robot or tool bodies. For the grinder body use the smaller of that direct load and the net wrist force. The limit applies to the median over every 0.1 s. Exceeding 25 N permanently damages the ceramic. While the engaged ring bears on the new stop (within 1°), more than **1.0 N·m** of closing torque for longer than 0.1 s also chips it permanently. This is the wrist moment about the ring axis during direct robot or tool contact with the ring, sampled every 1/30 s. The loaded thread's running drag is about 0.40 N·m. Loading the release pin or its bottom stop above **40 N**, or applying more than **6.0 N·m** of turning torque in either direction while the pin locks the engaged ring, permanently bends the pin and loses the episode. Both limits use the median over every 0.1 s. Sum the net contact-pair loads on the pin from all contacting bodies. Use the wrist moment about the thread axis for locked-ring torque during direct contact with the ring.
12. Keep all six service parts and the captive release pin off the floor throughout. Floor contact or an underside centre below world z = 0.05 m counts as a fall.
13. Hold conditions 4–6 and 8–10 for the final second. Release every part and turn off vacuum. Robot and tool contact with each part must stay at or below 5 mN. Each part must stay within 2 mm and 2° of its pose at the start of that second.
14. All parts must remain dynamic with gravity enabled. Only the declared mechanical joints and the station's modeled vacuum seal are permitted. Release the seal before finishing.

World z points up. Positions are in metres, times in seconds and angles in degrees. Quaternions use (w, x, y, z). The TCP is the working point of the mounted tool. At zero yaw the jaws close along world y and the tool points down. A yaw of 90° turns the jaw travel to world x.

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
