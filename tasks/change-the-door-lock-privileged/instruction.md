# Door lock change: rose, clamp screw and cylinder

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the door cylinder, cycle the edge bolt and secure the rose.

A paneled door lies outer side up on trestles in the hallway. A round steel security rose sits flush near the edge. Two captive slotted screws share a thin stamped keeper beneath the rose. Its guided ends move with their respective screws. A small mechanical dial beside the rose shows movement of the replacement clamp shoe. At the door edge, the bolt enters an opaque bench strike. A white index on its roof shows load on the spring feeler inside. The raised, ribbed crest in the middle interrupts a seal. Beneath the rose, the brass cylinder face lies flush with its case. Its key bow stands in a narrow recess, with a small service bore on either side. The other recess contains a hex head far below the surface. The matching replacement, with its own key, stands on a teal pad. The red bin is for scrap.

The door, pad and bin positions, profile orientation, screw-head angles and pocket depth vary. Both rose screws have ordinary right-hand threads. The clamp screw’s thread hand, fastener resistance, free key direction and cylinder extraction force are hidden. The cam must turn inside the old shell before the shell can slide out. An axial pull above 3 N can make the key slip in its plug, and once drawn out by 8 mm it no longer turns the plug. Set back on the plug within 2 mm both axially and sideways, tilted at most 15° and turned within 15° of the slot (or half a turn round), it engages again. The asymmetric toe on the replacement fits only one way. Its cam has a separate hidden insertion angle, between 16° and 78° from rest in the free direction. When the toe is in the guide but the cam is out of line, the shell meets a firm stop 6–10 mm above home. Unload the stop, turn the key a little in its free direction and try again. A drop in shell height marks the opening. Once aligned, the final sliding fit takes 3–8 N of downward push. Both keys turn in the same free direction and take 0.15–0.35 N·m in free travel. Watch the wrist force and torque as you take up the play. A side load rises when the bow cannot centre itself, and torque rises against a turn stop. The old key does not move the bolt; the new one does once the replacement sits at its stop and the clamp is seated.

Complete the following operations in this order. Each one counts only after the one before it; a state reached early counts if it still holds then.

1. Back out both rose screws through at least 720° each until the rose releases. Alternate sides and check the rotation of each slot as you go. The keeper’s ends must travel together on removal and refitting (condition 18).
2. Lift the rose free and move its centre at least 80 mm sideways from its recess.
3. Turn the old key at least 84° in the free direction to align the cam.
4. Loosen the clamp screw through at least 720° and release the cylinder.
5. Extract the old cylinder and put its whole shell inside the red bin, below the rim. The tolerance at the walls, floor and rim is 1 mm.
6. Seat the replacement at its stop. Its bottom must be within 0.65 mm of the seat depth and 0.75 mm laterally from the axis, with tilt at most 1.5° and profile yaw error at most 3°.
7. With the clamp backed out at least 720° and the replacement fully seated, tighten to secure it with its key still in place. The new shoe’s first-contact angle is hidden and varies between 72° and 306° of loosening from the old seat. The shoe comparator has an arbitrary unloaded reading, anywhere on the circular scale, and a hidden gain of 3–9 dial degrees per screw degree after pickup. Read the pointer before loading. Each small division is 8°, with a long mark every five divisions. Compare successive readings while turning. The dial stays put in free travel, then advances counter-clockwise and spindle resistance rises. Leave the pointer 6–8 small divisions (48–64°) ahead of the unloaded reading, including after releasing the turning load. Crossing the top of the scale continues through zero. Below 48° of rise the shoe releases. Condition 19 gives the permanent overload limits.
8. Turn the replacement key at least 76° in its free direction, extend the clamped bolt at least 18 mm and prove contact inside the bench strike. If the plug was already turned past 18 mm of nominal throw when clamped, the tailpiece must come back into the first 18 mm before the retracted bolt follows (21 mm nominal throw per 90°). The hidden first-touch depth varies from 18.4 to 20.2 mm of throw. The white index rests at zero in free travel. As the bolt meets the feeler the tongue stops advancing, torque rises, and the index moves 0.8 mm per newton. Watch the strike or wrist camera while taking short turns near the pocket back. At the first load mark (1 N) contact is proved. The next mark is 3 N. Reverse after establishing contact. Winding the key through a full quarter-turn can bend the feeler (condition 20).
9. Return the new key to within 6° of rest and the bolt to within 2 mm of fully retracted.
10. Refit the rose. Its centre must be within 1 mm laterally, its underside within 0.4 mm of the ledge, its tilt at most 1°, and its turn within 4° of how it lay at the start (or half a turn round).
11. Retighten both screws to within 30° of their seats, securing the rose.
12. Leave the old shell in the bin, the new one seated and clamped, its key and bolt returned, and the rose secured. For the final continuous second, release vacuum, keep the robot and its tool clear of the keys, cylinders, bolt, rose and fasteners (a gap of less than about 1 mm counts as touching), and leave every workpiece moving slower than 0.01 m/s and 0.10 rad/s.
13. Do not press on the door or on either key bow with more than 150 N. The door includes its lock case and every wall, ledge, floor and washer in the recesses. What counts is the smaller of the largest net contact-pair push of the robot and its tool on them (a push through another part, such as a cylinder, its cam, a screw or the rose, is not counted) and the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median over any 0.1 s, at any time in the episode.
14. Keep every workpiece off the hallway floor throughout. A net floor contact-pair push above 0.5 N in a 1/30 s sample counts.
15. Keep the old brass key intact. While it is in its plug, more than 6 N across its axis or more than 0.8 N·m about that axis snaps it permanently. For side load, project each contacting robot link or tool body's net push onto the plane perpendicular to the plug axis and add the magnitudes. Both jaws count in a squeeze. Turning torque is the net moment of those contacts about the plug axis, in either direction.
16. Keep the replacement key intact under the same 6 N and 0.8 N·m limits, including while it stands on the pad.
17. Keep the die-cast replacement cam intact. More than 25 N of axial load against its insertion stop breaks it permanently. Each break limit uses the median of three successive 1/30 s contact averages (0.1 s). Compare the wrist readings with the movement of the bow and shell. A broken key leaves its blade in the plug. A broken cam loses its insertion stop. A fracture fails the run even if later operations succeed.

18. Keep the rose keeper intact. In the first 720° of travel from each seated head, more than 360° difference between the two heads permanently bends a retaining tab. Each end rests on its stop beyond 720°, so count each head only between 0° and 720°. Compare the two slot rotations from their seated positions. A 360° lead represents 0.70 mm of mismatch. A bent keeper releases the rose and cannot hold it down again.
19. Keep the replacement clamp shoe intact. Either more than 100° of needle rise from its unloaded reading (12½ divisions) or more than 36° of actual screw travel past first contact strips its zinc boss permanently. The latter equals 0.10 mm on the 1 mm pitch spindle. The needle springs back to its unloaded reading and the shell loses its restraint. The keeper and shoe limits use the median of three consecutive 1/30 s travel samples. Read the dial with the indicator or wrist camera.
20. Keep the strike feeler intact. Above 8 N between the bolt and feeler, the spring leaf takes a permanent set. Its white index stays at the red mark and the bolt loses the measuring stop. Both the 1 N proof and the 8 N limit use the median of three consecutive 1/30 s net contact-pair pushes. The fixed strike housing also counts as part of the door for condition 13.

Coordinates are in metres in the world frame, with Z up. Positive yaw is counter-clockwise seen from above. Loosening angles count from the original seated position. Replacement shoe compression counts from its own first contact. The fasteners stay captive as they turn.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2100 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
