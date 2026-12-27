# Beaker onto the hot plate

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set up a heated stir and switch on the plate. Complete the following steps in order. Each new step must take place with the preceding setup still in place. If something was fitted early, remove and refit it when its turn comes.

1. **Uncover the plate.** A thin metal cover sits flush inside the outer rim. Its central paper label is porous. The hidden film holds with 8–14 N of upward pull until the cover rises 0.8 mm. Watch for the first lift and the release. Park the cover flat on the green mat, its centre within 9 mm of the mat centre, its underside within 2 mm of the surface and its tilt at most 3°.
2. **Put the stir bar in the beaker.** The narrow storage cylinder holds a white PTFE bar lying across its bottom. Its long axis is visible from above. The bore depth is hidden, 80–95 mm. Find the floor with depth sensing or guarded contact. The base magnet resists upward motion with a hidden 3–6 N until the bar rises 0.8 mm. Watch the bar clear the mouth. Place it inside the beaker before moving the beaker onto the plate. Both ends of the bar's centreline must be inside the bore (at least 2 mm inside the outer wall), at least 1 mm above the underside and at least 4 mm below the rim.
3. **Seat and orient the beaker.** The smooth steel beaker has a rolled, notched rim, colliding walls and a solid bottom. The visible buffer has no collision surface. The hidden filled mass is 1.6–2.2 kg. The fill level and any creep during a short lift give clues to the load. Keep its axis within 10° of vertical throughout the episode or the buffer permanently counts as spilled. Lower it inside the ceramic top's centring ring (1.5 mm radial play, 4 mm high). Its bottom centre must be within 1.5 mm of the ring centre and within 2 mm vertically of the top. Tilt at most 3°. Turn the notch toward the probe stand, within 6°. The ceramic permanently cracks if the total downward contact load exceeds the filled beaker's weight plus 30 N.
4. **Fit the glass lid.** A shallow lip fits inside the mouth. Its tongue fits the beaker notch within 3°. Lower it with the centres within 2 mm, the underside within 1.5 mm of the rim height and the two axes within 2°. The hole is off-centre. A squeeze or push over 15 N permanently breaks the glass.
5. **Insert the glass probe.** It stands in a tube with a hidden 3–6 N upward pull-out resistance. Feel the load and watch for release after 0.8 mm of lift. Lower the probe straight through the hole until its collar rests on top of the lid. The collar centre must be within 1.5 mm radially of the hole centre and its underside within 1 mm of the lid surface. The probe axis must be within 3° of the lid axis. More than 6 N lateral or 12 N downward contact load permanently breaks the probe.
6. **Set the heat.** Use the slot on the low selector on the housing. Push down through at least 2 mm of its 3 mm travel against a hidden spring (6–10 N to unlock). While depressed, turn in the permitted direction to the red mark, 90–200° along the dial from its start. The direction is hidden. A blocked direction loads the wrist in torsion while the index stays still. The pawl holds progress to within 1° and the red mark is the end stop. You can withdraw and re-engage the slot. More than 35 N on the selector permanently breaks it. Make the final press with the rest of the setup complete, align the index within 6° of the mark and release to less than 0.5 mm depression. The amber lamp lights with the complete, intact setup in place.

The damage limits use the median over a sliding 0.1 s interval. Each contact pair contributes its net push. The pushes from both jaws count together for a squeeze. Forces from the robot's contacting surfaces add together. The ceramic counts downward loads from all contacts. Check forces with the wrist sensor, and check seating, orientation and release with the cameras. Missed engagements can be retried. A dark crack appears on an overloaded part. A spill or fracture lasts for the episode.

For the last full second all six conditions must hold and the lamp must stay on. Release all objects and withdraw the hand. No suction attachment or robot/tool contact of 0.5 N or greater is allowed. Each part's reference point must stay within 1 mm of its place at the start of that second. All parts must remain dynamic under gravity. The film, magnetic hold, probe clip, selector and measured vacuum seal are the declared mechanisms.

The places of the beaker, plate, mat, storage cylinder, lid and stand vary across scenes, as do the initial orientations and the position of the red mark. The robot starts with the stock fingers. The orange-striped station mounts tools through its 250 × 150 mm opening.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is
  fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening (for a
  printed pair, the distance between the finger carriages, 0 to 80 mm), and closed on something wider than the
  commanded opening they push with a force that grows with the difference, up to the tool's force limit; stopped by
  something while opening, they push outward the same way.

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
