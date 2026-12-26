# Stockpot into the sink

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Lower the full stockpot from the hob into the sink, touching it only by its handles and keeping it level.

Two robot arms stand side by side on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on), both facing
+x: the right arm and, to its left (toward +y), the left arm. `use_arm right` or `use_arm left` selects the arm that the
following requests drive (the right arm at the start); the other arm keeps its last pose and keeps holding whatever it
holds. The two arms are real bodies: keep them out of each other's way.

- In front of the arms, between them, a black glass hob (240 mm along x, 300 mm along y, 6 mm thick, its top at
  z = 0.806) stands on the counter, centred at (0.39, 0). On it stands a full stockpot of soup, just off the boil:
  240 mm across, 200 mm tall, open at the top, centred on the hob (± 10 mm). How heavy it is (soup and all) is not
  reported: between 5.8 and 6.6 kg, handles included.
- The pot has two loop handles, one toward each arm (toward −y and +y, give or take 4°), 150 mm up its wall (the
  underside of each handle's bar is 150 mm above the pot's base). A handle is a steel bar 46 mm long (along the wall),
  6 mm thick and 10 mm tall, whose inner face is 8 mm off the wall, joined to the wall by two posts 6 mm wide at its
  ends (their middles 20 mm either side of the handle's middle). Below the bar there is nothing but air.
- Each handle is riveted on. What one handle's rivets hold is not reported: less than the whole pot weighs, more than
  half of it. Pulled or pushed, up or down, harder than that (averaged over half a second), the handle comes off.
  What counts is the push up or down that the wrist sensor reads: on a sloping surface squeezed against the bar it can be
  more than the weight carried.
- Beyond the hob (toward +x) a stainless sink is set into the counter: its basin, 280 mm along x and 360 mm across,
  centred at (0.66, 0), is 160 mm deep (its floor at z = 0.640, its rim flush with the counter top), with a drain in
  the middle of its floor.
- The pot is hot: only its handles may be touched, and it must not touch the counter or the sink's walls.
- Each arm has its own tool station (a black box with brush seals on a grey pedestal) beyond its end of the counter.
  Both arms start with their stock fingers (T00). At its station an arm gets the stock fingers back
  (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`): the active arm goes to
  its own station. The prints of both arms count toward one limit; a design used on both arms is printed twice. No
  object here can be held by a vacuum cup.

Success is judged on the episode:

- **In the sink:** at the end the pot stands on the sink's floor: the middle of its base within 30 mm of the drain's
  centre, its base within 2 mm of the floor, tilted at most 2°.
- **Never tilted:** the pot never tilts more than 5° (the soup).
- **Handles on:** neither handle ever comes off (each stays within 3 mm of its place on the pot).
- **Only by its handles:** nothing of either arm or its tools ever touches the pot itself. Here and below, a touch
  counts from 0.5 N.
- **Not on the counter, clear of the sink:** the pot never touches the counter or the sink's walls.
- **Released:** for at least the last 1 s of the episode nothing of either arm or its tools touches the pot or its
  handles, and the pot stays put (it moves at most 2 mm).

None of these conditions holds at the start.

What differs from scene to scene: where the pot stands (± 10 mm in x and in y) and how it is turned (± 4°), how heavy
the pot is (5.8 to 6.6 kg) and what one handle's rivets hold (40 to 47 N). The pot's mass and the rivets' strength are
hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the counter top is at z = 0.80; the right arm's base is at
  (0, −0.32, 0.812) and the left arm's at (0, +0.32, 0.812), each on a riser plate. Quaternions are (w, x, y, z).
- `observe` reports the active arm in its usual fields (joints, TCP, hand pose, jaw opening, tool, wrist force/torque)
  and both arms under `arms` (`right`, `left`); `arm` names the active one. In the contact names, the left arm's links
  and tools are `robot:L.<link>` and `tool:L.<tool>`. Each hand carries a wrist camera: `wrist` (right) and
  `wrist_left`.
- `move_hand` moves the working point (TCP) of the active arm's mounted tool: for the stock fingers the centre between
  the pads, for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's
  axis). The tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; at
  `yaw_deg = ψ` a finger tool's jaws close along world (−sin ψ, cos ψ, 0). Both arms face +x, so `move_hand` accepts a
  yaw within 170° of 0. `tilt_deg` (at most 75°) tilts the tool axis about the jaw axis: at yaw ψ, a positive tilt
  leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- Each hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening,
  and closed on something wider than the commanded opening they push with a force that grows with the difference, up
  to the tool's force limit; stopped by something while opening, they push outward the same way.
- A station's box opening is 250 mm along world x and 150 mm along world y and the box is 270 mm deep; the hand enters
  it from above pointing down, its long axis along world x, with the jaws fully open. A design too wide for that
  opening is refused before it is printed (`max_reach_mm` in `./robot spec`).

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
