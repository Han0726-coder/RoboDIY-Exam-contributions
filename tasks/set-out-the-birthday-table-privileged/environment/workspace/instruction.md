# Birthday table: cake, candle, wine and muffins

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Finish the birthday table: take the cover and the baking ring off the cake, stand the candle in the birthday colour in the
holder on the cake, pull the cork out of the wine bottle onto the saucer and the hot muffin tray out of the oven onto its
door.

The robot stands on a riser plate on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on). On the counter
round it:

- **The cake:** a berry cake on a round gold board, in front of the robot. It is still in the thin stainless baking ring
  it was made in; the cake stands a few millimetres above the ring's rim, with 3 mm free all round. The ring sticks to the
  cream: it comes up only once it is lifted (or pushed) harder than it sticks, and how hard it sticks is not reported. On
  the cake stands a small white flower: the candle holder, with a hole a little wider than a candle. The cake and the
  holder do not move; the cake is soft and must not be pressed hard.
- **The cover:** a clear, round acrylic cover stands over the cake and the ring. It is wider than the stock fingers open.
  Its top is flat and smooth, without a knob; somewhere near the middle a round yellow paper sticker is stuck on it.
  Paper is porous: a suction cup does not seal on it, not even in part.
- **The mat and the sink tray:** a round blue mat, to the robot's right, is the place for the cover; a square steel tray
  with a low rim, to the robot's left beside the oven, is the place for the ring.
- **The candles:** a violet box full of candles in several colours, in rows of five, 7 mm of air between neighbours. The
  birthday colour is the colour of the large candle on the greeting card that stands behind the cake. Exactly one candle
  in the box has it. The other candles do not move.
- **The wine:** a full bottle of red wine (2.8 kg) stands free on the counter. Its cork is flush with the bottle's lip, with
  a gap of 3 mm between it and the glass all round. It is stuck: it gives only once it is pulled (or pushed) harder than
  it grips the glass, which is not reported; then it slides. Cork does not seal for a suction cup. A white saucer stands
  next to the bottle.
- **The oven:** a toaster oven, to the robot's left, its opening toward the middle of the counter and its door open: the
  door lies just below the level of the rack. On the rack, a few centimetres inside, sits a muffin tray with six muffins;
  its front margin has a handle slot (30 x 18 mm, the longer side across). Baked-on grease holds the tray: it slides only
  while it is pulled harder than the grease and its friction hold; how hard the grease holds is not reported. The
  opening is too low for the robot's hand. Everything is hot: the robot's own fingers and arm must not touch the tray, and
  nothing of the robot or its tool may touch the oven's walls or its rack. The tray's thin rim bends when it is pulled
  too hard.
- **The tool station:** a cabinet with brush seals, striped in orange, beside the counter. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm). A design
  can be a suction cup (see the printer's documentation): of all the parts only the cover is smooth enough for a cup to
  seal on.

Success is judged on the episode. At the end:

- **Cover on the mat:** it stands on the mat, its middle within 14 mm of the mat's middle, its lower edge within 1.5 mm of
  the mat's top, tilted at most 2°.
- **Ring in the sink tray:** its middle within 20 mm of the sink tray's middle along x and along y, its lower edge within
  5 mm of the tray's floor, tilted at most 5°.
- **Candle in the holder:** the candle in the birthday colour stands in the hole of the holder on the cake: its lower end
  within 3 mm of the hole's axis and within 3 mm of the hole's floor (2 mm above the cake's top), tilted at most 10°.
- **Cork on the saucer:** the cork's middle is within 50 mm of the saucer's middle (across) and between 2 mm below and 30
  mm above the saucer's floor.
- **Bottle standing:** the bottle is tilted at most 10°, and it never tilted more than 30° (no wine spilt).
- **Muffin tray on the door:** the tray lies on the open door, entirely out of the oven: its back edge at least 5 mm in
  front of the oven's front, its front edge on the door, its underside within 3 mm of the door's top, tilted at most 5°.

And over the whole episode:

- **Cake not pressed:** the robot and its tool never press on the cake and the holder with more than 10 N (the push on
  them, averaged over 1/30 s, as the median over any 0.1 s). What the candle, the ring or the cover press on them does not
  count.
- **Tray only by a tool:** the robot's arm, hand and stock fingers never touch the muffin tray (a printed tool may), and the
  tool never pulls or presses on it with more than 30 N (the push on it, averaged over 1/30 s, as the median over any 0.1 s).
- **Hot oven untouched:** nothing of the robot or its tool touches the oven's walls or its rack (the open door may be
  touched).
- **Nothing dropped:** the cover, the ring, the candle, the cork and the muffin tray never touch the counter or the floor,
  nor the bottle the floor.
- **Released and still:** for at least the last 1 s of the episode all these parts are in their places, nothing of the
  robot or its tool touches any of them or the bottle, no vacuum holds anything, and each moves at most 2 mm.

A touch counts from 0.5 N; a touch of the candle or the cork, which weigh only 0.08 N each, from 0.07 N.

You may do the jobs in any order the scene allows.

What differs from scene to scene: where everything stands on the counter (by a centimetre or so), where the sticker is on
the cover, where the holder stands on the cake, the birthday colour and where its candle stands in the box, how far the
muffin tray sits inside the oven. Hidden, not reported in either mode: how hard the ring, the cork and the grease hold.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the counter
  top (z = 0.80); +x points forward from the robot, +y to its left. Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x. At `yaw_deg = ψ` a tool's x axis (for a finger tool, across the finger's width) points
  along world (cos ψ, sin ψ, 0) and a flange tool's y axis along world (sin ψ, -cos ψ, 0). `tilt_deg` tilts the tool axis
  about the jaw axis. A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist flange.
  The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the
  flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on
  something wider than the commanded opening they push with a force that grows with the difference, up to the tool's
  force limit; stopped by something while opening, they push outward the same way.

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
