# Gas chromatograph inlet: septum, ring nut and glass liner

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change the septum and the glass liner of the gas chromatograph's inlet: take out the old ones, push the liner with the blue
band home on its seal, and close the inlet again with the new septum in it.

The robot stands at a bench in an analysis laboratory (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- The gas chromatograph is let into the bench in front of the robot; it is cooled down. Its steel **deck** plate lies on the
  bench top, and in the deck a round **well** opens upwards. Everything of the inlet sits in this one well, one part under the
  other, and comes out upwards. From the top:
- The **septum nut**, a polished steel cap nut: a hexagon 25 mm across flats on a wider round flange. Its top is 20 mm below the
  deck, and there is about 6 mm of room between its corners and the well's wall. It has a small needle hole in the middle.
- Under it the old **septum**: a grey rubber disc, 12 mm across and 3 mm thick, sunk in a round seat in the collar of the ring
  nut, with 2 mm of room all round its edge. It sticks to its seat. It has a needle hole in the middle.
- The **ring nut**, brass, 34 mm across, round, with no flats: it lies in a nest that is only a little wider than itself. In its
  top face, beside its collar, it has two slots on opposite sides (3.5 mm wide from inside to outside, 4 mm deep). It is oily
  and slippery.
- Under the hollow ring nut the old **liner**, a brown glass tube, 6.5 mm across and 75 mm long. It stands in a narrow bore in the
  nest's floor. It was never pushed home (that is why the peaks were broad): about 8 mm of it stand out of the bore. A seal
  ring in the bore grips it.
- Both nuts have ordinary right-hand threads: they open counter-clockwise, seen from above. Each breaks loose at a torque of its
  own and then runs more easily. After one and a half turns (540°) a nut is off its thread and can be lifted out; before that it
  does not move upwards. Set back straight on its seat, its thread catches, and one and a half turns clockwise bring it to its
  stop.
- Beside the inlet: a white **rack** with three liners standing in a row, a few millimetres apart: the **new liner** with the
  blue band stands in the middle, between a red one and a yellow one that are for other instruments; a glass **beaker** on a red
  coaster, for broken glass; a yellow waste **bin**; a small blue dish with the white **new septum** on a low stand; a green **mat**
  for the nuts.
- The new liner goes into the same bore (0.6 mm wider than the liner, its mouth chamfered), all the way down: the seal ring in
  the bore resists over the last stretch, and a liner that is home on the seal at the bottom ends a few millimetres below the
  bore's mouth.
- A tool station (a black box with brush seals on a white cabinet) stands beside the bench. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed
  and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm).

Success is judged on the episode:

- **New liner home:** at the end the liner with the blue band stands in the bore on its seal: its lower end within 0.5 mm of
  the seal's height and within 0.6 mm of the bore's axis, leaning at most 1°.
- **Ring nut and septum nut back:** both nuts have been off their threads, are on them again, turned to within 20° of their stops, and
  lie on their seats (within 0.5 mm).
- **New septum in its seat:** the white septum lies flat in the seat in the ring nut's collar: its underside within 0.4 mm of the
  seat's floor, leaning at most 3°.
- **Old parts:** the old septum lies in the yellow bin. The old liner is in the beaker (its middle and its lower end inside the
  walls, its middle not above the rim) and was set down, not dropped: when the robot let go of it for the last time its
  lowest point was at most 15 mm above the beaker's floor.
- **Glass whole:** glass breaks. On the old and on the new liner the robot never squeezes with more than 25 N (the load that two
  opposite sides put against each other), never pushes sideways with more than 15 N and never pushes down with more than 80 N,
  each averaged over any 0.1 s. The new liner never falls: it never moves faster than 0.4 m/s.
- **Other liners untouched:** the robot never touches the red or the yellow liner (never more than 0.5 N), and they end within
  2 mm of where they stood.
- **Released and still:** for at least the last 1 s of the episode the conditions on where the parts are hold, nothing of the robot
  or its tool touches any of these parts, and both nuts, the new septum and the new liner are still (speed below 1 cm/s, angular
  speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

None of the conditions on where the parts are holds at the start.

What differs from scene to scene: where the inlet, the rack, the beaker, the bin, the dish and the mat are, how the rack is
turned, on which side the red and the yellow liner stand, how both nuts are turned, how far the old liner stands out, and what is
hidden: at which torque each nut breaks loose, how hard the old septum sticks, how hard the seal ring grips the old and the new
liner, and how deep the seal at the bottom of the bore lies. The hidden values are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than
  180° in one request), so a larger rotation takes several requests. How far the wrist can turn at one place is
  limited by the arm's joint ranges.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 26 mm wide, about 9 mm thick at their tips, and reach 113 mm below the flange; they
  open to 80 mm. Each finger of a finger tool has its own position drive: `set_jaws` sets the opening, and closed on
  something wider than the commanded opening the fingers push with a force that grows with the difference (about 6 N per
  millimetre that a finger is held back), up to the tool's force limit; stopped by something while opening, they push outward
  the same way.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
