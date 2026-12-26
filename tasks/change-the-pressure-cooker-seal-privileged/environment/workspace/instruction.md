# Pressure cooker lid: sieve cap, blocked vent and sealing ring

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Change the sealing ring of the pressure cooker's lid and clear its vent: the worn ring into the bin, the pea out of the vent, the
new ring pressed into its groove, then the clamp plate, its nut and the sieve cap back in place.

The robot stands on a kitchen counter (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- The aluminium lid of a pressure cooker lies upside down in a round wooden stand, its inside up. It does not move. A steel rim
  stands all round it: whatever works inside has to come from above, over the rim.
- Inside the ring there are three things on the lid: a flat round steel sieve cap with small holes in it, a red post (the safety
  valve), and a blue clamp plate with a round collar.
- The sieve cap covers the vent, a short brass tube through the lid. It is clipped on: between its lower edge and the lid a low slot
  is open all round. It lets go of a straight pull upwards that is hard enough; its sides are glossy. To put it back, lay it on
  the vent (its springs hold it about 1 mm above its seat) and press it down until it clicks and stays down. It is used again.
- The clamp plate is a flat piece that reaches over the sealing ring towards the rim: while it is on, the ring cannot come out. A
  steel hex nut holds it on a stud of the lid. The nut sits at the bottom of the plate's collar, with little space
  round it, and it is captive: it stays in the plate when the plate is lifted off. It has an ordinary right-hand thread and turns
  against a friction torque. Loosened by one full turn (360°) it is off the thread, and the plate lifts off the stud. To put the
  plate back, set it over the stud as it was and turn the nut clockwise: after about 20° the thread catches and the friction torque is
  back, and just under one more turn brings the nut to its seat, a stop. This holds however far the nut was loosened. Until the thread catches
  the plate lies loose and can be knocked round; from then on it is held as it lies.
- The worn sealing ring (dark, a flat ring much wider than the hand opens) lies in a groove round the lid, its top a little below the
  groove's edge. Two short gaps in the groove's outer wall, opposite each other and deeper than the groove, are the only places to get
  under it. It is stuck; it lets go of a straight pull upwards.
- A dried pea is wedged deep in the vent's narrow hole, where it is dark and hard to see. Pushed from above hard enough it lets go and falls through the
  lid into the round drip tray under the stand.
- The new ring (white, the same size) lies on a round teal holder, turned by some angle. Each ring has one notch in its outside, and
  the lid has a small brass pin in the groove's outer wall: the ring only goes down into the groove when its notch is over the pin.
  The new ring is springy: in the groove's mouth it lies a little above its seat, its top already just below the groove's edge, and
  pressed at one or two places it goes down there and comes up again when let go. It snaps home, and stays, only when it is pressed
  down flat all the way round at the same moment (with gaps of no more than 60° between the places pressed on). Its two faces are
  alike: either may be up.
- An olive mat with a round cork on it is for the parts that are used again; a grey bin is for the worn ring. A grey tool-station
  cabinet with a black box on top (orange rim stripes) stands next to the counter. The robot starts with its stock fingers (T00). At
  the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed and mounted
  (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Worn ring in the bin:** its centre inside the bin's inner footprint, below the bin's rim.
- **Vent clear:** the pea lies in the drip tray (its centre inside the tray's outline, below the tray's rim).
- **New ring in its groove:** its axis within 0.8 mm of the lid's axis, its notch on the pin (within 3°), and flat: no point of its
  underside more than 0.5 mm above (or below) the groove's floor.
- **Clamp plate on:** back over the stud as it was at the start, within 1 mm sideways, 0.5 mm in height, 1° of tilt and 10° of yaw.
- **Nut at its seat:** on the thread again and turned back to within 30° of its seat, after having been loosened by at least 360°.
- **Sieve cap clicked on:** on the vent again (within 2 mm sideways and 0.4 mm in height) and clicked, after having been off.
- **Nothing damaged:** the robot and its tools never load the worn ring with more than 45 N (it would tear, and its bits would stay in
  the groove): all contact forces on it add up, those of both jaws too. They never press on the new ring with more than 200 N, or on
  the vent (its brass tube and the raised boss round it) with more than 60 N: what counts here is the smaller of the contact force on
  it and the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s. All three hold as the median over any 0.1 s,
  at any time in the episode.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool touches a
  part (cap, plate, nut, rings, pea), no vacuum is switched on, and the sieve cap, the clamp plate and the new ring are still (speed below 1 cm/s, angular
  speed below 0.1 rad/s).
- **Nothing dropped:** no part ever touches the floor.

Progress is counted in this order, each step from the time of the one before: cap off, pea in the tray, plate off, worn ring in the
bin, new ring laid in, new ring flat, plate on and nut at its seat, cap clicked on. Success does not depend on the order.

At the start the cap, the plate and the nut are in place, the worn ring is in the groove and the pea in the vent.

What differs from scene to scene: where the lid, the holder, the bin and the mat stand, how the lid is turned, how the new ring lies on
its holder, how the nut's flats lie; how hard the cap holds and how hard it clicks on, the nut's friction torque, how hard the worn
ring sticks, how hard the new ring springs back, how deep the pea sits and how hard it is wedged. These forces, the torque and the
pea's depth are hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on the counter.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm.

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
