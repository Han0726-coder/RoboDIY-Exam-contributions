# Digestion run: stir bar, sample tube and sealed lid

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Make the digestion vessel ready for the next run: unscrew and lift its lid, move the used stir bar from the vessel's
floor to the wash tray, put the clean stir bar in, take the orange-capped sample tube out of the rack, take its cap off,
hang the open tube in the vessel's holder ring, then put the lid back and screw it down.

The robot stands on a bench in an analytical chemistry lab (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A black fixture plate on the bench carries a tall stainless microwave digestion vessel. Its raised rim forms a recess
  round its top face; in it sits a steel lid that closes the vessel. The lid lies flush with the rim top, with very little
  side play, so nothing can get under its edge; lifted or lowered tilted, it binds in the recess. A paper label is stuck
  on the lid's top; a vacuum cup does not seal where its lip lies on paper.
- Two slotted cheese-head screws hold the lid down. Their heads sit just below the lid top, in two open slots at the
  lid's edge; each head has a screwdriver slot across it. Each screw is either right-hand (it loosens counter-clockwise seen
  from above) or left-hand (it loosens clockwise), and nothing visible tells them apart. Both are screwed down to their
  seat: turned the tightening way, a screw does not move at all; turned the loosening way, it turns against a friction
  torque. The lid is free to lift only after both screws have been loosened by at least two full turns (720°); it is
  held again once it is seated and both screws are turned back to their seat. The screws stay in the vessel.
- Under the lid a round counterbore goes down along the vessel's axis and ends at the blue holder ring, a ledge that
  carries a sample tube by its collar. Through the ring a deep, narrow PTFE-lined bore goes on to the vessel's floor. The
  used stir bar, a small rounded PTFE rod stained brown, lies on that floor. With a tube hanging in the ring, nothing
  gets past it.
- A white, clean stir bar of the same kind lies in the dark grey tray on the bench. Both are slippery. The larger blue
  tray is the wash tray.
- A white rack holds six sample tubes, one in every well. Each tube's screw cap stands in a round pocket of its own, its
  top just below the rack's top face, with only a narrow gap all round it. Five caps are blue (these tubes do not move);
  one is orange. That tube hangs loose in its well by its collar.
- The sample tube is a round quartz tube with a hexagonal foot, a collar near its top and, above the collar, a plain
  neck that the cap covers. The cap is slippery PTFE: however hard they squeeze, flat finger pads slip on it before its thread
  gives. It has a hexagonal key recess in its top, vented through its bottom, so no vacuum holds on it. Until the cap
  is turned, the flats of the recess line up with the flats of the foot. The thread is right-hand (it loosens
  counter-clockwise seen from above) and turns against a friction torque; it lets go once the cap has turned 150°
  relative to the tube. The cap does not rise on the thread: it then sits loose over the neck and must be lifted off.
- A round grey decapping stand is bolted to the bench. Down in its hole is a hexagonal socket that takes the foot of a
  tube and keeps it from turning; six orange marks on its top face point the way the socket's flats face.
- A green tray stands ready for the cap.
- A light-grey tool-station cabinet with a black box on top (blue rim stripes) stands beside the robot; it is deep
  enough for long tools. The robot starts with its stock fingers (T00). At the station the robot gets the stock fingers
  back (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Used stir bar in the wash tray:** the centre of the brown bar at least 2 mm inside the blue tray's inner walls,
  between the tray's floor and its rim.
- **Clean stir bar in the vessel:** the centre of the white bar inside the bore, at most 5 mm above the bore's floor.
- **Cap in the green tray:** unscrewed, its centre inside the tray's inner footprint, its lowest point within 4 mm of the
  tray's floor (lying any way).
- **Tube in the holder ring:** the open tube's collar within 1 mm of the ring's height and within 2 mm of the vessel's
  axis, the tube tilted less than 3°.
- **Tube handled gently:** once its cap is unscrewed the tube is never tilted more than 15°; while its foot is inside the
  vessel it never moves down faster than 5 cm/s, averaged over any 0.1 s (`speed` in `move_hand` is an average too: in
  the middle of a move the hand goes 1.5 times as fast), and it is never pressed against the vessel with more than 25 N
  (its net push on the vessel, averaged over 1/30 s, as the median over any 0.1 s).
- **Lid closed:** on its seat within 0.4 mm, its axis within 1 mm of the vessel's axis, tilted less than 1°, its slots
  lined up with the screws (yaw within 6°, modulo 180°).
- **Screws tight:** both turned back to within 30° of their seat after having been loosened (the lid held again), each by
  at least one full turn (360°) after the lid is back on its seat.
- **Vessel intact:** the robot and its tools never press on the vessel with more than 25 N (the net push on it, averaged over
  1/30 s, as the median over any 0.1 s). Every part of the vessel counts, inside and outside; the lid, the screws and the
  black fixture plate do not.
- **Released and still:** for at least the last 1 s of the episode the bars, the cap, the tube, the lid and the screws are
  as described above, nothing of the robot or its tool touches a bar, the cap, the tube or the lid (a touch counts from
  0.04 N, the weight of a stir bar), no vacuum holds one, and all are still (speed below 1 cm/s, angular speed below
  0.1 rad/s).
- **Nothing dropped:** no stir bar, nor the cap, the tube or the lid, ever touches the floor.

Neither stir bar, nor the cap, the tube or the screws are as required at the start.

What differs from scene to scene: where the vessel, the rack, the stand and the trays stand, the bore's width and depth,
the depth of the holder ring, the stir bars' length and rotation, the clean one's place in its tray, which well holds the orange-capped tube and how it is
turned, how the stand is turned, the lid's rotation and the orientation of the screw slots, the friction torques of the
screws and of the cap, the spot of the paper label, and each screw's thread hand. The friction torques, the thread hands,
the label spot and the depth of the holder ring are not reported in either mode. The cameras show the label and, once the
lid is off, the ring; nothing shows the torques and the thread hands.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.872), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A printed design must fit the printer's build volume (`printer.md`). A finger
  tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something wider than the
  commanded opening they push with a force that grows with the difference, up to the tool's force limit.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 2000 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
