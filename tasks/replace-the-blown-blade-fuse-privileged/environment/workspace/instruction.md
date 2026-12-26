# Replace the blown blade fuse

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the blown fuse in the fuse box: pull it out, drop it in the scrap bin, and push a spare fuse of the same rating
into its socket.

The robot stands on an ESD service bench in a warehouse bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- An open black fuse box lies on the bench. Its deck carries a crowded field of standard blade fuses in 3 rows of 8,
  with a low rim around the field and two relays beside it. A fuse's plastic head (19.1 mm wide, 5.1 mm thick, 12 mm
  tall) stands on the deck; its blades are in the socket below it. The head's colour is its rating: tan 5 A, brown
  7.5 A, red 10 A, blue 15 A, yellow 20 A, white 25 A, green 30 A.
- Inside a row the heads stand side by side, broad face to broad face, with 1.5 mm gaps between them. The rows stand
  end to end, with 4 mm gaps between the ends of their heads; the rim stands 4 mm outside the outer heads.
- One fuse, never at the end of its row, is blown: its head is scorched black on top. The socket holds it tightly:
  pulled straight up it comes out only once the pull exceeds a certain force, which is not reported. The other fuses
  are seated firmly and do not move.
- A grey spare-fuse card on the bench holds three loose spare fuses of three different ratings, upright in pockets like
  the box's sockets; one of them has the blown fuse's rating. An empty socket takes a fuse only straight down, its
  blades into the pocket (0.3 mm of play on each side, a small lead-in at the mouth); seated, the head rests on the
  deck. An open red scrap bin stands on the bench as well.
- A tool station (a black box with brush seals on a grey pedestal) stands next to the bench. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of
  your designs printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Blown fuse in the scrap bin:** its centre inside the bin's inner footprint and below its rim, its lowest point
  within 6 mm of the bin's floor.
- **Spare seated:** a spare of the blown fuse's rating stands in the emptied socket: the centre of its head's bottom
  face within 1.0 mm of the socket's axis and within 0.8 mm of the deck, tilted less than 3°, its width along the
  socket's (within 5°).
- **Released and still:** for at least the last 1 s of the episode both of the above hold, nothing of the robot or its
  tool touches the blown fuse or a spare (a touch counts from 0.19 N, the weight of a fuse), no vacuum holds one, and
  every fuse is still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no fuse ever touches the floor (counted from 0.19 N as well).

Neither of the first two conditions holds at the start.

What differs from scene to scene: where the fuse box, the spare card and the scrap bin lie, how the box and the card are
turned (a few degrees), the ratings of the fuses, which fuse is blown, which spares are on the card and in which order, and the
force it takes to pull the blown fuse out. That force is hidden: it is not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x
  axis points along world (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to the
  tool's force limit.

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

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
