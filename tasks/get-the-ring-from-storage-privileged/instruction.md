# The ring in the cash box: pot, key, lock and lid

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Fetch the ring out of the locked cash box and put it into the jewellery dish: the key is under one of the herb pots; lay
the box's inner tray on the felt mat, and leave the herb pots standing on their saucers.

The robot stands on a riser plate on an oak dresser in a room at home (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- To the robot's left (+y) three heavy terracotta herb pots stand close together in a row, each on its own thick grey-green
  saucer. A saucer has a raised rim and a small drain hole in its middle; the saucers do not move. The pots' rims are
  wider than the stock fingers open. In the drain hole under one of the pots stands the key, out of sight: its blade down in the
  hole, its flat brass bow up in the hollow under the pot. Which pot is not reported.
- In front of the robot stands a grey steel cash box with a green lid, screwed to the dresser (it does not move). Its
  front is a solid block as high as the lid. In it, seen from above: a round chrome-rimmed escutcheon, a hole too narrow for the
  closed stock fingers, with the lock's brass keyhole at its bottom; and beside it a notch right before the edge of the lid,
  which goes on a little under the lid's edge.
- The key goes straight down into the keyhole, either way round, until its bow rests on the lock. The lock opens when it
  has itself turned 85° one way; the other way it does not turn at all. The key has some play in the keyhole and can twist in
  the jaws, so the hand has to turn further than the lock. Nothing visible tells which way opens. The lock turns against a
  friction torque, and stops a little after it has opened. The key may stay in the lock.
- The lid is hinged at the far side of the box. It lies flush with the front block and has no handle; its lacquer is
  slippery and hammered (a vacuum cup does not seal on it). Unlocked, it is still held by a magnetic catch at its front edge
  until it is pulled up harder than the magnet holds. Opened past upright, it falls back slowly and stays open.
- Inside, a flat metal tray lies between the walls with a narrow gap all round, a little below the box's rim. A paper label is
  stuck on it (visible once the lid is open; a vacuum cup does not seal where its lip lies on paper). Under the tray the box is filled with red velvet,
  and in the velvet a deep narrow slot goes down; the gold ring lies flat at its bottom, held lightly by the pile until it is pulled.
- To the robot's right (-y) lie a blue felt mat, for the tray, and a pink jewellery dish, for the ring.
- A tool station (a black box with yellow rim stripes on a grey cabinet) stands beside the dresser. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`; a design already printed is mounted again without a new print). A tool must pass
  through the station's opening (250 x 150 mm).

Success is judged on the episode:

- **Ring in the dish:** at the end the ring lies in the jewellery dish: its middle within 40 mm of the dish's middle, its lowest
  point at most 10 mm above the dish's floor.
- **Lock opened:** the lock was opened with the key: when the lock itself reached 85°, the key was in the keyhole (its middle
  within 5 mm of the lock's middle, its bow at most 18 mm above the lock).
- **Lid:** at the end the lid stands open (at least 95° on its hinge), or it is closed again (3° or less).
- **Tray on the mat:** at the end the tray lies on the felt mat: its middle within 40 mm of the mat's middle, its underside
  within 3 mm of the mat's top, tilted no more than 3°.
- **Pots back:** at the end each pot stands on its saucer: its middle within 15 mm of the saucer's middle, its foot within 3 mm
  of the saucer's floor, tilted less than 5°.
- **No pot tipped over:** no pot is ever tilted more than 30°.
- **Released and still:** for at least the last 1 s of the episode all this holds, nothing of the robot or its tool touches a
  pot, the key, the lock, the lid, the tray or the ring, no vacuum holds one, and they are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
  A touch counts from 0.5 N, on the light parts from a little less than their weight: 0.25 N on the key, 0.07 N on the ring.
- **Nothing dropped:** none of these parts ever touches the floor of the room (a touch counts from the same forces).

At the start the ring, the lock and the tray are not as asked.

What differs from scene to scene: where the pots, the cash box, the mat and the dish stand and how the box is turned, how the key
and the keyhole are turned, where the label sits on the tray, where the slot is in the velvet. Hidden (not reported in
either mode): which pot the key is under, which way the key turns, the lock's friction torque, how hard the magnet holds the lid and the velvet
the ring, and what the pots weigh. In the privileged mode the key is reported once the pot over it has been lifted 30 mm or moved
70 mm, the tray once the lid is open more than 30°, and the slot and the ring once the tray is out.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the dresser top
  (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads, for your
  designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The tool axis points
  straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x; at
  `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's width), point along world
  (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is fixed to the hand: it turns with the
  wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist flange.
  The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the
  flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push on each side with about 3 N per millimetre of difference, up to the tool's
  force limit (so a thin part is held with a few newtons only, even with the jaws commanded shut).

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
