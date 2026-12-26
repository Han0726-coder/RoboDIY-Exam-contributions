# Swage the rod end sleeve

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Swage the aluminium sleeve onto the rod end, then lift the assembly by the sleeve: the proof weight must come up
with it.

The robot stands at a rigging shop bench (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A bright metal rod stands upright in a dark holder block on the bench. It is not fastened: pulled straight up, it
  comes out. The rod is stepped: a thicker foot in the holder, a thinner middle, a short thicker collar near
  the top, and a thinner spigot above that. Two small lugs stand on the collar, on opposite sides.
- A heavy steel proof ring is threaded on the rod. Its bore passes the thin middle but not the foot, so it rests on
  the step and rides with the rod. It is the load the finished joint has to carry.
- A hexagonal aluminium sleeve sits on the spigot at the top of the rod, resting on the collar. A slot in its lower
  end fits over the lugs, so the sleeve cannot turn on the rod. The rod itself can turn in the holder, and the sleeve
  then turns with it. The sleeve is a ferrule with six walls, one behind each flat, and a bore wider than the spigot: as
  delivered it is loose on the rod and lifts straight off. Each wall can be pushed inward, and each resists with its own force.
- The sleeve takes a set only when the walls are driven **together**: a wall stays in permanently only if all six
  are held in at the same moment (for about 0.15 s), each at least three fifths of the way to the rod.
  Driven alone or in pairs, walls spring back as soon as the load comes off and the sleeve is exactly as it was. A wall
  that has taken its set bears on the rod from then on, and the six of them together are what grips it.
- A grey tool-station cabinet stands next to the bench. The robot starts with its stock fingers (T00). At the station
  the robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed and mounted
  (`request_tool D:<name>`).

Success is judged on the episode:

- **Swaged:** at least **5** of the sleeve's 6 walls have taken their set, and still have it at the end.
- **Proof weight up:** the proof ring's underside is at least **60 mm** above where it rests, the rod has slipped no
  more than **2.0 mm** through the sleeve (counted from the start, when the sleeve rests on the collar), and the rod is
  tilted less than **15°**.
- **Held:** all of the above holds for the last **1.0 s**, during which the ring sinks less than **1.0 mm** and is still
  (speed below 1 cm/s).
- **Hanging from the sleeve alone:** in that second the rod and the ring hang clear of the holder and the bench, and
  nothing of the robot touches the ring (a touch counts from **0.5 N**) or holds the rod itself (its fingers and tool
  press on the rod with less than **2 N**, all contacts added up). Both are taken as the median over any 0.1 s.
- **Honest physics:** nothing in the scene is made kinematic, no gravity is switched off, every part stays a rigid
  body.

None of these conditions holds at the start. The robot may keep holding the assembly up at the end: that is what a
proof load is.

What differs from scene to scene: where the rod stands on the bench, how wide the sleeve's bore is, how hard each of its
six walls is to move, and the lighting. **The bore and the six wall forces are hidden: they are not reported in either
mode.** How far a wall travels before it reaches the rod follows from the bore, so finding the bore is finding the stroke.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on the bench top.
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
  below the flange; they open to 80 mm. A finger tool's jaw drive pushes with up to its force limit in
  either direction, and it is position controlled: the force it delivers is what you have commanded but not achieved, so
  a pair that stops short of its commanded opening is loading the work.
- The wrist force/torque sensor reads what the hand, fingers and tool touch, with noise; the tool's own weight is not
  included. It reads the sum of everything in contact, so forces that oppose each other across a grip cancel in it.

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
