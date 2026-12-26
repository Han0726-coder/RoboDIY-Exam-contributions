# Unlock and open the cash box

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Unlock the cash box with its key, which is already in the lock, so that its spring-loaded lid opens.

The robot stands on a wooden desk in a home office (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A dark steel cash box (260 mm deep, 320 mm wide, 90 mm tall with its lid; 3.5 kg in all, on rubber feet) stands loose on
  the desk. Along its front top edge runs a 36 mm ledge; behind it the lid is hinged along the box's back top edge (the
  side away from the robot), closed and locked.
- The lock is in the ledge: a round recess 23 mm across and 10 mm deep with a chrome rosette round it. The key is in the
  lock: only its flat brass bow (2.5 mm thick, 20 mm wide) stands 6 mm up from the recess floor. Turned 85° the right
  way about its axis the key opens the lock; turned the other way it does not move. Which way is right, and how hard
  the key turns, are not reported. It turns no further than 92°.
- The lid is spring-loaded: once unlocked, it opens slowly by itself about its hinge (95° after about 9 s), all the way
  back onto its stop at 110° (after about 15 s).
- A tool station (a black box with brush seals on a grey pedestal) stands beside the desk. The robot starts with its
  stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Unlocked:** the key has turned 85° the unlocking way (the lock has opened) at some time.
- **Lid open:** the lid stands open at 95° or more on its hinge (nothing may hold it shut).
- **Box in place:** the box's centre is no more than 25 mm from where it stood, the box tilted less than 5°. How far it
  has turned about the vertical is not judged.
- **Released and still:** for at least the last 1 s of the episode the lid is open and the box in place, nothing of
  the robot or its tool touches the box, the lid or the key (a touch counts from 0.5 N), the vacuum
  is off, and the box and the lid are still (speed below 1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** neither the box nor the lid ever touches the floor.

At the start the box is locked and its lid closed.

What differs from scene to scene: where the box stands and how it is turned (a few degrees), the key's rest angle, which
way the key unlocks and how hard it turns. The last two are hidden: they are not reported in either mode.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the desk
  top (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit.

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
