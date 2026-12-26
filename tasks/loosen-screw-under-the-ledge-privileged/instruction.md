# Loosen the screw under the ledge

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Turn the hex-head screw in the bracket plate one full turn in its loosening direction.

The robot stands at a maintenance bench in a workshop (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A **bracket plate** (260 × 190 × 12 mm) is bolted flat to the machine table. Sitting in it, 30 mm from its centre
  along its long axis toward its +x end, is a **hex-head screw**: six flats, 8.0 mm across and 3.5 mm tall, their
  underside 1.0 mm above the plate with a bearing face filling the gap, so the head stands 4.5 mm proud. A hex repeats
  every 60°, so whatever bears on the flats has six orientations to choose from. The head has
  no slot or recess: only its outside can be driven.
- Reaching out over the screw is a **steel ledge** — a shelf 60 mm wide and 8 mm thick, carried by a single upright at
  the shelf's own −x end, cantilevered so that it covers the screw and is open on its three other sides. The upright
  stands on the plate close to the screw: its near face is less than 70 mm from the screw's axis. The
  shelf's underside stands **38 mm** above the screw head's top face, and the screw sits under the middle of its width.
- The robot's fingertips are about 113 mm below its wrist flange, and the hand's body begins about 47 mm above them.
  The hand therefore cannot work on the screw's own axis: it does not fit into those 38 mm. Making a shaft longer does
  not help; it only raises the hand into the shelf.
- Beyond the ledge's near edge stands a **wall**, so the shelf's edge and the wall form a channel the hand can be in.
  It is 16 mm thick, 140 mm wide and 120 mm tall and stands on the bench, square to the plate and centred on the
  screw. Two lengths are **not reported** in either mode and are not the same in every scene:
  - **how far the shelf reaches past the screw** — at the shelf's height the hand cannot be inside that footprint
  - **how wide the channel is**, from that edge across to the wall — below the wall's top the hand cannot be past the wall
  Each can be found by touch, and neither follows from the other. Note that what the hand has to clear on the
  shelf's side is its nearest **corner**, which is further from the screw than its edge is.
- **The two sides of that channel do not ask for the same clearance.** On the shelf's side the hand needs **35 mm** —
  it passes the shelf's corner edge-on, so what matters there is its half width plus a margin. On the wall's side it
  needs **104 mm**, because the hand is not square: its collision body is about **204 mm long by 63 mm wide** and
  reaches 104 mm from its own axis along the long direction. The hand clears the wall when
  `arm · cos(bearing) < reach + channel − 104`; the bearing is the direction from the screw to the hand, 0 straight
  towards the wall. The worst place is within 10° of 0, where a corner of the hand comes up to 2.4 mm nearer: an arm
  that has 3 mm to spare at 0 is short enough at every point of the turn.
- **A third bound is the robot's.** Past an arm of about **132 mm** from the screw's axis to the hand's axis the robot
  cannot hold the tool over the screw with the hand out beside the shelf: the inverse kinematics refuses, and the move
  comes back unreached.
- A guarded move reports where the **TCP** ended, not where the contact was, so a horizontal stop sits short of the
  face it touched by however far the tool reaches ahead of its TCP. That offset is the same for every stop made the
  same way. The plate's own +x edge is a face whose place is known: 100 mm from the screw's axis along the plate.
- The plate, the shelf and the wall are square to one another, and turned together by a few degrees that differ from
  scene to scene. Probe along that heading, not along world x, or a face meets the probe at an angle.
- The screw turns on a **declared thread**: a joint with a friction torque between 0.35 and 0.60 N·m and a dead stop at
  its seat, where it starts. **It has no pitch** — the screw turns in place and never comes out, so there is nothing to
  lift away. **Which way it loosens differs from scene to scene** (some threads are left-handed): from where it
  starts it does not turn the other way at all.
- Where the plate stands, its heading and the bearing of the head's flats also differ from scene to scene. The
  privileged mode reports them, with the friction torque and the thread's hand; in the standard mode, find them with the
  cameras and by touch.
- A tool-station cabinet stands next to the bench. The robot starts with its stock fingers (T00). At the station the
  robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed and mounted
  (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Turned:** at the end, the screw's net rotation in its loosening direction is at least **360°**.
- **Turned by your tool:** of that net rotation, at least **360°** must have happened while something of the robot or its
  tool was bearing on the screw with more than **0.5 N** *while the tool had descended over the flats* — its
  working point (the TCP) at least **0.5 ×** the flats' height below the top of the head. A tool merely resting on the head's
  top face touches the screw and can push hard, but it bears on nothing that carries torque, and rotation during
  that counts for nothing. Rotation that happens while nothing is touching the screw
  does not count — the thread has a friction torque and no pitch, so a screw nudged by a stray contact would
  otherwise add up. It is taken off the net rotation, and degrees that were wound back and turned again count once.
- **Not wound back:** the longest unbroken run in the *tightening* direction is at most **20°**. Small reversals are
  fine; winding the screw back and loosening it again to pad the count is not.
- **Nothing driven into the fixtures:** the robot and its tool never press on the **ledge** (its upright included), on
  the **bracket plate** or on the **wall** with more than **120 N** (the push on it, averaged over 1/30 s, as the median
  over any 0.1 s). The three are judged separately. A guarded stop counts too, and can overshoot its limit.
- **Released and still:** at the end nothing of the robot or its tool touches the screw (a touch counts from **0.5 N**),
  and the screw turns slower than **0.10 rad/s**.
- **Held:** turned, released and still at *every* sample of the last **1.0 s**, not only at the final one.
- **Physics intact:** the screw stays a dynamic body, the thread is the only joint referencing it, and no pose is
  written to it after the reset.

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
