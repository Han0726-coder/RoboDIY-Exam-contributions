# Loosen the screw under the ledge

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Turn the hex-head screw in the bracket plate one full turn in its loosening direction.

The robot stands at a maintenance bench in a workshop (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A **bracket plate** is bolted flat to the machine table. Sitting in it is a **hex-head screw**: six flats standing
  a little proud of the plate, their underside a short way above its top face with a bearing face filling the gap.
  The head's size across flats, the height of the flats, how far their underside clears the plate, and the bearing
  of one flat are all reported. A hex repeats every 60°, so whatever bears on the flats has
  six orientations to choose from, not one — and it has to come at them from outside the head, not down its axis.
- Reaching out over the screw is a **steel ledge** — a narrow shelf carried by a single upright at one end of the
  plate, cantilevered so that it covers the screw and is open on its three other sides. Its underside stands
  **38 mm** above the screw head's top face, and its thickness is reported.
- The robot's hand reaches 113 mm below its wrist flange. Anything held on the screw's own axis therefore needs at
  least that much clear height above the head before the hand begins, and 38 mm is not it. Making a shaft longer
  does not buy that height; it only raises the hand.
- Beyond the ledge's near edge stands a **wall**, so the shelf's edge and the wall form a channel the hand can be in.
  Two lengths are **not reported** and are not the same in every scene:
  - **how far the shelf reaches past the screw** — the hand cannot be inside that footprint
  - **how wide the channel is**, from that edge across to the wall — the hand cannot be past the wall
  Each can be found by touch, and neither follows from the other. Note that what the hand has to clear on the
  shelf's side is its nearest **corner**, which is further from the screw than its edge is.
- **The two sides of that channel do not ask for the same clearance, and both numbers are reported**
  (`channel.hand_half` and `channel.hand_wall`). On the shelf's side the hand needs **35 mm** — it passes the
  shelf's corner edge-on, so what matters there is its half width plus a margin. On the wall's side it needs
  **104.0 mm**, three times as much, because the hand is not square: its collision body is about **204 mm long
  by 63 mm wide**, as the tool inventory's `hand_body_mm` says, and it reaches **104 mm** from its own axis along
  the long direction. Facing the wall it presents that length, not its width.
  Sizing the arm off the hand's width alone leaves it pressing the wall at every stroke, well over the wall's
  120 N cap, however carefully the two hidden lengths were measured.
  One useful consequence: the hand clears the wall when `arm · cos(bearing) < reach + channel − 104`, and the
  worst bearing is 0, so **an arm short enough to clear the wall at all is short enough at every point of the
  turn**. The bound is a property of the arm, not of the pose.
- **A third bound is the robot's, and it is reported, not hidden.** Past an arm of `channel.arm_ceiling_mm`
  (**132 mm**) the robot cannot hold the run-in pose at all — the arm carries the hand that far out sideways from
  the work point, and beyond this the inverse kinematics simply refuse; the move comes back unreached and nothing
  has touched anything. No guarded stop can find this number, so the task reports it. **`arm_window_mm` already
  has it applied**: its upper bound is the lesser of the channel's and this one, so an arm inside the window is
  admissible on both counts and you do not need to apply it twice. It is the binding bound about half the time.
- The wall's own thickness, width and height are reported; only its distance is not. It stands on the bench, so it
  is in the way at every height, the plate's own level included: reach past it and come back, not through it.
- A guarded move reports where the **TCP** ended, not where the contact was, so a horizontal stop sits short of the
  face it touched by however far the tool reaches ahead of its TCP. That offset is the same for every stop made the
  same way, and the plate's **own +x edge** is a face whose position *is* reported (`fixtures.bracket_plate`,
  at `size_m[0] / 2` in the plate's frame). One stop there measures the offset; the same probe then reads the two
  faces whose positions are not reported, and the offset cancels in the difference.
- The plate, the shelf and the wall are all square to the plate's reported `yaw_deg`. Probe along that heading, not
  along world x, or a face meets the probe at an angle.
- The screw turns on a **declared thread**: a joint with a friction torque, reported in `observe()`, and a stop at
  its seat. **It has no pitch** — the screw turns in place and never comes out, so there is nothing to lift away.
  Which way it loosens is reported.
- A tool-station cabinet stands next to the bench. The robot starts with its stock fingers (T00). At the station the
  robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed and mounted
  (`request_tool D:<name>`).

Success is judged on the episode:

- **Turned:** at the end, the screw's net rotation in its loosening direction is at least **360°**.
- **Turned by your tool:** of that rotation, at least **360°** must have happened while something of the robot or its
  tool was bearing on the screw with more than **0.5 N** *while the tool had descended over the flats* — its
  working point at least **0.5 ×** the flats' height below the top of the head. A tool merely resting on the head's
  top face touches the screw and can push hard, but it bears on nothing that carries torque, and rotation during
  that counts for nothing. Rotation that happens while nothing is touching the screw
  does not count — the thread has a friction torque and no pitch, so a screw nudged by a stray contact would
  otherwise add up.
- **Not wound back:** the longest unbroken run in the *tightening* direction is at most **20°**. Small reversals are
  fine; winding the screw back and loosening it again to pad the count is not.
- **Nothing driven into the fixtures:** two separate one-sided caps, each the maximum over the episode of the median
  of 3 consecutive 30 Hz samples (a 0.1 s window), never an instantaneous reading.
  - Your tool's or the robot's force against the **ledge** never exceeds **120 N**.
  - Against the **bracket plate**, never **120 N**.
  - Against the **wall on the far side of the channel**, never **120 N**. There are three force caps here, not
    two: the ledge, the plate and that wall are each judged separately.
- **Released and still:** at the end nothing of the robot or its tool touches the screw, and the screw turns slower
  than **0.10 rad/s**.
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
- `./robot finish` ends the episode. If you do not finish, the episode ends when your time is up. The robot then holds
  still for 2 s, and the state it ends in is judged.

## Rules

- At most 3 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
