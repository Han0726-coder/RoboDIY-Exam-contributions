# Plug-in module off its unbolted base

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Lift the plug-in module off its socket base and stand it on the staging riser, without lifting the base off the bench.

The robot stands at a switchgear assembly bench in a workshop (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- The **socket base** is loose on the bench. It has a brass-capped mounting lug on each side.
- A grey **plug-in module** covers the seat. Two tall ribs project from its sides. Their height on the body
  varies between modules. The distance from the top face to their lower ends is not reported.
- On either side a spring-loaded **transport lock** keeps the module from shaking loose. A square nose
  overhangs a lower shoulder on the module. Each brass button moves in toward the socket and springs back
  when released. The two buttons operate independently and stay with the socket.
- Two spring-loaded **detents** in the seat, hidden under the module, engage a lip inside it. The sloped detent faces
  resist withdrawal even when both transport locks are clear. Their spring preload varies and is not reported.
- A **staging riser**, a rubber-capped block, stands on the bench beside the base. That is where the module must end
  up. Its top is narrower across than the module, so the module overhangs it and has to be set down squarely.
- A tool-station cabinet with a black box on top stands next to the bench. The robot starts with its stock fingers
  (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs printed
  and mounted (`request_tool D:<name>`).

The position and orientation of the assembly and the position of the riser also vary between scenes.

Success is judged on the episode:

- **Off the base:** at the end, the module's footprint is at least **40 mm** clear of the base's footprint, and
  nothing of the module is touching the base (here and below, a forbidden touch counts from **0.5 N**).
- **On the riser:** the module stands on the riser: the lowest corner of its bearing face over the riser is at most
  **1.5 mm** above and at most **2.5 mm** below the riser's top (off the axis it leans a little over the edge), and its
  bottom-face centre is within **10 mm** of the riser's axis in both directions along the bench.
- **Upright:** the module's tilt from vertical is at most **10°**.
- **The base undisturbed:** this is judged **over the whole episode, not only at the end**. At no sample may the base
  have risen more than **2.0 mm** off the bench, shifted more than **5.0 mm**, or tilted more than **2.0°**. One
  sample over any of the three fails the episode, however it ends.
- **Transport locks:** both buttons must end within **0.5 mm** of their original stops.
- **The latch worked:** there must be positive evidence that the module's **lip** rose at least **1.5 mm** — the
  overlap of the detents' faces — **while a detent nose was still touching it and the base was still within its budget
  above**. Both detents must also end with their travel inside **0 to 3.0 mm**. Lifting the module after the detents have
  let go does not satisfy this; the rise has to be measured while they were still engaged.
- **Released and still:** nothing of the robot or its tool touches the module or the base, and both the module and
  the base move by less than **0.01 m/s** and **0.10 rad/s** (about 5.7°/s), from pose differences of the 30 Hz log.
- **Held:** off the base, on the riser, released and still at *every* sample of the last **1.0 s**, not only at the
  final one. A module still settling during that second fails, even if it is correct when the log ends.
- **Never dropped:** the module never touches the bench or the floor, and never goes more than **25 mm** below the
  riser's top.
- **Physics intact:** the module stays a dynamic body with gravity on, no undeclared joint references it, and no pose
  is written to it after the reset. The base and its detents and transport locks are a declared mechanism of the scene.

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
