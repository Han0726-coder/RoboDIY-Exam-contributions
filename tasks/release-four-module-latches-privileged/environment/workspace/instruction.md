# Release four module latches

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Release the four latches together, lift the ivory electronics module out of its socket and leave it upright on the green pad.

Two Franka arms face +x. The left arm sits toward +y. Use `use_arm left` or `use_arm right` to select the active arm.
The right arm starts active. The other keeps its last drive targets. The arms can collide. The API uses meters and
radians. World +z is up.

The module has a dark handle and a silver rectangular flange at the bottom. On either side of the socket there
are two openings in the raised blue-gray housing. Each contains a colored button at the end of a spring-loaded
rocker. Pushing the button down rotates a retaining hook outward from above the flange. Each rocker pivots about
a horizontal axis parallel to y, with the pivot on the outer side. Its button tips as it goes down. Releasing
pressure lets the spring close the hook. The two sides turn in opposite directions. Neither the module nor the
rockers seal under vacuum.

Socket and pad positions, the locations and depths of the four buttons, and the spring stiffnesses change
between scenes. The stiffnesses are hidden. You can inspect the socket from the fixed cameras or either wrist.

Success requires all of the following.

- A rocker counts as open at 7 degrees of opening or more, measured from its closed stop. All four must be open
  together at every recorded sample from when any lower flange corner reaches 14 mm above the socket floor
  until all four lower corners are at least 24 mm above it. Both endpoints count. You can retry while the
  module is still in the socket. Lower all four corners below 14 mm to reset the crossing, including any
  earlier violation. Once the entire flange bottom has risen above the housing rim, the crossing is final.
- Then lift the whole bottom face of the flange above the housing rim.
- Throughout the final second, each lower corner must be inside the green pad outline and within 3 mm of its
  top surface. The module must be upright within 3 degrees of vertical. Its speed must be at most 5 mm/s and its
  angular speed at most 0.08 rad/s. Leave it unattached and free of robot or tool contact through this second.
  The pad must contact the module at least once during the same second. A touch counts from 0.5 N.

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
