# Space the five sliders

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Set all five stops on the optical rail to their matching marks in one coordinated stroke, then release them.

An optical calibration bench carries one dark rail along world x. Five small metal carriages (the stops) slide along it.
A coloured cylindrical post rises from each carriage. Two matching painted ticks on opposite margins of the rail
give the target (the mark) for each post. Align the centre of each post with the line between its two ticks. Use the rail
camera for a view from above. The carriages cannot pass one another. They have no return springs.

The position of the rail, the starting spacing and the target spacing vary. Each guide also has its own viscous
resistance. Its value is hidden. A faster motion needs more force and the carriages may coast after contact.

Success is judged on the recorded motion.

- The amber, blue, green, magenta and white posts must move together. At each recorded instant there must be
  a common fraction of travel between zero and one that puts each post within 2.5 mm of its measured position
  along the rail. For example, at half travel each post should be halfway from its own start to its own mark.
  The fraction may pause but never decrease. This applies throughout the episode.
- From the first post leaving its starting band (2.5 mm either side) until all five first reach their marks
  (within 2.5 mm each), the wrist flange (`hand_flange_xyz` in `observe`) must follow one straight stroke. It must
  stay within 3 mm of the line through its two endpoint positions and may backtrack by at most 2 mm along that
  line. The hand may turn by at most 3 degrees from its orientation at the start of the stroke. You may use
  multiple commands. Approach and withdrawal are free.
- For the last second, all five post centres must stay within 2.5 mm of their own mark along the rail, moving
  at most 3 mm/s and turning at most 0.05 rad/s. Release all five. A contact force above 0.5 N between a stop
  and the robot or its tool counts as touching during that final second. The check uses the simulator record at 30 Hz.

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
