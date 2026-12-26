# Adjust the telescopic crutch

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Extend the crutch by one setting and leave both buttons locked under the test load.

A returned crutch is held horizontally on a hospital service bench with the worn rubber tip removed. The dark outer sleeve is fixed, and a fixed lug stands on top of its end. The silver leg slides along the sleeve axis through a fixed teal guide towards the orange spring plate. A section of the leg is exposed between the sleeve and the guide. Two opposed gold buttons secure it in the first pair of holes. The orange pushers on the bench slide inwards to depress the buttons. The second pair of holes is towards the spring plate. Bench position varies, and the spring preload is hidden.

Depress both buttons by at least 4 mm together while the leg is within 2 mm of its starting position (4 mm is only what is scored: the heads come free of the sleeve a little deeper, at about 4.5 mm). Extend the leg by 23.6 to 26.4 mm. Let both buttons spring out to within 0.45 mm of their full height in the next holes. The plate must follow the leg within 0.45 mm. Withdraw the hand. For the last second the assembly must stay locked in that range and clear of the robot and tool (a touch counts above 0.05 N, the weight of one button). Each moving piece must stay below 0.01 m/s and 0.1 rad/s. Distances are along the corresponding slide from the initial position. World +z is up and +x points towards the plate. Robot coordinates are in metres.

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
