# Measure forceps unloading curves

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Record three complete unloading curves of the forceps on the test pin.

The open forceps lie loose on the bench. Their silver jaws straddle a gold pin in a turquoise disk. A three-tooth catch sits between the blue and orange ring handles. Squeezing advances the catch. The blue strip lies above the orange one. The handles flex under load and spring apart when the teeth disengage. The fixture position and heading vary. The spring stiffness is hidden.

The instrument logger records the smaller of the two jaw loads against the distance between the ring centers. It samples at 240 Hz. You do not need to submit a file, and no request returns the logger's readings. Each measurement needs a stretch of motion where the catch carries no load, so that the logger can measure the spring response through the full test range.

1. Close the forceps on the pin to the third click. Let go for at least 0.8 s. Each jaw must exert more than 1 N, the teeth must carry load, and the signed rack displacement must be within 0.4 mm of the third seat (+2.5 mm, with the middle seat at zero). The median of the smaller jaw load over the first 0.8 s of the latest hold defines 100%.
2. Unload from 80% down to 20%. You can touch and guide the forceps. The logger needs six consecutive bands, 70–80%, 60–70%, down to 20–30%, each including its lower edge and excluding its upper edge. Spend at least three consecutive samples in each band. The median ring distance must increase from band to band, and by at least 5 mm from the first band to the last. Re-engaging the teeth, skipping a band or climbing back into a previous band by more than 3% of the 100% load breaks the sweep. During the sweep the pin must stay at least 95% as far from the hinge as it was in the hold.
3. Leave the catch fully open (rack displacement below −6.1 mm), jaw gap above 2.1 mm, and the instrument free of the pin and robot for at least 0.12 s. Repeat the cycle until three measurements qualify. You can retry.
4. Finish with the forceps open and free for at least 1 s. Each moving part must stay below 5 mm/s and 0.1 rad/s during that second. Speeds are measured between successive poses at 30 Hz.

The logger treats contact below 0.06 N (the weight of one jaw) as unloaded. Only the jaw tips may load the pin during a hold or sweep. Rack displacement is how far the blue strip of the catch has moved past the orange one, measured along the closing direction in the blue jaw frame. Jaw gap is measured at the tips. Positions in the robot API are in meters, with world Z up.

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
