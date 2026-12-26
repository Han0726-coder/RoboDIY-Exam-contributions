# Select five sample containers

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Transfer all five red-capped containers together to the receiving rack without moving the blue-capped containers.

A grey rack holds twenty-five upright containers in five rows of five. Each has a cylindrical body
and a cap with a recessed handle. Five caps are red and twenty are blue. Every container can move.
The handle has one open side. A white stripe marks that edge of its top. The front edge hangs lower
than the rest of the ceiling inside. The back and both sides are closed. The handles face in two
opposite directions.

The gold receiving rack has two separate banks with an open gap between them. One bank has two open
wells and the other has three. The remaining positions are plugged. The red containers are interchangeable.
The pattern of the five open wells is wider in one direction than the pattern of the five red caps.
All five samples must arrive together before any of them is lowered into a well. Both banks and the
source rack are fixed.

The selection, positions, grid spacing, handle orientation, direction and width of the gap vary.
The mass of each filled container is hidden. The source and receiver cameras look down on the racks.
The profile and end views show the source rack from the side. The API uses metres and seconds.

Scoring uses the simulator record at 30 Hz. The vertical axis is world +z. Bottom and top centres are
the centre of the circular base and the centre of the flat cap roof, respectively. Every recorded row counts,
including the final hold.

- All 25 containers start upright at their assigned well centres, with top and bottom centres within
  2.5 mm of their seated reference points. Throughout the run, both ends of each blue container
  must stay within 4 mm in 3D of their respective reference points. Rotation about their own vertical axis is allowed.
- Transfer the five red containers together. They must first clear the source deck with all five
  bottom centres above deck level. They must also arrive together above five different receiving wells,
  in any order. A bottom centre is aligned when it projects within half the receiving well width of a
  well centre. Arrival is the first row of the final uninterrupted alignment of all five with distinct
  wells, starting above deck level. The two decks are at the same height.
- From the start through arrival, the highest and lowest red bottom centres must differ by at most 5 mm.
  From clearance through arrival, all five must stay above deck level and must not be set down en route.
  A set-down is a recorded row where a red container meets the stillness limits below and touches
  another surface without a connection to the robot, directly or through other red containers. For this
  check, a connection means positive recorded contact with the arm or tool, or a vacuum seal. Contacts
  between red containers can transmit that connection. After arrival, lowering need not be synchronous.
- For the entire last second each red container must occupy a different receiving well, in any order.
  Its bottom centre must be within 7.5 mm horizontally of the well centre and within 1 mm vertically of
  the well floor. Its axis must be within 5 degrees of upright.
- During that same second, release all 25 containers. No attached part and no robot or tool contact
  above 0.17 N with a container (just under the weight of the lightest one). This is a release check only.
  Each container must move at most 3 mm/s and rotate at most 0.05 rad/s. Both speed checks use the distance
  and shortest rotation between consecutive recorded poses divided by elapsed time. Gravity and rigid body
  physics remain active.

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
