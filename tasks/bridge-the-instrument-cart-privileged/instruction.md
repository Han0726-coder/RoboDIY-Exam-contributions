# Bridge the instrument cart

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Bridge the two broken rails and move the instrument cart across to the green receiving tracks without lifting it off its runners.

The ivory cart carries a delicate instrument on four yellow sliding shoes with bevelled ends.
It starts on the blue rails. The green rails begin beyond two gaps, at different heights.
Travel is along world +X. The near rail is on the −Y side and the far rail is on the +Y side.
The red housing between the rails, the grey piers, the edge fences and the transparent overhead
shields are solid. An orange upright projects through the slot between the shields.
The cart is a free body. It has no motor, guide joint or vacuum seal.

The rail positions, separation, gap edges and receiving heights vary. The friction of the shoes
is hidden. The plan, near, far, opening and destination cameras show the bench. The arm based
toward +Y is the left arm. The other arm holds position when you switch arms. The bridge can
stay mounted when you finish. Either arm may support either track.

- Keep each shoe on its own track throughout. At 30 Hz its sole centre must stay between the
  outer ends of the rail and within the rail width. In each gap, extend the track straight between
  the blue and green ends. The sole centre may be up to 6 mm below or 12 mm above that running
  surface. Keep the cart upright and facing forward.
- Both sides must bear load. From the start or the last sample showing support on a side, that
  side may go without support for at most 0.10 s and at most 16 mm of cart-centre displacement
  along X. Front and rear shoes can take turns. A sample includes contacts in its preceding
  1/30 s. At 240 Hz a bearing contact must have nonzero impulse along the cart’s local vertical
  and be on a blue or green rail or on a support in the gap. The point must be within the rail
  width and on a shoe underside, including the bevels. Contact location allows 1 mm past the
  sole edges in plan and 1.5 mm vertically from its lower profile.
- Span each gap with a stationary support. On each rail, the same supporting arm must register
  shoe loads in all three equal thirds of the gap. You cannot carry the cart across. At every
  gap-bearing contact on an arm, both the first and the current bearing points on its equipment
  must have moved at most 8 mm between that arm’s first and current loaded poses. This compares
  each material point with itself, accounting for wrist rotation and finger motion. The contact
  may slide to new points along the support.
- For the entire final second all four shoes must be fully past the gap along X, with sole centres
  within 3 mm vertically of the green rails. Both green rails must register load during that second.
  Release the cart. There must be no attachment or positive recorded force between the cart and
  either hand, tool or arm throughout that second. Cart speed must stay at or below 5 mm/s and
  angular speed at or below 0.10 rad/s.
- The cart must stay dynamic under gravity, without joints or direct pose changes.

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
