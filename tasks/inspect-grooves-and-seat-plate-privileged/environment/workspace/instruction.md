# Inspect grooves and seat plate

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Inspect both grooves and seat the plate on the pair of pins assigned to the deepest site.

The plate starts between low guides on a blue nest. It has two parallel grooves, six orange
index marks beside each one and two through-holes near opposite corners. Each green fixture
has two upright pins. The fixtures can shift independently between scenes.

Each groove has six flat steps with boundaries halfway between adjacent marks. Opaque paste
hides the floors and offers negligible resistance. One of the twelve sites is at least 1.5 mm
deeper than every other site. Both observation modes withhold the floor heights and contact
counts. Air passes through this porous metal, so a vacuum cup cannot hold it.

The six green rework fixtures form two rows of three. Choose the one corresponding to the
deepest site, using the plate's **starting orientation**.

- The groove on the lower world-y side maps to the row of fixtures with lower world y.
  The other groove maps to the row with higher world y.
- Within each groove, read the six orange marks in order of increasing world x. Marks 1–2
  map to the fixture with the smallest x in that row, 3–4 to the middle, 5–6 to the largest.
- All six pairs of pins fit the plate. Only the assigned pair counts. Each pair has its own
  rotation. Keep the marked face up.

Acceptance criteria

- Each orange tick points across the adjacent groove to a site on its centreline. Inspect all
  12 sites, six in each row, before the first lift. A site needs 0.12 s of
  accumulated tool contact inside that groove within 4.5 mm in plan and 1 mm in height of its floor
  target. Only contacts whose normal load on the floor is 0.25 to 12 N per point and at least 90%
  of the contact force count. Each site counts at most once per physics step (240 Hz).
- During inspection the plate's bottom centre must stay within 3 mm horizontally and 1.5 mm vertically
  of the centre of the blue nest's supporting face. Lift that point at least 25 mm above the face.
- Do not load the plate, the blue nest and the green fixtures with more than 60 N, added up, at any time (the push of
  the robot and its tools on them, averaged over 1/30 s, as the median over any 0.1 s). While a tool with jaws is
  mounted, its forces on the plate add up and do not cancel: both jaws count (peak of each 1/30 s, same median). The
  stock fingers push with up to 70 N per jaw when they are closed far below the width of what they hold, and with less
  when the commanded opening is only a little below it.
- For the entire final second, each bottom bore centre must be within 1.4 mm horizontally of its
  assigned pin axis, the plate's bottom centre within 3 mm vertically of that green supporting face and its
  upper face within 3 degrees of level, facing up. Let go completely, with no robot or tool contact
  (a touch counts from 0.5 N) or suction attachment. The plate must stay below 0.01 m/s and 0.1 rad/s throughout that second.

Positions are in metres in the world frame, z up. Angles are in degrees for `move_hand` and in radians for `move_joints`. Plate coordinates
start at the centre of its bottom face. The local x axis runs along the grooves, parallel to world
x at the start. Pin offsets are in world axes relative to the centre of each green supporting face.
Where fixture geometry is available, the first three fixtures form the lower-y row and the
last three the higher-y row. Within each row the order is increasing x. Pins are in bore order. Viewed from above, the required turn
is 18 to 30 degrees clockwise or counterclockwise.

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
