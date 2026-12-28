# Space the five sliders

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Move the five optical stops through the inspection pattern to their final marks in one stroke and fit the guard.

Amber, green and white carry upright posts along an upper beam. They travel along world x.
A second solid beam spans the same supports below them. The blue carriage rides on top of
this middle beam along world y, on the negative x side of centre. Its post points up.
Magenta travels along world x on the underside of the middle beam. Its post points down.
Both channels open along the front and back. No guide has a return spring.

Align each post with ticks of its colour along its own axis. The short tick marks inspection
and the long tick marks the final position. Use the rail camera for the upper posts and the
ticks. The four x guides have matching front and back ticks on the base plate. For blue, read
the y positions of the horizontal ticks on the upper beam. The same blue scale also appears
on the middle beam. The channel camera looks between the beams from the front. The cross
camera looks along positive x at the blue post and scale. The underside camera looks under
the middle beam from the front and shows the magenta post.

The amber and green short ticks lie beyond their final marks. The blue short ticks lie either
beyond the blue final mark or on the opposite side of the starting position. These three posts
therefore reverse direction during the stroke. The magenta and white short ticks lie between
their starting positions and their final marks. The two legs need not take the same time.

The long turquoise guard rests in a grey channel behind the rail. Its three windows fit over the upper posts.
It has projecting lips along both upper edges and a fork at one end. Both ends rest on dark supports when
installed. The fork fits around the gold key on the positive x end of the rail. The guard is porous and
does not hold a vacuum seal. The tray camera looks down on the channel. The profile camera looks into its
forked end. You may move the guard freely before seating it.

The rail assembly and the storage channel change position between scenes. Starting positions,
inspection patterns, marks and the matching guard windows vary.
Each guide has its own hidden viscous resistance. Moving faster takes more force and the stops may coast.

Success is judged on the recorded motion.

- Move the five posts together through two calibration patterns. First move from the starting positions
  to the short ticks, then from the short ticks to the long ticks. At least one recorded sample must show
  all five centres within 2.5 mm of their short ticks at once. No dwell is required.
- On each leg there must be one shared fraction of travel from zero to one at each sample. Each centre
  must be within 2.5 mm along its guide axis of the position given by that fraction between its two endpoints
  for that leg. The fraction may pause but never decrease within a leg. Both legs share the inspection
  sample, where the first fraction reaches one and the second starts at zero. The rule applies throughout
  the episode, including before movement and after arrival.
- From the first post leaving its starting band (2.5 mm either side) until all five first reach their marks
  (within 2.5 mm each), the wrist flange (`hand_flange_xyz` in `observe`) must follow one straight stroke. It must
  stay within 3 mm of the line through its two endpoint positions and may backtrack by at most 2 mm along that
  line. The hand may turn by at most 3 degrees from its orientation at the start of the stroke. You may use
  multiple commands. Approach and withdrawal are free.
- Leave the guard level and upright on both supports, its open end around the gold key. For the last second,
  its bounding-box centre must be within 3 mm along each horizontal axis of the midpoint between the supports.
  In height it must be within 1.5 mm of its fully seated height. Its orientation must be within 2 degrees of
  the upright orientation with the open end along positive x. Each support must carry a median normal load of
  at least 0.1 N over that second.
- Keep the guard from pushing on the stops throughout the episode. At each sample take the largest normal push
  between the guard and any stop. The median over any five consecutive samples must be at most 0.5 N.
  A normal push is the magnitude of the net normal force averaged over the sample.
- For the last second, all five post centres must stay within 2.5 mm of their own marks along their own guide axes.
  The guard and all five stops must be released, moving at most 3 mm/s and turning at most 0.05 rad/s.
  No part may remain attached. A contact between any of these six parts and the robot or its tool counts as
  touching if the sum of normal force magnitudes for that pair exceeds 0.5 N in any physics step.
  The record is sampled at 30 Hz, with eight physics steps per sample.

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
