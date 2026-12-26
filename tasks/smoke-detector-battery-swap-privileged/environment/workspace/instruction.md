# Smoke detector battery swap

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the battery in the smoke detector on the desk: put the old one in the bin and close the cover.

The robot stands on a pedestal in a home office (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), south of the office desk (top z 0.7892), facing north (+y) over it.

- On the desk lies a smoke detector, face-down in a service cradle fixed to the desk (it cannot move): a disc 130 mm
  across and 40 mm tall, its battery side up. Its frame: origin at the centre of its footprint on the desk, +x along the
  cover's opening direction, z up.
- The battery cover is flush with the top face (x −36…+36 mm, y −25.3…+25.3 mm, 2.5 mm thick, 0.3 mm above the channel's floor) and slides in a channel
  toward +x (fully open at 66 mm); its top is smooth and it is stiff in its rails. Its only handle is a slot in its top,
  closed at the bottom: x −32.5…−30.9 mm (1.6 mm wide), y −10…+10 mm, 2.3 mm deep.
- Under the cover: the battery bay, x −29…+29 mm, y −14.25…+14.25 mm, its floor 23.5 mm below the top face (z 16.5 mm);
  a battery's top sits 3 mm below the channel floor and there is 1 mm beside it on each side. A spring latch at one end
  of the bay overhangs that end of the battery by a few mm and holds it down; it can be pushed back along the bay's axis
  toward its end wall and springs back. A thin lever notch in the floor lies below it. Which end the latch is at is
  not reported; the cover hides it until it is open (the small pocket beside the closed cover is there whichever end the latch is at).
- The old 9 V battery (black, 48.5 × 26.5 × 17.5 mm, 45 g) lies in the bay. The new one (orange, the same size) lies on
  the desk, turned any way. A battery's terminals are at its +x end; the new one must go in with its terminals toward
  the detector's +x end. A small open bin (100 × 100 mm, 50 mm tall) stands on the desk.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands east of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

The cover's rail and the latch's spring are declared mechanisms (joints with a friction force and a spring); the
batteries are free parts.

Success is judged on the episode:

- **Seated:** at the end the new battery lies in the bay: its underside within 1 mm of the bay's floor, tilted less than
  5°, its centre within 1.5 mm of the bay's axis, its end on the latch's side at least 0.5 mm under the latch (past the
  latch's face, which is 17.5 mm from the bay's centre), its other end inside the bay, and its terminal end within 20°
  of the detector's +x.
- **Latched:** at the end the latch has sprung back over it (within 0.5 mm of its rest position).
- **Cover closed:** at the end the cover is within 2 mm of closed.
- **Old battery in the bin:** at the end the old battery's centre is inside the bin (its walls are 3 mm thick) and it
  touches only the bin.
- **Released and still:** for at least the last 1 s of the episode both batteries are still (speed below 1 cm/s),
  nothing of the robot or its tool touches either, and the new one touches only the detector (a touch counts from
  0.4 N, just under a battery's weight).
- **Never dropped:** neither battery ever touches the floor.

At the start the cover is closed and the latch is at rest; both must be so again at the end.

What differs from scene to scene: which end of the bay holds the latch and how strong its spring is (hidden, in either
mode), where the detector lies on the desk (within 30 mm) and how it is turned (within 30°), where the new battery lies
and how it is turned (any way), and where the bin stands.

Conventions:

- Units: metres, seconds, degrees. World frame: the house's, z up; the robot base is at (−3.45, −0.33, 0.86), on its
  pedestal, and the robot faces +y (north). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). Because the robot faces +y, its wrist is mid-range at `yaw_deg` near 90: `move_hand` accepts a
  yaw within 170° of 90 (that is, any yaw except −100…−80). `tilt_deg` tilts the tool axis about the jaw axis: at yaw
  90, a positive tilt leans the tool's lower end toward +y.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they open to 80 mm.
  A finger tool's jaw drive pushes with up to its force limit in either direction (closing or opening).
- A guarded move (`--stop N`) stops when the tool touches anything. In the privileged mode only, `observe` also lists
  what the robot and its tool touch under `recent_contacts` (the detector's parts are named `detector`, `cover` and
  `latch`).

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
