# Service the camera mount

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Exchange the focusing screen and lens, then test the shutter.

Two robot arms stand side by side on an electronics service bench in a maintenance bay (Isaac Sim 5.1, PhysX: real
contacts, gravity on), both facing +x: the right arm and, to its left (toward +y), the left arm. `use_arm right` or
`use_arm left` selects the arm that the following requests drive (the right arm at the start); the other arm keeps its
last pose and keeps squeezing whatever its jaws hold. The two arms are real bodies: keep them out of each other's way.

- In front of the arms, between them, a mirrorless camera body (95 × 135 × 70 mm) lies on its back on a foam cradle;
  neither moves. Its top is 90 mm above the bench. A lens (a mount flange 58 mm across and 6 mm tall under a barrel
  62 mm across and 80 mm long; 0.4 kg) stands on its mount, front up, inside a 3 mm metal ring.
- The lens is locked on its bayonet. It turns only counter-clockwise (seen from above), and only while the release
  button beside the mount is held down at least 2 mm; once it has turned 8° the button can be let go. From 58° on
  it can be lifted off. Its turning resistance is hidden (0.20–0.40 N·m). Observe the motion and the wrist load.
- The release button (5.6 mm across) sits 4 mm down a square hole 8 mm wide in the body's top, 50 mm from the lens's
  axis toward the left arm (+y). It goes down 3 mm against a spring; its hidden stiffness is 2–4 N/mm. Watch the travel and wrist force. Pressing
  it harder than 25 N damages it.
- In front of the right arm a cork lens pad stands on the bench: a disc 100 mm across and 3 mm thick with a rim 6 mm
  high round a pocket 72 mm across.
- Each arm has its own tool station (a black box with brush seals on a grey pedestal) beyond its end of the bench. Both
  arms start with their stock fingers (T00). At its station an arm gets the stock fingers back (`request_tool T00`) or
  has one of your designs printed and mounted (`request_tool D:<name>`): the active arm goes to its own station. The
  prints of both arms count toward one limit; a design used on both arms is printed twice. No object here can be held
  by a vacuum cup.

Complete the following stages in order. A damaged part fails the job permanently, but later stages still count.

1. Stand the original lens mount down on the cork pad. Its centre must be within 8 mm of the pad centre, its underside within 3 mm of the pad floor and its tilt under 10°. It must never touch the bench or floor (contact from 0.5 N). The release button is permanently damaged by a push over 25 N.
2. Remove the old focusing screen by its projecting metal tab and lay it in the empty case. The optical well is under the lens. Two gold ears operate the ends of the spring bail. Slide both ears toward the release-button side until both tongues clear the screen (at least 3.8 mm), and keep them there with one arm while the other arm handles the tab. The spring returns when released. Its opening force is hidden, 3–6 N at 4.5 mm travel. Feel the resistance and watch the tongues clear the edge. At the exit and entry, the screen must cross 4 mm above its seat within 4 mm of the seat axis, with one arm touching both ears and the other touching the screen. Re-seat and repeat a missed crossing. In the case, the old screen must lie within 6 mm of centre, within 2 mm of floor height, face up with less than 10° tilt.
3. While holding the bail open, put the fresh screen into the frame, tab toward the notch. Its centre must be within 2.5 mm of the seat centre, its underside within 1 mm of seat height, and its tilt and tab alignment within 4° (tilt strictly under 4°). A robot or tool push over 0.5 N on either screen outside its tab permanently mars the optical surface. The same limit applies to the mirror below the seat. Watch the clearance from the face and mirror before taking up load. Opposed jaw loads count separately.
4. Release the bail over the flat screen. Both ears must return to within 1 mm of their rest positions. The frame and notch locate the screen. If an ear hangs up, reopen the bail and adjust the screen.
5. Match the replacement lens's red dot to the body's red mark within 4°, seat it within 2 mm of centre and 1.5 mm of flange height with tilt under 3°. With the screen seated and the bail closed, the bayonet engages and its cam pulls the release button down. Turn back along the bayonet, opposite the removal direction, through 60°. Resistance is hidden (0.5–1.2 N·m). Watch the dots advance, feel the stop and let the button spring up (lock from 59°, button less than 0.5 mm down). Over 3 N·m about the mount axis while engaged permanently shears the bayonet. A missed entry can be lifted off and tried again. Check the screen and case before locking. Once locked, the replacement covers the well for the rest of this service.
6. Find the low shutter button inside its collar. Advance slowly to the first pressure point (hidden, 2–4 N, at a hidden travel of 0.65–1.35 mm). The spring stiffens there and an amber focus indicator lights from that pressure through 0.9 N above it. Hold in the amber band continuously for 1.0 s after the new lens locks. Losing the band early restarts the hold. Release below 0.2 N and within 0.2 mm of the rest height to light the green test lamp. Reaching the second pressure point (hidden, 7–10 N) permanently damages the test switch. Use the wrist force and amber indicator to stay at the first point.

Force and torque limits, including the 0.5 N touch threshold, use the median over any 0.1 s, from contact impulses averaged over each 1/30 s. Force is the net push per contacting body, summed across the tools and jaws. For the last 1 s the original lens must remain in the specified pad pose, free of robot/tool contact from 0.5 N, with speed below 1 cm/s and angular speed below 0.1 rad/s. Finish with the old screen in its case, the replacement screen flat, the bail closed, the new lens locked with the button up, and the green lamp lit.

The camera, trays and pad shift between scenes. The replacement lens's starting orientation varies. The spring settings, shutter pressure points and turning resistances are hidden in both modes.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the bench top is at z = 0.80; the right arm's base is at
  (0, −0.32, 0.812) and the left arm's at (0, +0.32, 0.812), each on a riser plate. Quaternions are (w, x, y, z).
- `observe` reports the active arm in its usual fields (joints, TCP, hand pose, jaw opening, tool, wrist force/torque)
  and both arms under `arms` (`right`, `left`); `arm` names the active one. In the contact names, the left arm's links
  and tools are `robot:L.<link>` and `tool:L.<tool>`. Each hand carries a wrist camera: `wrist` (right) and
  `wrist_left`.
- `move_hand` moves the working point (TCP) of the active arm's mounted tool: for the stock fingers the centre between
  the pads, for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's
  axis). The tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; at
  `yaw_deg = ψ` a finger tool's jaws close along world (−sin ψ, cos ψ, 0). Both arms face +x, so `move_hand` accepts a
  yaw within 170° of 0. `tilt_deg` (at most 75°) tilts the tool axis about the jaw axis: at yaw ψ, a positive tilt
  leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`). After a guarded stop the arm springs back, by
  about a millimetre from a hard stop, and presses less: `tcp_xyz` in the reply says where it then stands.
- Each hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit; stopped by something while opening, they push outward the same way.
- A station's box opening is 250 mm along world x and 150 mm along world y and the box is 270 mm deep; the hand enters
  it from above pointing down, its long axis along world x, with the jaws fully open. A design may therefore reach at
  most 72 mm to each side of the hand's axis along its own x and 122 mm along its own y, fingers with the jaws open (a
  wider one is refused before it is printed); a tool that reaches more than about 240 mm below the wrist flange touches
  the box.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 780 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
