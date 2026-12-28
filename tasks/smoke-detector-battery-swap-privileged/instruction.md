# Smoke detector battery swap

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Service the smoke detector. Remove and park its mounting plate, replace the battery, run the self-test, then lock and tighten the plate.

The robot stands on a pedestal in a home office (a BEHAVIOR-1K house in OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX: real
contacts, gravity on), south of the office desk (top z 0.7892), facing north (+y) over it.

- On the desk lies a smoke detector, face-down in a service cradle fixed to the desk (it cannot move): a disc 130 mm
  across and 40 mm tall, its battery side up. Its frame: origin at the centre of its footprint on the desk, +x along the
  cover's opening direction, z up.
- A round mounting plate lies flush in a shallow rim over the battery cover and test switch. The type label at its centre is porous. Beside the plate is a captive tamper screw down a narrow well. Back it out at least 360°. Its captive stop is at 750°. Its thread hand and running friction (0.06–0.16 N·m) are hidden. Take a small test turn and watch the head index and wrist torque. Running torque levels off in the loosening direction. In the tightening direction the seat washer yields elastically and torque rises. At its seat, torque above 0.80 N·m (median over any 0.1 s) strips it permanently, including during the first test turn. A stripped head spins freely.
- Locate the two drive holes and the spring button beside one of them using the cameras, depth and touch. Keep the same mounted implement in both openings, at least 1 mm below the face, while it holds the button down at least 2 mm. The spring load there is hidden (5–9 N). The button bottoms at 4.5 mm. The button and holes travel with the plate. Turn gently in small steps. Only one direction yields, and the release detent is between 15° and 25° from home. Feel for the change in torque and check whether the plate lifts. Back out, realign and try again if contact is lost. Note the button's heading when the detent releases. Lifting the plate exposes a yellow witness mark on the body that aligns with the mark on the plate at the release heading.
- The old plastic is brittle. On the first removal, paint still bonds the rim after the bayonet releases. The whole upward pull needed to free it is hidden (30–45 N). Watch the gap around the rim from two sides and feel the rising wrist force and its drop at release. While the paint holds, tilt over 3° relative to the detector cracks the plate permanently. Keep the load centred. The drive holes widen underneath. You may unload, withdraw and realign before reaching a damage limit. The paint bond is spent after removal.
- At any time a compressive press over 60 N on the plate (median over any 0.1 s) cracks it permanently. A squeeze counts both jaws. The plate must finish intact. Service stages still count after damage.
- Lift the plate clear and park it flat on the green mat before opening the cover. Release it with its centre within 12 mm of the mat centre and its underside within 2 mm of the mat top. A centred lift of 8 mm, or a sideways displacement over 12 mm, clears the seat.
- The battery cover is flush with the top face (x −36…+36 mm, y −25.3…+25.3 mm, 2.5 mm thick, 0.3 mm above the channel's floor) and slides in a channel
  toward +x (fully open at 66 mm); its top is smooth and it is stiff in its rails. Its only handle is a slot in its top,
  closed at the bottom: x −32.5…−30.9 mm (1.6 mm wide), y −10…+10 mm, 2.3 mm deep.
- Under the cover: the battery bay, x −29…+29 mm, y −14.25…+14.25 mm, its floor 23.5 mm below the top face (z 16.5 mm);
  a battery's top sits 3 mm below the channel floor and there is 1 mm beside it on each side. A spring latch at one end
  of the bay overhangs that end of the battery by a few mm and holds it down; it can be pushed back along the bay's axis
  toward its end wall and springs back. Its preload is hidden (0.6–1.3 N) and can be felt during retraction. A thin lever notch in the floor lies below it. Which end the latch is at is
  not reported; the cover hides it until it is open (the small pocket beside the closed cover is there whichever end the latch is at).
- The retaining tooth has a thin moulded root. Lifting a cell against the underside of the tooth with more than **5 N** permanently breaks the retainer. This is the median net contact push over 0.1 s from a cell bearing upward on the underside. The spring then withdraws the tooth and the replacement can no longer latch. Watch the tooth recede and the cell follow the first small lift. If the wrist load rises while the cell stays under the tooth, lower it and clear the overlap before lifting again.
- The old 9 V battery (black, 48.5 × 26.5 × 17.5 mm, 45 g) lies in the bay. The new one (orange, the same size) lies on
  the desk, turned any way. A battery's terminals are at its +x end; the new one must go in with its terminals toward
  the detector's +x end. A small open bin (100 × 100 mm, 50 mm tall) stands on the desk.
- A grey tool-station cabinet with a black box on top (red rim stripes) stands east of the robot. The robot starts with
  its stock fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your
  designs printed and mounted (`request_tool D:<name>`).

The plate retainer, bayonet, button springs, cover rail and latch are declared joints. The plate lifts free when the released bayonet and the one-time paint bond both let go. The batteries are free parts.

Complete the service in order. Loosen the screw, park the plate, slide the cover open at least 50 mm, deposit the old battery, seat and latch the new one, and close the cover. With the new battery correctly seated and latched and the cover closed, press the switch at the bottom of the test hole. Its depth (14–18 mm) and click force (3–7 N) are hidden. The broad test keytop is carried by a slender eccentric stem in one of three equally spaced clock positions. Its position is hidden and varies between detectors. Look down the recess for the raised silver island directly over the stem, or skim the surface with light touches to find the high spot. Establish that position before holding the switch. Pressing away from the stem bends its root. **More than 0.016 N·m of bending moment**, median over 0.1 s, permanently breaks the stem and lights the red fault lamp, even on an unpowered detector. The bending moment is the downward contact force times its horizontal offset from the stem. Multiple contacts contribute their signed moments. A light touch can be released and repositioned. Watch travel and wrist force as you load the island. Keep contact at least 1 mm past first touch for 3.0 s continuously. The switch bottoms at 3.3 mm. Releasing early restarts the hold. More than 15 N permanently breaks the switch and lights the red fault lamp. This limit uses the net contact push, summed across jaws for a squeeze, and the median over any 0.1 s. The green lamp confirms a pass.

Refit the plate at its release heading, button side matching the orientation at removal. Centre it within 2.5 mm, underside within 1.6 mm of its seat, tilt under 4°, heading within 3.5° of release. Re-engage the two holes and button, turn back to within 1.2° of home, then let the button rise to within 0.5 mm of rest. If it misses its seat, lift and realign it. Tighten the screw back to its seat (at most 1.2° of loose-side clearance). The seat washer deflects further as torque builds. Its mechanical stop is 32° into compression, beyond the stripping limit. Build up torque gently and hold 0.40–0.80 N·m continuously for 0.20 s. Withdraw the implement and release all service parts (contact counts from 0.4 N). The plate must finish locked, the screw tight and the lamp green.

Success is judged on the episode:

- **Seated:** at the end the new battery lies in the bay: its underside within 1 mm of the bay's floor, tilted less than
  5°, its centre within 1.5 mm of the bay's axis, its end on the latch's side at least 0.5 mm under the latch (past the
  latch's face, which is 17.5 mm from the bay's centre), both ends inside the bay (0.5 mm end-wall tolerance), and its terminal end within 20°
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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1150 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
