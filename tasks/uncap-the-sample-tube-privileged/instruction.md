# Prepare the filter tube with two arms

You operate two simulated Franka Panda arms in a live episode: you drive them yourself, request by request, and you
design their tools yourself. A 3D printer at each arm's tool station prints your designs and the station mounts them on
that arm. Everything you do happens in the scene that is graded: there are no resets.

## The task

Uncap the sample tube, peel its seal, install the keyed filter and tighten the replacement cap, then seat the tube in the rotor.

Two robot arms stand side by side on a lab bench in a molecular-biology lab (Isaac Sim 5.1, PhysX: real contacts,
gravity on), both facing +x: the right arm and, to its left (toward +y), the left arm. `use_arm right` or
`use_arm left` selects the arm that the following requests drive (the right arm at the start); the other arm keeps its
last pose and keeps squeezing whatever its jaws hold. The two arms are real bodies: keep them out of each other's way.

- In front of the arms, a blue rack holds five 50 mL tubes in one row along world y, close together: only narrow gaps
  separate their bodies. Four tubes are open. One carries an orange, knurled screw cap on its neck.
- The capped tube stands loose in its hole: its sleeve keeps it upright until the new cap is tight, but it turns freely about its own
  axis. Turned on its own, the cap simply drags the tube round with it.
- The cap's thread is either right-hand (it loosens counter-clockwise seen from above) or left-hand (it loosens
  clockwise), and nothing visible tells them apart. The cap is screwed down to its seat: turned the tightening way it
  does not move relative to the tube at all; turned the loosening way it turns against a friction torque. The thread
  lets go once the cap has turned 540° (1.5 turns) relative to the tube in its loosening direction. The cap does not
  rise on the thread: after the thread has let go, the cap still sits on the neck and must be lifted off it.
- A green cap tray stands on the bench to the right of the rack.
- Each arm has its own light-grey tool-station cabinet with a black box on top (orange rim stripes) beside it. Both arms
  start with their stock fingers (T00). At its station an arm gets the stock fingers back (`request_tool T00`) or has
  one of your designs printed and mounted (`request_tool D:<name>`): the active arm goes to its own station. The prints
  of both arms count toward one limit; a design used on both arms is printed twice.

The foil has a raised hem at one edge. The waste bin is deeper than the green cap tray. A narrow teal filter hangs in a stand by its smooth collar. Its amber index shows the key direction. A violet cap sits low in a nest. Its sides are smooth and its recessed face has two opposite notches. The rotor has an inclined bore with a spring clip and an uphill index. The tube carries a white side mark.

Complete these stages in order. A touch counts from 0.4 N. Contact loads use the net push between bodies. For the tube squeeze, add the loads at both jaws and both arms. Each permanent damage limit uses the median over 0.1 s. A fracture leaves a dark line on the failed surface. Damage is permanent and fails the run even if you complete the remaining stages. Park the old cap and the foil before snapping the insert home. The first insert snap, final tightening and rotor capture establish the order of those irreversible assembly stages.

1. Hold the tube and unscrew its orange cap. The hidden breakaway torque is 0.12–0.22 N·m. Test for relative rotation to find the hidden hand. The tube cracks permanently above **45 N** of hand load. Its changing jaw opening under command indicates squeeze. Place the released cap with its centre inside the tray and below the rim, its lowest point within 4 mm of the floor.
2. Keep the tube held with the opposite arm and draw the tab back over the foil towards the opposite edge. The hidden peel load is **3–6 N** along the mouth. Keep the axial load within 0.58 times the lateral peel load (about 30° from the mouth plane). The resistance gives way when the bond releases. The hem carries both the sideways peel load and any upward pull. Pulling up above **9 N** permanently tears the seal. A torn seal comes loose under counterhold. A missed grip can be released and tried again. Leave the disc centre inside the waste bin, between 1 mm below its floor and its rim.
3. Take the insert from its stand and match its key to the mouth slot within **6°**. A misaligned key meets a stop. Back out and realign before pressing. Centre the insert within 2 mm and bring the underside of the collar within 1.5 mm of the mouth. Press until it clicks home at a hidden **8–14 N** axial load. The collar stays put under a gentle upward tug after it snaps. If it lifts, lower it and press again. A contact load above **40 N** from either the mouth or the hands (both jaw loads added) permanently cracks the insert.
4. Centre the new cap within 2 mm and bring its base within 1.8 mm of its seat. Starting tilted over **3°** cross-threads it. To clear a bad start, turn at least 10° counter-clockwise from the bad start and then lift more than 4 mm above the seat, then approach squarely. This replacement thread tightens clockwise through 18°. At the seat (within 1° of the stop), maintain **0.40–0.70 N·m for 0.2 s** through the drive face, while the opposite hand touches and counterholds the tube. Measure torque at the wrist and watch the tube mark. The tube may turn at most **5°** from its orientation on reaching the stop. Outside the torque band the dwell restarts. Back away from the stop to reset the angular reference. Tightening releases the rack sleeve.
5. Move the sealed assembly to the approximately **30°** rotor bore. Seat the bottom within **2.5 mm** of the spring centre with its axis within **3°** of the bore and its white mark facing uphill within **10°**. The spring retains it when all three conditions hold. If it does not catch, withdraw and realign.
6. Release both arms and both vacuums. For the final **1 s**, keep the old cap in the tray and the foil in its bin. The filter and replacement cap must remain within their centring and seating-depth tolerances relative to the tube, and the clipped tube must remain within the rotor tolerances. All five workpieces must remain free of hand or tool contact, moving below 1 cm/s and 0.1 rad/s. None may touch the room floor during the episode.

The supply poses, fixture positions, capped hole and tube heading vary. The thread hand, breakaway torque, peel resistance and snap force are hidden in both modes. The cameras show the indices and motion, and the wrist senses resistance.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the bench top is at z = 0.80; the right arm's base is at
  (0, −0.32, 0.812) and the left arm's at (0, +0.32, 0.812). Quaternions are (w, x, y, z).
- `observe` reports the active arm in its usual fields (joints, TCP, hand pose, jaw opening, tool, wrist force/torque)
  and both arms under `arms` (`right`, `left`); `arm` names the active one. In the contact names, the left arm's links
  and tools are `robot:L.<link>` and `tool:L.<tool>`. Each hand carries a wrist camera: `wrist` (right) and
  `wrist_left`.
- `move_hand` moves the working point (TCP) of the active arm's mounted tool: for the stock fingers the centre between
  the pads, for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; at `yaw_deg = ψ` a finger tool's jaws close along world
  (−sin ψ, cos ψ, 0). Both arms face +x, so `move_hand` accepts a yaw within 170° of 0. `tilt_deg` (at most 75°) tilts
  the tool axis about the jaw axis: at yaw ψ, a positive tilt leans the tool's lower end toward (cos ψ, sin ψ, 0).
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- Each hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach
  112 mm below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening,
  and closed on something wider than the commanded opening they push with a force that grows with the difference, up to
  the tool's force limit.
- A station's box opening is 250 mm along world x and 150 mm along world y and the box is 270 mm deep; the hand enters
  it from above pointing down, its long axis along world x, with the jaws fully open. A design that is too wide for
  the opening is refused before it is printed (`max_reach_mm` in `./robot spec`); a tool that reaches more than about
  240 mm below the wrist flange touches the box.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 900 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
