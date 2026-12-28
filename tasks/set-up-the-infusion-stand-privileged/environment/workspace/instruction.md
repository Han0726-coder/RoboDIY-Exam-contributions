# Infusion set-up: bottle cap, spike, vent and clamp

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Make the infusion ready: take the cap disc off the green-banded bottle and the sleeve off the drip set's spike, both into the
waste bin, push the spike through the marked port of the bottle's stopper, open the air vent and close the roller clamp.

The robot stands on a riser plate on a wide steel trolley on a hospital ward (Isaac Sim 5.1, PhysX: real contacts, gravity on). On
the trolley round it, nearest the tool station first:

- **The roller clamp:** a small blue block that does not move, with a track along its top, 10 mm wide and 25 mm deep under a
  mouth 7 mm wide. In the track lies a white roller, its top 17 mm below the block's upper side. One end of the track is
  closed and marked red. The roller slides toward that red end against friction. Under it, the tube pinches shut against a
  ramp. The exact pinch point is hidden and varies between sets. The paint shows the direction to push. Watch the roller
  as you advance and feel for the rise in axial wrist force when motion stops. The tube bottoms there. Within the last
  0.25 mm before bottoming, a forward push over 42 N shears the roller axle permanently. Back off when the tube closes.
- **The waste bin:** a small open yellow box.
- **The bottles:** three glass infusion bottles stand in a grey holder in a row, 6 mm apart, their necks upwards; neither the
  holder nor the bottles move. One has a green band. Each neck ends in an aluminium crimp, 33 mm across, closed by a blue
  plastic cap disc, 32 mm across and 3 mm thick, that does not stand out over it. Under the disc's edge there is a slot all round, 2 mm high and 3.5 mm deep. The disc
  is smooth (friction coefficient 0.15). It comes off only when something that reaches at least 0.8 mm in
  under its edge pulls it straight up, harder than a force that is not reported; prying against the crimp does not free it. Only upward load in the slot counts.
  The crimp must bear less than half that load, otherwise the disc stays sealed. Unload and reseat a missed grip.
- **The stopper:** under the green-banded bottle's disc, level with the crimp, is a grey rubber stopper with one marked port: a
  white ring 9 mm across, off the stopper's middle; on which side can be seen only once the disc is off. The rubber catches the tip when it is inside the ring, more than 0.3 mm and less than
  30 mm below the face, and tilted less than 10°. It grips the spike all the way with a force that is not reported.
  Raising the tip more than 0.5 mm clear releases that grip and permits another approach.
- **The stand with the drip set:** two white side walls, 27 mm apart, open in front (toward the robot), and between them a plate with
  a hole. The drip set hangs on the plate by its two wings. It is one rigid piece: a hollow spike, 6 mm across, at the bottom; a
  round collar, 14 mm across and 5 mm high; the wings, a flat bar 30 mm long, 12 mm wide and 3 mm thick; above them the clear drip chamber, 15 mm across, and on it, just as wide, the
  head with the air vent, 73 mm above the wings in all. Only the section of tubing pinched by the clamp is represented mechanically. The set lies loosely on the plate.
  Beside the wings, which lie front to back, four small fixed rails stand on the plate, 2.5 mm high and 0.6 mm away: they cover the wings' sides
  from 8.5 to 12 mm either side of the middle, so the sides are free only between them (17 mm) and over the last 3 mm at each end.
- **The sleeve:** a blue tube, 11 mm across, closed below by a knob 14 mm across, is pushed onto the spike from below; it hangs under the
  plate, between the walls. While the set rests in its stand, it comes off downwards when it is pulled harder than a force that is not reported. Its thin wall splits permanently above 42 N of radial squeeze,
  both jaws added together, even after removal. Watch the jaw opening as contact stops it closing. Further commanded
  closure loads the wall without appreciably changing the opening. How long the spike is cannot be seen until the sleeve is off. The spike is sterile: nothing but the bottle may ever touch it.
- **The air vent:** in the top of the set's head is a recess, 6 x 5 mm; in it, 8 mm down, lies the end of a red lever. Pushed down harder
  than a force that is not reported (0.1 s median, still pressing at release), the lever turns about its hinge, by 30° to its stop; from 25° on the vent is open. The lever stays where it is left.
  At 28° and beyond the last part of its travel loads its thin hinge against the stop. More than 20 N downward on the
  lever there cracks the hinge permanently. Watch the red tip turn and feel the axial wrist force climb on bottoming.
- **The tool station:** a cabinet with brush seals, striped in orange, beside the trolley. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm). No part here
  has a surface a suction cup seals on.

Success is judged on the episode. At the end:

- **Spike through the port:** the spike is in the marked port all the way: the collar's underside within 1.5 mm of the crimp's upper
  side, the set tilted at most 3°.
- **Air vent open:** its lever is turned by at least 25°.
- **Clamp closed:** the roller is within 1.5 mm of the hidden tube pinch point.
- **Cap disc and sleeve in the bin:** each has come off, and its middle is within 45 mm of the bin's middle along x and along
  y, from 2 mm below to 60 mm above the bin's floor.
- **Other bottles closed:** their two cap discs are within 1 mm of where they were.

And over the whole episode:

- **Sleeve wall, vent hinge and roller axle whole:** the three damage limits above apply throughout the episode. Each
  uses the median of three consecutive 1/30 s mean contact readings (0.1 s). Squeeze counts transverse contact on the
  sleeve, each jaw separately. The vent counts downward force on the lever; the axle counts forward force on the roller.
  A fracture leaves a dark split on the affected part. A broken pivot frees its lever or roller in its housing. Unloading after a fracture cannot repair it. A light probe
  followed by withdrawal can be repeated.
- **Spike sterile:** nothing but the green-banded bottle (and the sleeve it came in) touches the bare spike (more than 0.05 N as a median over 0.1 s).
- **Drip chamber whole:** the robot and its tool never press on the clear chamber or its head with more than 6 N, at any time in the
  episode (all their contacts together, so the forces of both jaws add up, as a median over any 0.1 s; pushing on the vent's lever does
  not count, nor does the side load which that push puts on the recess's walls, up to the size of that push). Its skin is wet and slippery (friction
  coefficient 0.08). The wings stand any squeeze.
- **Bottle whole:** the load on the green-banded bottle (its glass, crimp and stopper) never exceeds 150 N. What counts is the smaller of the
  contact force on it (the set's and the tool's, plus the rubber's full grip whenever the tool presses on the set in the port) and the net
  force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median over any 0.1 s, at any time in the episode.
- **Other bottles untouched:** the robot and its tool never touch them or their caps with more than 1 N, measured in the same way.
- **Nothing dropped:** the cap discs, the sleeve and the drip set never touch the trolley or the floor above 0.05 N as a median over 0.1 s. Contact through the bin floor by a discarded disc or sleeve inside the bin outline is allowed.
- **Released and still:** for at least the last 1 s of the episode everything is in its place, robot and tool contact on every part is at most 0.005 N, nothing is attached, and each moves at most 2 mm.

The cap and sleeve fits need a sustained axial pull (a 0.1 s median above their hidden release load, still pulling
at release). The sleeve also needs its set supported on the plate. A downward press on the cap, a sideways slide and
pressure on the wings do not undo either fit.

You may do the jobs in any order the scene allows. Partial progress is counted in the order disc, sleeve, spike, vent, clamp: a job
done earlier counts when its turn comes.

What differs from scene to scene: where everything stands on the trolley (by a centimetre or so) and how it is turned, which
bottle has the green band, how high the bottles stand, on which side of the stopper the port is, where the roller starts and where its tube bottoms. Hidden, not
reported in either mode: how hard the cap disc, the sleeve, the stopper's rubber, the vent's lever and the roller resist, and how
long the spike is.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the trolley's
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis, and a finger tool's x axis (across the finger's
  width), point along world (cos ψ, sin ψ, 0). `tilt_deg` tilts the tool axis about the jaw axis. A flange tool is
  fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide
  and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they
  open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something
  wider than the commanded opening they push with a force that grows with the difference, up to the tool's force
  limit; stopped by something while opening, they push outward the same way.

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
