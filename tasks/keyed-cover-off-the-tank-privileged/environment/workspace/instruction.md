# Keyed cover off the tank

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Take the square access cover off the parts-washer tank and lay it flat on the grey bench mat.

The robot stands at a steel fitter's bench in a maintenance bay (Isaac Sim 5.1, PhysX: real contacts, gravity on).

- A parts-washer tank stands on the bench, bolted down: it does not move. Its machined top plate carries a square
  rebate with a flat floor, and the cast-aluminium access cover sits in that rebate with its top face flush with the
  plate and a narrow gap all round. The cover is a casting, not a flat plate: it has an underside peripheral rim rail
  and four underside bosses, so it stands on those, and its top face carries cast anti-slip ribs and a raised perimeter curb to contain solvent. The casting
  weighs 1.914–1.916 kg — a declared interval, the same in every scene; this instance's own mass is not reported.
- Four orange L-shaped hold-downs keep the cover seated during vibration. Each straddles a corner and
  slides independently along the diagonal of the cover. A spring returns it toward the centre. Each wing
  has a low toe over the edge of the cover and a raised tab farther out. Fixed grey splash hoods
  on the plate shield the slide guides. The tabs travel under these hoods.
- Four cast pockets are sunk into the cover's top face, one towards each of its four sides. From straight above all
  four look identical. One opposed pair of them is undercut beneath the outboard edge of its neck, part-way down, and
  will take a load from below; the other pair goes straight down and will not.
- The tank and the cover are flooded with degreasing solvent, so every wetted surface of both is slippery:
  mu_s 0.05, mu_d 0.045. That is a declared property of the scene, stated here rather than hidden — it is not
  something you have to discover.
- A grey bench mat lies on the bench beside the tank. That is where the cover must end up.
- A grey tool-station cabinet with a black box on top stands next to the bench. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). No object here can be held by a vacuum cup.

Success is judged on the episode:

- **Hold-downs:** at the end, each slide is within **0.5 mm** of its original stop.
- **Off the tank:** at the end, the cover's centre is at least 60 mm clear of the rebate footprint it came out of.
- **On the mat:** every corner of the cover's plate is at least 5 mm inside the mat's outline.
- **Resting:** the cover's lowest point is within −0.5 to +2.0 mm of the mat's top face — lying on it, neither held
  above it nor pressed into it.
- **Flat:** the cover's tilt from horizontal is at most 5°.
- **Released and still:** nothing of the robot or its tool touches the cover above 0.5 N, no vacuum and no attachment
  hold it, the TCP is at least 25 mm clear of the cover's box, and its pose changes by less than 1.0 mm/s and 2.0°/s.
- **Held:** all conditions from "Off the tank" to "Released and still" hold at *every* sample of the last 1 s, not only at the final one. A cover still
  settling during that second fails, even if it is correct when the log ends.
- **Carried level:** the cover comes out of the tank flooded with solvent, and its cast pockets and anti-slip ribbing
  hold that solvent on the top face; tilt it far enough and the solvent goes onto the bench. So while the cover is
  carried, its tilt from horizontal stays within 12° — in *any* direction, not about one chosen axis. The carry
  begins the moment the cover comes **out of its rebate** — its underside up to the tank's top plate, an 18 mm rise
  of its centre, also when it is tilted — and from then on every sample in which a tool bears on the cover above 0.5 N is judged, however
  high or low the cover is being held. Taking it down early does not end the carry: the whole way across and down to
  the mat counts. If the cover never leaves the rebate there is no carry to judge, but then the conditions above
  have already failed.
- **Nothing driven into the fixtures:** two separate caps (each on the net push on the thing named, averaged over 1/30 s, as
  the median over any 0.1 s).
  - The **cover** never presses with more than 150 N on any one of these, each taken by itself: the machined top plate
    (with its rebate and the fixed hoods), the tank body (with the orange hold-downs and their spring housings), the
    mat, the bench, the floor.
  - **Your tool and the robot**, added up, never press with more than 60 N on the machined top plate (with its rebate and
    the fixed hoods). This cap watches the tool, not the cover: a reaction foot, a prying fulcrum or a jack bearing on
    the plate is what it measures.
- **Not dropped:** the cover never touches the floor, and its lowest point never goes more than 5 mm below the mat's
  top face at any sample.
- **Physics integrity:** the cover is a dynamic rigid body with gravity on and not kinematic, and any joint that
  references it is declared and not driven. Your program cannot affect this; it fails only on a malformed scene.

What differs from scene to scene: where the tank and the mat stand on the bench, **which way the tank is turned** — the
rebate, the ribbing across the plate and the cover seated in it all turn with it — the cover's own rotation inside its
rebate, which opposed pair of pockets is the undercut pair, and how deep that undercut runs. Neither of the last two is
reported in either mode, and nothing that is reported is a function of either of them: the cover's mass is given as a
range covering the whole undercut interval for exactly that reason, since the casting gets lighter as the undercut
deepens. Of those two, only which pair is keyed changes what a solution has to do.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.792), on the bench top.
  Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With
  `yaw_deg = 0` the jaws close along world y; with `yaw_deg = 90`, along world x. `tilt_deg` rotates the hand about
  the jaw axis itself. For a finger pair the working point is the point at the height of `tcp_mm` on the hand's axis (x
  and y are not used); for a flange tool all three components count.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange. A finger tool's jaw drive pushes with up to its force limit in either direction (closing or
  opening). `set_jaws` returns both `commanded_opening_m` and `measured_opening_m`, and `observe()` reports
  `jaw_opening_m`: what the jaws reached is not always what was commanded.
- Friction between two surfaces is combined as the *minimum* of their two coefficients, so a grip cannot be made
  grippier than the part it holds.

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
