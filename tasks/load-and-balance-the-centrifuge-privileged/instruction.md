# Centrifuge run: rotor lid, tilted tubes and balance

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Get the centrifuge ready to spin: close the orange tube and put it into the rotor opposite the blue one, move the yellow tube
to the rack, screw the rotor lid back on and release the rotor's brake.

The robot stands on a riser plate on a laboratory bench (Isaac Sim 5.1, PhysX: real contacts, gravity on). On the bench
round it:

- **The centrifuge:** a white box with a round chamber, 190 mm across; it does not move. Its big lid stands open behind the
  chamber, upright. The rotor lies deep in the chamber: the rotor lid's top is about 46 mm below the deck, the mouths of the
  rotor's bores about 70 mm; the hand does not fit into the chamber.
- **The rotor lid:** a flat blue disc, wider than the stock fingers open, without a knob. In its middle is a round recess, 36 mm
  across and 20 mm deep, and at its bottom a small wing nut on the rotor's stud: a round hub with two flat wings, 31 mm across and
  2.5 mm thick at their backed bases, almost as tall as the hub. Each wing has a thin upper edge. More than **21 N on either upper edge**
  from the robot or tool permanently folds it. A shallow engagement loads the thin edge. If the hand climbs or the wrist load rises
  without the nut following, unload and re-seat against the broad lower faces. The nut is captive in the lid.
  One full turn (360°) the undoing way releases the thread. Which way
  that is and how hard the nut turns are not reported. A rubber seal then still holds the lid down until it is pulled up harder
  than the seal holds (not reported) and lifted over 3 mm along the rotor axis; put back, the lid lies loose. Three ears on the lid also run under a spring-mounted retaining band.
  The three windows through the band are 120° apart. Each window spans 18° and each ear spans 6°. Their clocking relative to the
  seated lid is **hidden and varies by scene**. Look down at the gaps around the rim, or test with a light axial lift.
  Under a ledge the lid takes up about 1 mm of play and then pulls the band up with it. At an opening the lid rises while the band stays down.
  More than **9 N axial pull through the ears against the band** tears the band free of its mounts for good.
  Lower until the band relaxes before changing angle. Note the opening you used. Return through the same or an equivalent opening,
  lower the ears beneath the band, then rotate them back under its ledges. With the lid secured, each ear centre must be **at least 18°**
  from the nearest window centre. The lid sits on the rotor again when it lies flat on the
  rotor's rim over the stud. When replacing it, check the height of the nut relative to the lid against its original seated height.
  The insert has three lead-ins spaced 120° apart. Their angular position is hidden. Between them the nut stands 1.8 mm high on a crest.
  Turn it gently in the **undoing** direction until it drops to its original height. Watch the wings against the recess, or probe their height
  with light contact. The low region is 16° wide. Reverse there. Continuing the back-turn can carry the nut past the lead and up again.
  Tightening a high nut by more than 14° from its furthest back-turned position under tool contact permanently strips the polymer lead.
  Once in the lead, tighten at least 15° and below 345° undone for the thread to catch. The nut stops at its seat. If the loose nut reaches
  its 540° captive stop before a drop, lift the lid clear, wind the loose nut back and replace the lid to try again. Beside the
  centrifuge lies a round mat, a place for the lid. The lid's flat top is smooth: a suction cup can seal on it.
- **The rotor:** a funnel of eight flat faces, each with a round bore square to it. The bores lean inwards by 45°: a tube in the
  rotor points up and towards the middle. In one bore stands the balance, a tube with a **blue** cap; 90° from it stands a tube
  with a **yellow** cap, which has no partner. They stand about 12 mm proud of the rotor's face. At the bottom of each bore lies a
  rubber cushion; how deep it lies in the bore opposite the blue tube is not reported (a tube let go in a bore slides down by
  itself). The rotor's brake holds it still against far more than the nut takes.
- **The tubes:** snap-cap tubes, 60 mm long, 15 mm across, their rims and caps 17 mm. Only the cap and a short neck under the rim
  stand above the rack. The orange tube has a thin straight wall between the bottom taper and the reinforced rim.
  More than 24 N on this wall from the robot or tool, both jaws added, buckles it permanently, leaving white stress creases below the rim. When the measured jaw opening
  starts to lag the commanded opening, the jaws have met the wall. Further closure increases the load even if the wrist reads very little.
- **The rack:** 4 rows of 5 tubes (rows along x) with grey caps that do not move, and among them, never at the edge, yours with the
  **orange** cap. Along a row 3.5 mm are free between the caps, between the rows 6 mm. On the rack's -y side, apart from the
  others, is one free well. The orange tube's cap is a snap lid, hinged on one side, and only half closed: it stands about 10°
  open and clicks shut, level with the caps beside it, when it is pressed down hard enough (not reported). It has to be shut before the run.
- **The brake button:** at the bottom of a pinhole, 5 mm across, in the grey strip of the deck in front of the chamber (a red
  ring marks it). It has 3 mm of travel; pushed at least 1.6 mm in for 0.2 s, it releases the rotor's brake for good, and the rotor
  turns freely from then on, also under the wing nut. How deep the button sits and how hard its spring is are not reported.
- **The tool station:** a cabinet with brush seals, striped in orange, beside the bench. The robot starts with its stock
  fingers (T00). At the station the robot gets the stock fingers back (`request_tool T00`) or has one of your designs
  printed and mounted (`request_tool D:<name>`). A tool must pass through the station's opening (250 x 150 mm). A design
  can be a suction cup (see the printer's documentation): of all the parts only the rotor lid is smooth and flat enough.

Success is judged on the episode. At the end:

- **Orange tube shut:** its lid has clicked and is open at most 2°.
- **Balanced:** the orange tube stands in the bore opposite the blue tube's, its bottom within 1.5 mm of the cushion, within 2 mm of
  the bore's axis, its own axis within 4° of the bore's; the blue tube stands in a bore of the rotor within the same limits.
- **Yellow tube in the rack:** it stands in the free well (or in the well the orange tube came from): its bottom within 7 mm of
  the well's axis and within 2 mm of the rack's base, tilted at most 12° (let go, a tube leans a little in its well).
- **Rotor lid screwed on:** it lies within 0.5 mm of its seat, its middle within 2 mm of the rotor's axis, tilted at most 1°; the
  wing nut is on its thread, at most 20° from its seat, with the ears parked at least 18° from a window centre.
- **Brake released:** the button has released the rotor's brake.

And over the whole episode:

- **Rack not overloaded:** the orange tube is never pressed on the rack with more than 60 N.
- **Neighbours left alone:** the robot and its tools never push on the grey-capped tubes with more than 15 N (all contacts
  on them together; the rack itself does not count).
- **Nut wings and lid keeper intact:** both wings and the spring band must survive the 21 N crown and 9 N axial pull limits above. Both jaw loads count on each crown. The band load is the combined upward pull of the ears against the ledges.
- **Sample wall and nut lead intact:** respect the 24 N wall and 14° crest limits above.
- **Button carrier intact:** over 34 N on the button permanently cracks its carrier, leaving a dark split across the button face, including if it has already released. Feel for the spring first.
  Near the end of its 3 mm travel, force rises sharply with little additional motion. Back off before forcing the stop.
- **Nothing dropped:** no tube touches the bench or floor, and the rotor lid never touches the floor (contact above 0.05 N).
- **Released and still:** for at least the last 1 s of the episode all of the above is in place, nothing of the robot or its tool
  touches the rotor, its lid, the nut or a tube (contact above 0.005 N), no vacuum holds anything, and each part moves at most 1 mm.

For force limits, average each contact pair’s force vector over 1/30 s. For the keeper use the net outward component along the rotor axis. For the other limits take the magnitude of each relevant pair and add them.
Opposing jaws count separately. The limit applies to the median over any three consecutive samples (0.1 s), including during a hold.
The same median applies to the tightening excursion on a crest. A single physics-step impulse cannot by itself break a part.
Once a wing crown, keeper band, tube wall, nut lead or button carrier is damaged the run cannot succeed.

You may do the jobs in any order the scene allows. Partial progress is counted in this order: rotor lid off (at least 25 mm lifted or 60 mm sideways), orange tube shut,
orange tube in the rotor, yellow tube in the rack, rotor lid screwed on, brake released.

What differs from scene to scene: where the centrifuge, the rack and the mat stand (by a centimetre or so), how the rotor is turned
(the bore opposite the blue tube points roughly towards the robot), on which side the yellow tube stands, where in the rack the
orange tube stands and which way its lid's hinge points, where the free well is along the rack, where the pinhole is along the
strip, how the wing nut stands. Hidden, not reported in either mode: where the keeper windows line up, where the nut's three lead-ins start, which way it undoes and how hard it turns, how hard
the rotor lid's seal and the orange tube's snap lid hold, how deep the bore opposite the blue tube is, how deep the brake button
sits and how hard its spring is.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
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
  flange. The stock fingers are about 18 mm wide and 15 mm thick at their tips (shut, the pair is 30 mm across along the
  jaw axis), thicker further up, and reach 112 mm below the flange; they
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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1150 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
