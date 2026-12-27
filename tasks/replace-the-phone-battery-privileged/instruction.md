# Phone battery change: back cover, connector and battery

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the phone's worn battery: undo the two screws, open the back cover onto the grey rest, unplug its ribbon, then unplug the old battery, withdraw both adhesive strips, remove the cell and put it
into the red bin, lay the new one in, reconnect both plugs, then press the cover on again and tighten the screws.

The robot stands at an ESD workbench of a repair shop (Isaac Sim 5.1, PhysX: real contacts, gravity on). A rugged outdoor phone
lies face down in an orange cradle that is fixed to the bench; the phone does not move.

- **The back cover** (olive green) lies flush in the phone's black side wall, with a hair-thin seam all round: it has no edge
  to grip. Two slotted screws hold it, in two opposite corners where the cover is cut out round them, their heads just below
  the cover's top. Each is either right-hand (it loosens counter-clockwise seen from above) or left-hand (it loosens
  clockwise), and nothing visible tells which. Both start at their seat: turned the tightening way a screw does not move at all;
  turned the loosening way it turns against a friction torque. The screws stop holding the cover once both are loosened by at
  least one full turn (360°); they hold it again when it is back on its seat with every clip clicked and both are back at theirs,
  in either order. They stay in the phone.
- **Snap clips** along both long sides hold the cover too. How many there are, where they sit and how strong they are cannot be
  seen. Under the cover's edge runs a narrow slot; it can be reached through the pry windows, five small openings in each
  long side of the side wall. A clip lets go where the cover's edge is lifted hard enough: one pry can free
  several of them, and those that have not let go keep holding. The middle of the cover is smooth; the ribbed rubber pads
  at its two ends are not: a vacuum cup does not seal on them. All the clips together hold more than a vacuum cup can pull.
- **The cover ribbon.** An amber fingerprint-sensor cable runs over a corner of the old battery to a second press-stud
  socket near the long side facing the blue tray and the grey foam rest. While this plug is in, keep the cover's centre
  within **84 mm in three dimensions** of the midpoint of that long edge of the seated cover, at its underside height.
  This applies during lifting, sideways travel and closing. Exceeding the reach tears the ribbon permanently.
  Open the cover toward that side and lay it flat inside the low grey rim to expose the plug. The yellow taped
  rectangle is beyond reach. Once unplugged, the cover can travel freely. The loose plug travels with it on its flex.
  Keeping the cover still, or returning it to the same pose on the foam, brings the plug back over its socket.
- **The old battery** (red mark) lies in a tight pocket, held down by two stretch-release adhesive strips.
  A yellow warning label covers part of its face; a vacuum cup does not seal where its lip lies on the label.
- **Stretch-release strips.** Two coloured tabs stand at the battery end away from the board. Disconnect both
  the cover plug and the old battery plug first. This clears the flex retainers and opens the two short-end
  channels. Draw each tab outward along its channel, flat against the phone back. The wrist feels steady drag.
  Its slow-pull resistance is hidden (5–9 N). Speed adds 0.18 N for every 1 mm/s of outward travel, so at
  20 mm/s the drag has already risen by 3.6 N. Each strip releases after a hidden 45–70 mm of travel.
  Watch the coloured film emerge and feel the tension fall. If a grip slips early, the tab retracts and can be
  taken again. Leave both withdrawn tabs on the exposed bench mat, each lowest corner within 1.5 mm of its surface.
- **Adhesive damage is permanent.** An installed strip tears if the resultant pull exceeds 18 N, if its pull
  is more than 25° out of the phone plane while the load exceeds half its hidden slow-pull resistance, or if
  the contact loads on both jaws together exceed 48 N. A torn strip leaves adhesive under the cell. While either
  strip remains, pulling up on the battery with more than 16 N bends it permanently. All four limits use the
  median of three consecutive 1/30 s readings (0.1 s). For the angle limit, readings below the load threshold
  count as zero degrees.
- **The old battery connector** is a small black press-stud plug on a short amber flex past one end of the battery. It is lifted straight off
  its socket by the lug that stands out on the side away from the battery, with a narrow gap under it; how hard it holds is not
  known. On the middle of its top sits a tiny red fuse chip that must not be pressed. Close round it stand fragile parts (the red
  outline on the green board): two brown coils and a tan row of capacitors.
- **The cover plug** has the same lug, delicate red chip and two spring studs as the battery plug. Its lug faces across
  the phone, a quarter turn from the battery plug, and its socket sits on a raised pad among board components. Take it
  off by its lug before lifting the old battery. A plug rising more than 0.8 mm from its seat registers as released.
  The camera shows the rise as the wrist load falls.
- **The new battery** (green mark) lies in the blue tray, turned another way than it has to lie in the phone. Its plug hangs on
  its flex, a little above its seat once the battery lies in the pocket. The plug goes onto two press studs, one under each end
  of its long side; it clicks when both ends are held home at once for a moment (0.1 s), against springs whose force you do not know.
  Pressed at one end only, it tips.
- **Reconnecting the cover ribbon.** Keep the cover aside so its outline clears the socket. For either connector, centre
  the plug within 0.9 mm and align it within 3° of the socket. Both ends must be within 0.3 mm of home together for 0.1 s. Lift off
  and check that both ends stay down. A plug still standing proud can be aligned and pressed again. The cover
  ribbon must have been unplugged and clicked back in before you close the cover.
- **Closing:** laid back into the frame, the cover rests on the open clips, about a millimetre too high. Centre it within 1.2 mm, with yaw within 2° and tilt below 4°. Each clip clicks when held within
  0.25 mm of its seat for 0.1 s. With every clip closed, the screws take hold within 30° of their seats when
  the cover centre is within 0.5 mm of seated height and the tilt is below 0.5°.
- On the bench: a red bin for the old battery; the grey foam rest for the tethered cover and a yellow taped rectangle farther away.
- A black tool station stands next to the bench. The robot starts with its stock fingers (T00). At the station the robot gets the
  stock fingers back (`request_tool T00`) or has one of your designs printed and mounted (`request_tool D:<name>`).

Success is judged on the episode:

- **Old battery in the red bin:** its centre inside the bin's inner footprint and below its rim, its lowest corner within 15 mm of
  the bin's floor.
- **New battery in the pocket:** the right way round (its long axis within 3° of the phone's, its plug toward the socket), its
  centre within 1.5 mm of the pocket's and its underside within 0.5 mm of the pocket's floor, tilted less than 1°.
- **New connector in:** it has clicked, and its plug is within 0.5 mm of its seated height and 1.0 mm of its seat sideways.
- **Cover ribbon intact and connected:** it stayed within reach whenever connected. Its plug has been taken off
  and clicked back in, within 0.5 mm of seated height and 1.0 mm sideways.
- **Cover closed:** it had been taken off (15 mm up or 10 mm aside), and at the end all four corners are within 0.5 mm of their
  seated height, its centre within 1.3 mm of its seat, turned at most 2° from the way it lay at the start (the camera glass
  tells its two ends apart), and every clip has clicked.
- **Screws tight:** after both had been loosened, both are back within 30° of their seat and hold the cover.
- **Nothing broken:** the old battery's flex tears if a corner rises more than 1.8 mm while either plug is still
  connected during extraction. It also tears if the old battery's own plug comes off with a battery corner more
  than 0.2 mm up. The robot and its tool must stay at or below
  5 N on the fragile board parts and on the fuse chips, and 40 N on the plugs. These contact limits use the net
  push per pair averaged over 1/30 s and the median over each 0.1 s window. The loads on both jaws add in a squeeze.
- **Released and still:** for at least the last 1 s of the episode all of the above holds, nothing of the robot or its tool
  touches the cover, a battery, a plug, a tab, a screw or the phone, the vacuum is off, and every part is still (speed below
  1 cm/s, angular speed below 0.1 rad/s).
- **Nothing dropped:** no part ever contacts the floor above 0.5 N.

What differs from scene to scene: where the phone lies and how it is turned, where across the phone the connector sits, how the
screws' slots stand, where the bin and the tray stand and which way the new battery is turned. Hidden, and not reported
anywhere: each screw's thread hand and friction torque; the clips' number, places and forces; the strips’ slow-pull resistances and release travels; the independent forces that release the battery and cover plugs and seat their studs. The wrist senses the load and the camera shows the step in plug height. Toward which end a battery's label sits also
differs; it can be seen, but it is not reported.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.788), on a riser plate on the bench top
  (z = 0.78). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads, for your
  designs the `tcp_mm` of the design. The tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close
  along world y; with `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world
  (cos ψ, sin ψ, 0). A flange tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round (never more than 180° in one
  request), so a larger rotation takes several requests. How far the wrist can turn at one place is limited by the arm's joints: if
  its stop is in the way, the hand turns the other way round as long as nothing presses on the tool, even if the tool stands in a
  slot (the reply has a `note`); otherwise it does not move (`reached: false`, with the `reason`).
- The arm is compliant: when it pushes hard on something, it also yields sideways by a millimetre or more.
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist flange. The stock
  fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm below the flange; they open
  to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and closed on something wider than the commanded opening they push with
  a force that grows with the difference, up to the tool's force limit.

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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1300 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
