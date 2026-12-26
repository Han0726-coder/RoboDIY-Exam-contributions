# Desktop PC upgrade: side panel, graphics card and SSD

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Install the SSD and replacement graphics card, park the old card in the red tray and close the case.

A desktop PC lies on its side, fixed to a service bench. Its metal side panel rests in a shallow recess; its top is 1.8 mm above the rim. Two captive slotted fasteners sit in notches on opposite edges. Each has a quarter turn of travel and a hard stop in the other direction. The paper service label interrupts the smooth panel surface. Vacuum holds on the bare metal of the panel only, not on the paper, the cards or the SSD. Yellow tape marks the panel's place on the mat.

The red stripe identifies the installed card. A pale latch is visible through a deep, narrow guide beside one end. Pressing it over centre leaves it down so the same arm can withdraw the card. The connector resists extraction and binds when pulled at more than about 8° of tilt. The red tray has two rests for the shroud. The replacement stands on a blue carrier and has a green stripe.

The old shroud covers the SSD connector. The SSD, the little green board, rests at an angle on an open tray. With the wrist pointing down, present the gold edge to the socket at the board's entry angle. Its seat is on the lower lip of the socket, midway between the side guides and 1.4 mm in front of the black block. The edge engages when it comes to rest within 2 mm of the seat, at 20–25° and square to the socket within 3° (yaw and roll). An engaged board stays up at its slant when released and pivots about that edge; a board that drops flat has not engaged and must be presented again at the slant. Press the opposite end down until the retaining clip catches, about 0.5° before flat; a tail that has not caught springs up again. The replacement graphics card goes straight into the vacant slot; pressed right home, within 0.5 mm of its seated height, it latches and the retention latch returns. Finish by putting the panel in its recess and turning both fasteners home.

The placements, fastener slot orientations and label position vary. The cam hands, friction torque, latch resistance, connector extraction and insertion forces and SSD clip force are hidden. The paper can be located by sight or by loss of seal.

**Success conditions**

The order counts: each of the steps 1 to 8 must be reached after the one before it.

1. Open both captive fasteners through at least 86° in their respective releasing directions.
2. Release the level panel on the mat. Its centre must be within 15 mm of the marked centre, its height within 1 mm of resting height, and its tilt at most 1°.
3. Press the retention latch until it clicks down.
4. Clear the old card from the slot and leave it resting in the red tray, released, with the whole shroud inside the rim in plan view. Its lowest shroud edge must lie below the rim and at or above the tray floor with 1 mm allowance.
5. Engage the SSD nose at 20–25° to the motherboard. Keep the wrist within 3° of vertically down whenever the tool or hand contacts the SSD above 0.005 N.
6. Catch the tail under its spring clip. Its final angle must be within 1.5° of flat and its nose within 2 mm of the socket seat.
7. Seat and latch the replacement card. Its error in each horizontal direction must be at most 2 mm, its height error at most 1 mm and its tilt at most 2°. The latch must return to within 0.8 mm of its raised height.
8. Secure the seated panel. Its centre must be within 2 mm horizontally and 0.8 mm vertically of its seat, with at most 1° tilt and 2° yaw error. With the panel in its recess, turn both captive fasteners from open to within 12° of closed.
9. Do not push or pull vertically with the hand or its tool on the latch with more than 30 N, nor with more than 80 N on any of these: the replacement card, the case (walls, rim, panel ledge, fastener posts and motherboard), the card slot (with the shroud rests), the SSD socket (with its lip, side guides, standoff and clip) and the adjacent coolers (with the latch guide). What counts is the smaller of the vertical contact force on the part and the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median over any 0.1 s, at any time in the episode. On the SSD the vertical contact force alone counts, limit 30 N, as the same median over the whole episode; the forces of both jaws add up.
10. Keep every workpiece off the floor throughout (floor contact above 0.02 N fails).
11. Hold the completed assembly for the last second with all parts released, no vacuum attachment, hand or tool contact at most 0.005 N, part speeds below 0.01 m/s and angular speeds below 0.20 rad/s.
12. The platform checks that every workpiece stayed a free body under gravity, held only by contact, by suction and by the PC's own fasteners, latch, slot, socket and clip. Nothing you can do through the robot breaks this.

World coordinates are metres, z up. Yaw is positive counter-clockwise viewed from above. The card pose is at the centre of its footprint at connector-tip height. The SSD pose is at the middle of its gold edge, with local +y toward the tail. Use newtons for forces and degrees for angles.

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

- At most 5 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1600 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
