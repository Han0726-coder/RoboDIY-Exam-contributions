# Coffee grinder service: hopper, adjusting ring and burr

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Replace the worn upper burr, remove the pebble, and return the grinder to service.

The green grinder is fixed to a café counter. A flat lid sits inside the amber hopper rim. The orange price sticker in its middle is porous. The hopper has four small dogs on the inside of its wall, under the lid, and a bayonet with a stop in one direction. Under the hopper, a recessed metal adjusting ring (the adjuster) has two round holes and a small central port. Its thread runs a turn and a half. The hopper and the ring each carry a small index dot. Remember where it points when the part comes free: the part goes back in at that angle. A part that lies in place within 4 mm of the axis catches when it is within 9° of that angle, or when it is turned towards closed through it.

Two green mats lie beside the grinder. Park the lid on the mat nearer the robot base and the hopper on the other. The blue parts tray has two supports for the adjuster. A pebble lies down the narrow feed throat. Put it in the small ochre bin. The brownish worn burr lies in its pocket, held by dried coffee. Put it in the red scrap bin. A bright replacement rests on a pale stand. Its notch must clear the locating pin before the burr will sit flat. Reassemble the adjuster, hopper and lid.

The grinder and dishes change position between scenes. The index orientations and the spare burr's orientation also vary. The bayonet's unlocking direction, the adjuster's thread hand and the force needed to release the worn burr are hidden.

Meet the following conditions. States 1–9 are credited in this order: each must hold at some moment after the one before it was reached. Positions refer to the centre of a part’s underside. Each parked part must be released.

1. Park the lid flat on its mat, within 12 mm of centre, 3 mm of the mat surface and 5° of upright.
2. Unlock and park the hopper on its mat to the same tolerances.
3. Fully disengage the ring and park it in the blue tray to the same tolerances, measuring height from the supports.
4. Leave the pebble in its bin, within 23 mm of centre and between 1 mm below and 17 mm above its floor.
5. Leave the worn burr in the scrap bin, within 19 mm of centre and in the same height range.
6. Seat the replacement within 1.5 mm of the axis and 0.8 mm of the shoulder, tilted at most 2°, with the notch within 6° of the pin.
7. Engage the adjuster and screw it to within 6° of its seat. Its axis must be within 1.5 mm, its height within 1 mm and its tilt at most 2°.
8. Engage and lock the hopper to within 5° of its stop, with the same position and tilt tolerances as the adjuster.
9. Replace the lid within 3 mm of the hopper axis and 1.5 mm of its land, tilted at most 2°.
10. Do not press with the robot or its tool on the grinder body (housing, foot, chute, catch cup, throat, burr pocket with its pin, threaded bore) with more than 100 N. What counts is the smaller of the contact force between the robot or tool and the grinder body, a press through a part not included, and the net force that the wrist sensor reads (`wrist_wrench`), averaged over 1/30 s, as the median over any 0.1 s, at any time in the episode. Do not load the lid with more than 50 N, by the same median over the whole episode; there the contact forces of robot and tool count, and those of both jaws add up.
11. Keep all six movable parts off the floor throughout.
12. Hold conditions 4–9 for the final second. Release every part, turn off vacuum and keep the robot and tool clear of the parts. Each part must stay within 2 mm and 2° of its pose at the start of that second.
13. All parts must remain dynamic with gravity enabled. Only the declared mechanical joints and the station's modeled vacuum seal are permitted. Release the seal before finishing.

World z points up. Positions are in metres, times in seconds and angles in degrees. Quaternions use (w, x, y, z). The TCP is the working point of the mounted tool. At zero yaw the jaws close along world y and the tool points down. A yaw of 90° turns the jaw travel to world x.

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

- At most 6 prints per episode; each costs 60 s of the episode's simulated time. The episode has 1800 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

120 minutes of wall-clock time from the start of your session.
