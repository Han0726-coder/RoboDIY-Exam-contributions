# Run a spectrometer measurement

You operate a simulated Franka Panda arm in a live episode: you drive it yourself, request by request, and you design
its tools yourself. A 3D printer at the tool station prints your designs and the station mounts them on the robot.
Everything you do happens in the scene that is graded: there are no resets.

## The task

Exchange the blank for the sample, seal it, select the method filter and start the measurement. Complete the following operations in order. Leave the blank in its new well, the sample sealed and aligned, the filter selected, the chamber latched and the green measurement lamp lit.

1. **Open the chamber.** A spring rail lies in a narrow slot beside the lid’s sliding socket. Depress the rail at least 2 mm while driving the lid sideways with the same mounted tool. The pawl catches if the rail rises. Re-engage within 2 mm of the last driven position and continue to the open stop, within 2 mm of full travel. Return to the closed stop to repeat a missed opening.
2. **Exchange the blank.** The empty quartz cell sits below the port face. There are small returns inside its mouth. A hidden 4–8 N leaf spring resists lifting, then releases with a step in height and a drop in wrist load. Release the blank upright in any originally empty rack well, centred within 2 mm, its underside within 1 mm of the well floor and its tilt below 4°. More than 20 N from the two jaws together breaks it permanently. Watch the measured jaw opening against the commanded opening as the drive loads up. A descent faster than 5 cm/s over 1/30 s, or contact with the room floor, also breaks it. On a straight move the hand can reach 1.5 times its commanded speed.
3. **Seat the sample.** The open, blue-filled quartz cuvette must never tilt more than 12° from vertical. It is 12.5 × 12.5 × 45 mm with 1.25 mm walls and a 10 × 10 mm mouth. Its two clear optical windows oppose one another, and its other two faces are frosted. The rack has four square wells 13.6 mm across and 15 mm deep. Lower the sample into the spectrometer’s 14 mm square well with the clear-face normal within 10° of the orange beam arrows, either way round. Its centre must be within 2 mm of the axis, tilt below 3°, and its underside between 0.5 mm below and 1 mm above the holder floor. The floor depth is hidden. Only the top 12 mm of the well can be seen. Feel for the floor by lowering in small guarded steps and watching for loss of downward travel. With the underside below the port face and the centre within 7 mm of the axis, descent faster than 5 cm/s over 1/30 s cracks the sample. Contact with the room floor also fails the run.
4. **Fit the stopper.** The small PTFE plug has a post and a sliding seal collar with a relief cut through one corner. The sample has a raised, thin glass overflow vent at one of its four rim corners. Its clocking is hidden and changes between cells. Look down on the rim, or compare the four corner heights by light guarded touch. One corner contacts early. Above 3.0 N of net contact push on the vent its lip chips permanently, including during inspection. A high first contact or a collar standing proud is the warning to lift clear and realign. Face the relief toward the vent, within 8° about the cell axis, before applying the sealing load. Seat it squarely in the sample mouth, within 1.5 mm of centre, with the collar within 1 mm of the rim and the stopper within 4° of upright. The hidden seating force is 6–12 N. The collar clicks and takes up at least 2 mm relative to the post. Watch the collar or feel the release. A transmitted stopper load above 30 N cracks the quartz permanently, including after the click.
5. **Select the filter.** Through the slot, only the dimpled rim is accessible. The red card gives the required number on the instrument’s 0–11 display. The wheel moves either way in 30° detents. Each detent resists with a hidden torque of 0.15–0.35 N·m. Feel the resistance ease, lift clear and re-engage as needed. Leave the wheel within 3° of the chosen detent.
6. **Close and start.** Bring the lid back to within 2 mm of its shut stop, release the spring rail and let it return to within 1 mm of rest. Its pawl clicks. The start button lies at the bottom of a pinhole. Its depth and spring stiffness are hidden. Approach by touch. The amber light shows when the hidden actuation force of 3–7 N has been reached. The amber transition marks the electrical make point. The diaphragm tolerates at most 0.45 mm of additional downward plunger travel beyond that point. Further loaded travel permanently creases it, even below the 15 N force limit. Advance in small increments and watch amber or feel the first contact before increasing the load. Hold the actuated position continuously for 2.0 s with the assembly correct until the green lamp lights. Losing contact, load or alignment restarts the hold. More than 15 N on the button permanently damages it, even before the instrument is ready.

Force limits use the median of three consecutive 30 Hz readings (0.1 s). Each reading uses the net contact push. The vent limit applies to each contacting body. Switch overtravel uses the same three-reading median, counting only plunger travel with more than 0.25 N applied by the robot. Returning travel into the safe range is allowed. The blank’s two jaw pushes are added before taking the median. A damaged part or spilled sample fails the final inspection even if the instrument completes its cycle. Release the assembly and let it settle. For the final 1 s all parts must stay assembled as specified, free of robot or tool contact over 0.25 N, moving below 1 cm/s and rotating below 0.1 rad/s. The same 0.25 N threshold applies to the blank’s release and floor contacts. The scene uses physical contacts, gravity and the declared instrument mechanisms.

The instrument and rack positions and orientations, sample well and window orientation, card number, holder depth, vent clocking and spring loads vary between episodes. The robot starts with stock fingers. The black tool station prints and mounts submitted designs, or restores the stock fingers on request. None of the parts accepts a vacuum seal.

Conventions:

- Units: metres, seconds, degrees. World frame: z up; the robot base is at (0, 0, 0.812), on a riser plate on the bench
  top (z = 0.80). Quaternions are (w, x, y, z).
- `move_hand` moves the working point (TCP) of the mounted tool: for the stock fingers the centre between the pads,
  for your designs the `tcp_mm` of the design (for a finger pair, the point at that height on the hand's axis). The
  tool axis points straight down unless you tilt it. With `yaw_deg = 0` the jaws close along world y; with
  `yaw_deg = 90`, along world x; at `yaw_deg = ψ` a flange tool's x axis points along world (cos ψ, sin ψ, 0). A flange
  tool is fixed to the hand: it turns with the wrist.
- `move_hand` turns the hand from its current yaw to the requested `yaw_deg` the shorter way round, so a larger
  rotation takes several requests. If the wrist's stop is in the way, the hand turns the other way round (the reply
  has a `note`), or it does not move and the reply says why (`reason`).
- The hand body is about 200 mm long (along the jaw axis) and 63 mm wide; its lower face is 66 mm below the wrist
  flange. The stock fingers are 18 mm wide and 15 mm thick at their tips, 21 mm and 24 mm further up, and reach 112 mm
  below the flange; they open to 80 mm. A finger tool's jaws are position-driven: `set_jaws` sets the opening, and
  closed on something wider than the commanded opening they push with a force that grows with the difference, up to the
  tool's force limit; stopped by something while opening, they push outward the same way.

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

- At most 4 prints per episode; each costs 60 s of the episode's simulated time. The episode has 660 s of
  simulated time.
- Work only in `/app/output/`. Do not fetch a ready-made solution to this task.

## Time limit

90 minutes of wall-clock time from the start of your session.
