# Extract the circuit board

You operate two simulated Franka Panda arms in a live episode. You drive them request by request. A printer at each arm's station can make and mount your tools. Everything happens in the scene that is graded. There are no resets.

## The task

Support the three green pads as you lift the board out of its sockets, carry it by the reinforced edges into the blue nest and withdraw the tools.

A dark teal circuit board sits in a raised metal frame. Four gold plugs on its underside engage opposing spring contacts. The contacts resist extraction and relax as the tapered ends pass. The frame is open underneath from either end, with windows through the deck. A fixed silver crosspiece spans the lower part of each window beneath a green pad. The crosspieces stay with the frame when the board lifts. Red devices of different heights hang below the board. Keep them clear. The small white dot marks a corner. The two yellow ridges reinforce the middle sections of the long edges. The textured surfaces do not seal a vacuum cup.

There are three separate green bearing pads underneath. Black patches on the top identify them. The two outer patches mark the corresponding outer pads. The middle patch is set slightly inward from its pad to leave the yellow ridge visible. That pad is on the same side of the board as the middle patch and lies directly over the middle crosspiece. Match the number of white stripes to the green gauges on the small silver shelf beside the frame. Each gauge has the same footprint as its matching pad. Its height above the shelf is the depth of the pad below the board. The blue nest across the bench has four raised seats for the plain ends of the board and a recess for the devices.

The positions of the frame and nest, the layout of the pads, crosspieces and devices, the assignment of pad heights and the stiffnesses of the socket springs vary. The stiffnesses are hidden. Use the overhead, underside, contacts, side, nest, overview and wrist views to inspect the scene. The right arm starts active. Switch with `use_arm`. The other arm holds its last targets. The arms can collide. World +z points up, the left base is on the +y side, positions use metres and quaternions use w, x, y, z order. Dimensions identified by an mm suffix use millimetres.

### Handling requirements

- **Throughout the episode**, avoid any impact or pressure on the red devices and gold plugs. Only the plugs' contacts with their own socket hardware are exempt. Any positive measured normal impulse counts. The total normal load from robot or tool contact on the rest of the board outside the reinforced areas must average at most **0.6 N** over any three consecutive record frames (0.1 s). This is a load limit, measured without assuming a contact area.
- **Lift evenly.** The bottom faces of the green pads and the yellow edges including the sidewall directly below each ridge are reinforced. During a balanced physics step the three bottom faces together take at least **65% of the board's weight** from the robots, with each taking at least **10%** of the total. The impulses must point within the normal cone (absolute normal component at least 90% of magnitude) and land within 0.6 mm of the bottom plane inside the pad footprint.
- The lift is measured by the lowest plug tip corner's rise from the seated level. From **2 mm** until all plugs clear, keep tilt from upright at most **3°**. The lift is checked separately over **2–7, 7–13, 13–20 and 20–26 mm**. At least **70%** of new upward progress in each interval must have balanced support. Each pad must take at least **10%** of the total progress-weighted pad load there. Each frame contributes its new distance and the fraction of its eight physics steps that were balanced. Pausing cannot add distance. After an unsuccessful lift you can reseat and retry. A fresh lift starts with socket contact, rise at most 1 mm, tilt at most 3°, the centre within 2.5 mm on each horizontal axis and each plug root less than 2.5 mm from its original position on each axis. Damage and overloads persist.
- **Transfer at the reinforced edges.** After the plugs clear, carry the board toward the nest. Over the middle **20% to 80%** of centre travel along the bench's y axis, at least **70%** of new forward distance must have loaded edge contact and less than **35%** of the board's weight on the green pads. A positive contact at either reinforced edge counts when at least 65% of the normal impulse magnitude is horizontal. Returning to the first fifth lets you try the transfer again.
- **Store and release.** Either end may lead. For the final **1 s**, the entire upright board footprint must fit inside the nest with 0.3 mm wall allowance. The underside must cover the four seat centres and be within 1.5 mm of each. At least one positive board-to-seat contact is required during that second. Keep all moving parts free of both arms and tools, without attachments, at speeds no greater than 5 mm/s and angular speeds no greater than 0.08 rad/s. For each interval overlapping the final second, divide the displacement of each moving body’s origin and its shortest rotation angle by the time between consecutive recorded poses. Clear both openings below the frame and the space directly below its deck. Light curtains there sample for obstructions at 2 mm spacing.

The record must be intact, with no sampling gap above 0.04 s. All moving parts must remain dynamic under gravity. Only the eight declared spring slides constrain them.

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
