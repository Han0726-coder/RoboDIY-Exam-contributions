# Align four eyes and insert the pin

You operate two simulated Franka Panda arms in a live episode. You drive them yourself, request by request.
Each station can print and mount tools of your own design. There are no resets.

## The task

Line up the four colored eyes and pass the pin through them and both fixed guides.

A silver pin with an amber head lies along world +x in a separate storage channel on the right arm's side.
The channel is open above. Its walls rise above the head at both sides and both ends. Two wider bays
interrupt the support beneath the pin. An empty feed shelf in front of the two green guide rings has
matching gaps. The storage and end_view cameras show the channel.
Between the guides are four colored slides inside a housing. Each runs vertically in its
own bay and has a through hole called an eye. Two eyes start low and return downward under
gravity. The other two start high and return upward under spring preload. A rigid link runs
from each eye toward +y and ends in a colored tab. The low eyes have tabs below their holes
and the high eyes have tabs above. On the +y wall, each opening is offset toward -x from
the tab inside. The port_1 through port_4 cameras look into the openings in order of increasing
x. The fronts camera looks through barred inspection slots on the opposite wall at the four eyes.
The pin can move freely. None of the parts seal under vacuum.

Both arms face +x. The left arm is on the +y side. Use `use_arm left` or `use_arm right` to choose the
active arm. The other holds its last drive targets. The arms can collide. World +z is up. API positions are in meters. The yaw and tilt
arguments to move_hand use degrees. Joint angles use radians. The fixture position, spacing, guide height, initial eye heights, tab offsets, shaft
radius and length, storage position, support height and gap spacing vary. The individual slide masses vary and are hidden.

- Bring all four eye centers to within 2.5 mm of the height of the fixed guide centers.
  Maintain that alignment from the sample immediately before the center of the pin tip reaches the
  upstream face of the first moving eye until the pin is fully through, including both endpoints.
  The record samples at 30 Hz. If alignment is lost during insertion, back the tip up before that first
  face and try again.
- Fully through means the pin points in +x, its tip center protrudes at least 5 mm past the outer
  face of the far guide, and the shaft starts at or before the outer face of the near guide with
  0.5 mm allowance. At both faces of all six bores the shaft centerline must clear each inner flat
  by the shaft radius, with 0.5 mm allowance. If the tip retreats behind the far face of the last
  moving eye, restart the insertion from before the first eye.
- Once fully through, the eyes may settle on the shaft. Leave the pin fully through and release
  all five moving parts for the entire final second. During that second no attachment may remain,
  and neither robot nor any tool may contact a moving part above 0.005 N. Each moving part's speed
  must stay at or below 5 mm/s and its angular speed at or below 0.08 rad/s.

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
