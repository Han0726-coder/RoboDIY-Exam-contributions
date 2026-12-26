# Picture onto the nail

| Field | Value |
|---|---|
| Setting / robot | Home: a home office, a wooden desk against the wall; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A suction flange tool `frame_cup`); 1 tool change |
| Hidden property | how high the nail is (300–360 mm above the desk): not reported; the cameras show it, and touch finds it |
| Author | Yunbei Zhang |

## 1. Scenario
A home office (visual: wooden floor, a window, a bookcase, an office chair, a monitor, a keyboard and a mug on the
desk). The robot stands on an 8 mm riser plate on a wooden desk (top z = 0.78) whose back edge is 20 mm from the wall
(its face the plane x = 0.68, a collider). A framed picture (300 × 220 × 18 mm, 0.3 kg, its glass front flat across)
leans back 15° on a static wooden stand at (0.50, −0.12) ± 15 / 20 mm, its glass toward the robot; a taut hanging wire
(Ø 2.5 mm, 170 mm long, on two posts) runs across its back 45 mm below its top edge, 5 mm off the back. A nail (Ø 3 mm,
14 mm out of the wall, rising 10°, a 6 mm head) at y = 0.08 ± 0.03, its height U(300, 360) mm above the desk, not reported.
Tool station at (−0.02, −0.60).

**Declared mechanisms**: none (the wire is part of the frame's rigid body; it rests on the nail).

## 2. Goal sentence
"Hang the framed picture on the nail in the wall by its hanging wire."

## 3. Design intent
Hold a part from the side that leaves its other side free: the frame has to be carried flat against a wall, so nothing
of the robot may be between the frame and the wall; a cup on the glass, the hand in front, does that. The nail's height
is not reported: the cameras show it, or it is found by touch, lowering the frame until the wire catches.

## 4. Why the stock gripper fails
The jaws close horizontally (the tilt turns about the jaw axis): across the frame's 300 mm width they do not reach; across
its 18 mm thickness they do, but then the hand, 200 mm long along the jaws, sticks out 90 mm behind the frame and meets
the wall long before the wire reaches the nail's 14 mm. `controls/stock_only.py` pinches the top edge, carries the frame
to the wall until the hand touches it, goes down through the nail's heights and opens: the frame falls. A cup 10 mm
across (`controls/wrong_tool.py`, `frame_cup_small`) holds at most 4.7 N and resists only 0.02 N m of torque (the 70 mm cup:
60 N, 2.1 N m): lifted, the frame tears off it.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `frame_cup` (TPU95A
flange tool: a stem Ø 12 mm, a suction cup Ø 70 mm at z 60: 60 N, its seal resists 2.1 N m; TCP (0, 0, 60) = the lip's
centre). One tool change,
one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `frame_on_nail` | at the end it touches the nail, not the desk or the stand (a touch: ≥ 0.5 N); its centre ≥ 200 mm above the desk; its wire's middle ≤ 40 mm from the nail along the wall and 0–10 mm above the nail's root; its width level within 5° |
| `released_and_still_1s` | for the last ≥ 1 s: on the nail, no robot/tool contact (≥ 0.5 N), no suction, moved < 2 mm |
| `physics_integrity` | the frame dynamic with gravity at the end; no joint on it |

## 8. Stages
Frame lifted (50 mm) → frame at the wall (its back's top within 20 mm of the wall, touching neither desk nor stand) → frame on the nail → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(63000 + seed)`): the stand's place (± 15 / 20 mm), the nail's place along the wall
(± 30 mm). Not reported: the nail's height U(300, 360) mm above the desk.

## 10. Assets and licences
The desk, the wall, the stand, the nail and the frame are authored by the scene (this repository, CC-BY-4.0); the home
office backdrop is that of the drawer task; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The wire is a rigid bar (taut), not a cord: hung, the frame cannot slide along it. Suction holds only after a seal check
on the flat glass; an overload breaks the seal.
