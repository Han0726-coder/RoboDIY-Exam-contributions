# Muffin tray from the oven

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a counter by the window; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 pan hook `pan_hook`, a flange tool); 1 tool change |
| Hidden property | how hard the baked-on grease holds the tray on the rack while it slides (6–14 N on top of its friction) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the egg and carafe tasks (counter top z = 0.80; the robot on a 12 mm riser). A toaster oven (static;
340 × 460 × 250 mm on 15 mm feet; its front at x = 0.70 ± 0.01, its middle at y = 0.02 ± 0.015): a cavity 380 mm wide
and 180 mm tall (35 to 215 mm above the counter) open toward the robot, a rack (a plate collider under visual wires)
with its top 85 mm above the counter, the door open, its top 2 mm below the rack's, reaching 250 mm out in front. A muffin
tray (a rigid body, 1.4 kg, friction 0.3; 200 × 280 mm, its sheet's top 32 mm above its underside; six cups, frusta
Ø66 → Ø50, with six muffins, all colliders; skirts 25 mm deep round the sheet; a handle slot 18 × 30 mm, its middle 20
mm behind the front edge) on the rack, its front edge 30–60 mm inside the opening. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the baked-on grease, a D6 joint world → tray that
keeps it square (transY and the three rotations locked; transZ free) with a capped linear drive along x (velocity
target 0, damping 1e4, force cap = the hidden stick U(6, 14) N): the tray slides only while pulled with more than the
cap (plus its friction, about 4 N). Once the tray's back edge is out of the oven the runtime hook lowers the joint's
break force and torque (listed in the audit as declared joint changes): the tray is free on the door.

## 2. Goal sentence
"Pull the hot muffin tray out of the toaster oven onto its open door, touching it only with a tool and without bending it."

## 3. Design intent
A reach through a low opening (the hand stays outside and above, so the tool turns the corner), a rule that keeps the
stock fingers off the part (it is hot), and a hidden hold felt as the pull builds up against a force limit: the pull
has to be gentle, stepwise and guarded.

## 4. Why the stock gripper fails
The tray must not touch the robot's own fingers or arm, and with the hand upright the fingertips cannot reach it: the cavity is 180
mm tall and the hand above the fingertips meets the oven's front before they get in. `controls/stock_only.py` (jaws
closed, fingertips at the sheet's height, into the oven toward the slot in guarded 5 mm moves; again 40 mm lower):
they stop on the oven's front (or the door). A hook with a 30 mm arm (`controls/wrong_tool.py`, `short_hook`) cannot
reach the slot without its shaft going into the oven: it stops on the oven's front.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `pan_hook` (rigid
PA12 flange tool: a 10 × 10 mm shaft down to z 150, an arm 10 × 10 mm along +y to y 103 (along y, so that it passes
the tool station's 250 mm side), at y 100 a prong 8 × 6 mm pointing down 22 mm; TCP (0, 100, 182) = the prong's tip).
One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `tray_on_door` | its back edge ≥ 5 mm in front of the oven, its front edge on the door, its underside within 3 mm of the door's top, tilt < 5° |
| `never_touched_by_the_robot` | no contact of the robot's links or the stock fingers with it (≥ 0.5 N), ever |
| `not_bent` | the push of the tool (and the robot) on it (`N`: the vector sum per pair, averaged over 1/30 s; pairs added; median over any 0.1 s) never above 25 N |
| `released_and_still_1s` | so for the last ≥ 1 s, no robot/tool contact (≥ 0.5 N), still (< 1 cm/s, < 0.1 rad/s) |
| `nothing_dropped` | no tray–counter or tray–floor contact ≥ 0.5 N |
| `physics_integrity` | the tray dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Tray moving (5 mm) → tray half out (its back edge within 100 mm of the oven's front) → tray out of the oven → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(70000 + seed)`): the oven's place (± 10 / 15 mm), how far inside it the tray sits
(30–60 mm); hidden: the grease's hold U(6, 14) N.

## 10. Assets and licences
The oven, the tray and the muffins are authored by the scene (this repository, CC-BY-4.0); the kitchen, the counter
and the station are those of the carafe task (NVIDIA HDRI and SimReady props from the image). The Franka Panda is the
robot of the platform.

## 11. Risks
The grease is a capped slide drive, not adhesion; the heat is a contact rule, not a temperature; the rack is a plate
collider; the muffins are convex hulls fixed to the tray.
