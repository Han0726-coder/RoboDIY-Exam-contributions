# Open the pickle jar

| Field | Value |
|---|---|
| Setting / robot | Kitchen (BEHAVIOR-1K `Pomaria_1_int`, room `kitchen_0` only); Franka Panda, one arm, fixed base on a pedestal, facing +x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the jar, its closure ring, the lid and the holder are the task's own |
| DIY | ×1 (`jar_teeth`); 1 tool change |
| Hidden property | the thread's friction torque (4.6–5.4 N·m), the unlock angle (92–100°), the lid's surface (greasy μ 0.3 on ~7 seeds in 10, else clean μ 1.0), the jar's mass (1.2–1.4 kg) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen peninsula (top z 0.920) next to the gas cooktop. A holder (the task's own, fixed): a rubber-lined square nest
113.5 mm wide, its rim 55 mm above the counter (μ 0.9), on the counter at the jar's place. The jar (the task's own, glass, μ 0.6): a rounded
square 112 × 112 mm (corner radius 20 mm), 150 mm body, a shoulder to a neck of radius 46 mm, mouth at 190 mm; two neck lugs (arcs
0°–L and 180°–180+L, L = 100–108°; μ 0.05). The closure ring ("carrier", 30 g): a disc on the mouth with a support ring,
a centering boss and two pins; it turns on a revolute joint jar → carrier about the jar's axis (0–125°, counter-clockwise
opens) against a friction torque (a velocity drive, target 0, capped at the scene's torque). The lid (the task's own,
90 g): a plate, a 30 mm skirt of 32 segments (r 52.5–54 mm), 24 knurl ribs (2.5 × 1.5 mm, 1–27 mm high), two inward lugs
(arcs 8°–48° and 188°–228°) under the neck lugs, four ribs flanking the carrier's pins and a socket round its boss; its μ
per scene. The arm stands on a 0.24 × 0.24 m pedestal at (−3.05, −2.05), base z = 0.86, facing +x; the tool station is
north of it at (−3.12, −1.36).

## 2. Goal sentence
"Open the jar of pickles and leave the lid on the counter."

## 3. Design intent
A torque task with hidden resistance: the lid is too wide for the stock fingers, so a tool has to reach round it to turn
it, lift it off and set it down; the visible knurl ribs give the grip (the reference keys teeth in between them). The
required turn is learned by turning, re-centring each step on the lid's observed axis, and regrasping.

## 4. Why the stock gripper fails (measured on platform 0.5.0)
The fingers open to 80 mm, the lid is 111 mm over its ribs: they cannot straddle it, so they cannot lift it off and set it
down. They can unscrew it: closed and pressed on the lid's top near its rim, they drag it round past the unlock angle in
two or three sweeps, also when it is greasy (`controls/stock_only.py`: 5 of 5 seeds). A fingertip under its edge then
pries it off the jar, and it tumbles onto the counter; it came to lie the right way up on 2 of the 5 seeds, by luck. That
is why a lid that tips over out of the robot's grip counts as dropped. That no other way with the stock fingers works is
not shown. C-jaws sized for a smaller lid (`controls/wrong_tool.py`, `narrow_jaws`: pads at most 104 mm apart) do not fit
round the 111 mm lid. (In this simulation, flat C-jaw pads also turn the lid: they bear on the ribs' flanks, so the ribs
give any wide jaw a form lock; the teeth only make it surer.)

## 5. Tool structure
Open set. T00 → `jar_teeth` (PA12 finger pair: a C-jaw per finger reaching round the lid, its pad 44 × 30 mm carrying 5
teeth standing 2.5 mm proud at half the 14.5 mm rib pitch; TCP between the pads at the middle of the teeth). Recovery: regrasp cycles
until the lid has turned ≥ 100° (up to 6).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Unscrewed (lid turned relative to the jar ≥ unlock − 3° when its lugs left the neck's; ring ≥ 75° at the end), lid off the
jar (not touching it, rim ≥ 50 mm from the body), lid on the counter (upright < 10°, bottom within 6 mm, touching only the
countertop), jar in place (< 10°, < 30 mm), released and still for the last ≥ 1 s, never dropped (never on the
floor, never tilted > 60° out of the robot's grip), physics integrity (the thread joint is declared under `JarJoints`). A
touch counts from 0.5 N.

## 8. Stages
Lid turning (the ring ≥ 30°) → unlocked → lid off the jar → lid on the counter → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(400 + 9 · seed)`). Hidden: the friction torque U(4.6, 5.4) N·m, the neck lugs' arc end
U(100, 108)° (unlock = that − 8°), the jar's mass U(1.2, 1.4) kg, the lid's μ (0.3 with probability 0.7, else 1.0). Varies:
the jar's place (±30 mm).

## 10. Assets and licences
The house `Pomaria_1_int` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The jar, the closure ring, the lid, the
holder, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is
the robot of the platform.

## 11. Risks
The thread is a revolute joint with a friction drive on a hidden ring, not a helical thread (the lid does not rise while
turning); release comes from the lug arcs. The friction is a velocity drive capped at the
torque on a maximal-coordinate joint (equal static and dynamic friction).
