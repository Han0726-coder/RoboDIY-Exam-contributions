# Screw from behind the card

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD service bench in a warehouse bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `screw_tweezers`); 1 tool change |
| Hidden property | none |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and warehouse bay of the CPU task (worktop z = 0.78). An open PC lies on its side (static): its board's
top at z = 0.800, the graphics card's cooler (40 × 240 × 110 mm) and the drive cage (60 × 200 × 110 mm) standing on
it with an 18 mm gap between them, its middle at (0.52, 0.06) ± 12/15 mm, their tops at z = 0.910. At the bottom of
the gap, on the board, a loose M5 screw (a rigid body: head 8.5 × 3.5 mm, shank 5 × 12 mm, 3 g, μ 0.35) on its side, its
shank along y within 15°, its middle within about 3 mm of the gap's middle line, ± 40 mm along it. A parts tray (static, 80 × 60 × 18 mm) at
(0.44, −0.22) ± 10/12 mm. Real PhysX colliders: the bench; the PC's tray, the cooler, the cage and two end walls; the
screw's head and shank; the parts tray's floor and walls. No declared joints.

## 2. Goal sentence
"A screw fell into the gap between the graphics card and the drive cage. Get it out into the parts tray."

## 3. Design intent
Retrieving a small dropped part from a narrow, deep gap inside a machine: the hand does not go in, two fingertips do
not fit round the screw in the gap and they reach far short, so long thin tweezers have to go down the gap, turned to
the screw's axis, pinch its shank, lift it out and drop it in the tray.

## 4. Why the stock gripper fails
The gap is 18 mm wide: two fingertips (18 mm wide, 15 mm thick each) round the 5 mm shank do not fit, and they reach 46 mm below the hand:
lowered over the gap they stop on the cooler and the cage and close on nothing (`controls/stock_only.py`). Tweezers 70
mm shorter (`controls/wrong_tool.py`, `short_tweezers`) put the hand on the tops of the cooler and the cage before
their blades reach the screw.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `screw_tweezers`
(PA12 finger pair: two blades 5 × 2 mm reaching 150 mm below the finger joints; opened to 9 mm they go down the gap
either side of the shank; TCP = between the blades, 3 mm above their tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `screw_in_the_tray` | at the end its middle inside the tray's walls, on its floor |
| `never_dropped` | it never touches the bench (a touch: > 0.02 N; the screw weighs 0.03 N; over the tray, whose floor is 2 mm thick, no push of the bench counts) |
| `released_and_still_1s` | for the last ≥ 1 s no touch (> 0.02 N) of the robot or its tool on it, nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the screw dynamic with gravity at the end; no joint on it |

## 8. Stages
Screw out of the gap (its lowest point above the tops of the cooler and the cage, or already in the tray) → in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(112000 + seed)`): the PC's place (± 12 mm, ± 15 mm), the screw's place in the gap (± 1
mm across, ± 40 mm along) and its turn (± 10°), the tray's place (± 10 mm, ± 12 mm). Nothing is hidden. The screw is set
down level and settles before the episode starts: it then lies about 1.5 mm further to −x and turned about 4° clockwise, seen from above.

## 10. Assets and licences
The PC, the screw and the tray are authored by the scene (this repository, CC-BY-4.0); the bench and the bay are those
of the CPU task (SimReady props, Poly Haven textures and HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The screw has no thread in its collider (a smooth shank). It lies on its head's rim and its shank's tip, the shank 9° off
level.
