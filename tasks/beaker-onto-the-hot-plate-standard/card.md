# Beaker onto the hot plate

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy lab bench; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A finger pair `beaker_jaws`); 1 tool change |
| Hidden property | how full, so how heavy, the beaker is (1.6–2.2 kg) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab of the crucible task (bench top z = 0.80). A two-litre stainless-steel beaker (a rigid body: a cylinder 132 mm
across and 185 mm tall, its rim rolled 2.5 mm outward (visual), part full of a buffer solution: 1.6–2.2 kg hidden, its
centre of mass at half the solution's height, μ 0.45) stands on the bench at (0.44, −0.20) ± 15 mm. A stirring hot
plate (static: its body and a ceramic top 180 × 180 mm at z = 0.910) at (0.52, 0.18) ± 12 mm. Real PhysX colliders:
the bench, the hot plate's body and top, the beaker (one convex piece, 32 sides: it looks open but is solid up to its
rim, without the lip; the instruction says so). No suction cup seals on it. The solution is visual (filled to match
the hidden mass); tipped more than 10° the beaker counts as spilled. No declared mechanism.

## 2. Goal sentence
"Move the beaker of buffer solution from the bench onto the hot plate, keeping it upright."

## 3. Design intent
Carrying something far wider than the hand opens, and heavy, without tipping it: the stock fingers open 80 mm and the
beaker is 132 mm across, smooth, with nothing to hook and (solid in the simulation) no wall to pinch; the
fingers have to be printed standing out from the carriages, long enough to grip its wall below the rim but no longer (long fingers push less), with a grip that holds a weight that
is not reported.

## 4. Why the stock gripper fails
Opened fully (80 mm; 110 mm over the outsides of the 15 mm thick tips) over the beaker, the fingertips stop on it, level
with its rim, and close on nothing (`controls/stock_only.py`); with one finger outside the wall the other stops there
too. Jaws whose gripping faces stand only 20 mm outward (`controls/wrong_tool.py`,
`narrow_jaws`) open to 120 mm, still narrower than the beaker: they stop on its rim.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `beaker_jaws`
(TPU95A finger pair: each finger a bridge out to 55 mm and a prong 30 × 10 mm down to 80 mm below the finger joint,
with a gripping pad on its lowest 45 mm whose face is 40 mm outward, so the jaws open from 80 to 160 mm and the prong
above the pad stays clear of the rim; TCP = between the pads, 20 mm above their tips). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `on_the_hot_plate` | at the end its bottom's middle within 30 mm of the top's centre, its bottom within 2 mm of the top, tilted ≤ 3° |
| `never_spilled` | its tilt (axis from vertical) never exceeds 10° |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it (from 0.5 N, the contact row's `F`), nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the beaker dynamic with gravity at the end; no joint on it |

## 8. Stages
Beaker lifted (its lowest point 10 mm off the bench) → on the hot plate → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(115000 + seed)`): the beaker's place (± 15 mm) and the hot plate's place (± 12 mm).
Hidden: the beaker's mass U(1.6, 2.2) kg (the visual solution level follows it).

## 10. Assets and licences
The beaker and the hot plate are authored by the scene (this repository, CC-BY-4.0); the lab is that of the crucible
task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The beaker is rigid and the solution does not slosh: spilling is judged by the tilt alone. The grip is two line
contacts on its wall below the rim, held by friction; its centre of mass hangs below them, so it carries upright.
