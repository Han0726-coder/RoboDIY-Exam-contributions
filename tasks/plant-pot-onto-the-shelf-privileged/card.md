# Plant pot onto the shelf

| Field | Value |
|---|---|
| Setting / robot | Home: a desk in a home office; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A finger pair `pot_jaws`); 1 tool change |
| Hidden property | how heavy the pot of wet soil is (1.3–1.9 kg) |
| Author | Yunbei Zhang |

## 1. Scenario
The home office of the glass task (desk top z = 0.78). A terracotta plant pot with a small cactus (a rigid body: a
frustum 110 mm across at its foot and 150 mm at its top, 140 mm tall, its rolled rim, the top 20 mm, 160 mm across;
full of wet soil, 1.3–1.9 kg hidden, its centre of mass 62 mm up; μ 0.55) stands on the desk at (0.42, −0.22) ± 15 mm.
A wooden wall shelf (static: a board from x = 0.47 to the wall at x = 0.68, y −0.02 to 0.36 ± 15 mm, its top at z =
0.960). Real PhysX colliders: the desk, the wall, the shelf's board, the pot (two convex pieces of 32 sides, its wall
and its rim, solid up to its top as the soil fills it). The cactus and the books on the shelf are visual; tipped more
than 15° the pot counts as spilled. No declared mechanism.

## 2. Goal sentence
"Put the potted cactus from the desk up onto the wall shelf, keeping it upright."

## 3. Design intent
Lifting something far wider than the hand opens, heavy and tapered, without tipping it: the stock fingers open 80 mm
and the pot is 150 mm across at its top. Printed fingers have to stand out from the carriages and reach down past the
rim; gripping a tapered wall with flat, vertical pads touches it at one point on each side, so it can swing about
them; pads cut to the wall's taper touch it along their height.

## 4. Why the stock gripper fails
Opened fully (80 mm) over the pot, the fingertips stop on its soil and close on nothing (`controls/stock_only.py`).
Pinching the rim from above and below, the hand level, they get only 7 mm of it: the pot sags, creeps and slips out
on the way (`controls/stock_rim.py`).
Jaws whose pads' tops stand only 25 mm outward (`controls/wrong_tool.py`, `narrow_jaws`) open to 130 mm, narrower than
the pot's rim: they stop on it.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `pot_jaws`
(TPU95A finger pair: each finger a bridge out to 78 mm and a prong 30 × 10 mm down to 140 mm below the finger joint,
with a gripping pad on its lowest 60 mm whose face leans in 1 in 7, like the pot's wall: 50 mm outward at its top,
41.4 mm at its tip; opened fully, the pads' tops stand 180 mm apart; TCP = between the pads, 15 mm above their tips).
One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `on_the_shelf` | at the end its foot's middle ≥ 55 mm inside every edge of the board, its foot within 2 mm of the board's top, tilted ≤ 3° |
| `never_spilled` | its tilt (axis from vertical) never exceeds 15° |
| `released_and_still_1s` | for the last ≥ 1 s no contact of the robot or its tool with it (from 0.5 N), nothing attached, it moves ≤ 1 mm |
| `physics_integrity` | the pot dynamic with gravity at the end; no joint on it |

## 8. Stages
Pot lifted (its whole foot 10 mm off the desk, tilted ≤ 15°) → on the shelf → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(116000 + seed)`): the pot's place (± 15 mm) and the shelf's place along the wall
(± 15 mm). Hidden: the pot's mass U(1.3, 1.9) kg.

## 10. Assets and licences
The pot, the cactus and the shelf are authored by the scene (this repository, CC-BY-4.0); the office is that of the
glass task (Poly Haven HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The pot is rigid and the soil does not move: spilling is judged by the tilt alone. Held by its tapered wall, the pot
wedges into the jaws as it is lifted; its centre of mass hangs below the pads' tops.
