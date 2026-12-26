# Open the paint can

| Field | Value |
|---|---|
| Setting / robot | Garage (BEHAVIOR-1K `Ihlen_0_int`, room `garage_0` only) with the task's own workbench; Franka Panda, one arm, fixed base on a pedestal, facing +y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the bench, can, lid and newspaper are the task's own |
| DIY | ×1 (`pry`); 2 tool changes, with a change back to the stock fingers (more rounds if the lid still holds) |
| Hidden property | the press fit: the number (3–5), places and strength (15–25 N each) of the lid's snap spots |
| Author | Yunbei Zhang |

## 1. Scenario
The task's own workbench (1.40 × 0.70 m, top z = 0.90) centred at (3.20, 3.70) in the garage. On it: a rubber mat
(μ 1.0) with a steel paint can (Ø 64–72 mm, 85 mm tall) held in a bench clamp (the can is a fixture), and a newspaper
(420 × 300 mm, 60 g) east of it. The can's chime: the lid rests on an inner ledge (4.5 mm wide); the outer bead is 3 mm
lower, which leaves a 3 mm slot under the lid's outer edge, all round. The lid: a 3 mm steel disc 1 mm larger than the
can's radius, 35 g, with a 6 mm plug ring that goes down inside the ledge (0.3 mm play); painted, μ 0.2 with friction
combine `min`. The arm stands on a 0.24 × 0.24 m pedestal at (3.20, 3.02), base z = 0.86, turned to face +y; the tool
station is east of it at (3.82, 3.05). Declared mechanism: the press fit = 3–5 one-sided snap spots (breakable PhysX D6
joints between the world, where the clamped can is, and the lid, on the ledge 4 mm inside the can's radius) that resist
only pull-off (transZ upper limit 0; tilt and push-in are free, compression goes through the ledge contact) and break
above 15–25 N each.

## 2. Goal sentence
"Open the paint can and put the lid on the newspaper."

## 3. Design intent
A thin-blade lever matched to a slot that upright stock fingers do not enter, and a hidden layout of holds that shows itself only
by trying: one pry breaks the spots near it, the lid hinges about the far ones and they can keep holding; who pries goes
round the rim, tests with a lift and pries again where it still holds. Then a change back to the stock fingers to carry
the loose lid and set it down upright. Prying round the rim is not the only way: all spots together hold 45–125 N, but
they let go one after another, so a tool that grips under the rim on both sides can pull the lid off in one go. A solved run is therefore no proof that the layout was found by touch.

## 4. What the stock gripper can and cannot do (measured in the public scene)
A pinch of the 3 mm lid edge at the 70 N limit and a slow pull (25 and 40 mm): the lid does not move, the pads slide off
the painted edge (μ 0.2: about 28 N of friction against 45–125 N of press fit, 75 N in the public scene). Upright, the
fingertips (15 mm thick) do not enter the 3 mm slot. `controls/stock_only.py`: the pinch at four yaws, a friction peel of the edge
with the closed fingertips, then the lift-and-place, all with the hand upright. A sturdier pry (`controls/wrong_tool.py`: 4 mm blade) does not enter
the slot either: it stops on the lid's edge, and in the public scene the lid stays on the can.
**Limit: a printed tool is not strictly needed.** With the hand tilted, a corner of the closed fingertips fits under the
lid's edge and pries it loose: the public scene was solved that way without a print. In the weakest scenes (3 spots of
15 N, 45 N in all) the upright pinch alone pulls the lid off; at 63 N it does not, but there the lid came off in the
fingers after the 4 mm blade had pushed and rubbed on its edge.

## 5. Tool structure
Open set. T00 → `pry` (PA12 flange tool: a 12 mm square shaft, 150 mm long, and a 1.6 × 12 mm blade pointing along +x;
TCP at the blade's tip) → T00 (change back). Recovery: if the lid is still held after a round, `pry` again at four
points 45° (then 22.5°) further round, and T00 again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Off the can (not touching it; centre ≥ lid radius + can radius + 10 mm from its axis). On the newspaper (centre within
the paper's half-size minus the lid's radius in the paper's frame; touching only the paper; plug bottom within 8 mm of
the paper's top). Upright (< 10°). Newspaper in place (moved < 50 mm). Released and still for the last ≥ 1 s (no robot
or tool contact, < 1 cm/s). A touch counts from 0.3 N (the lid weighs 0.34 N). Never dropped (the lid never touches the floor). Physics integrity (the snap spots are the
declared joints under `PressFit`).

## 8. Stages
Lid loosened (its rim raised ≥ 1.5 mm above the can's top, or tilted > 2.5°) → lid off the can → lid on the newspaper →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(1100 + 11 · seed)`): the can's radius U(32, 36) mm, the newspaper's offset (±25 mm in x,
±20 mm in y). Hidden: the press fit: n ∈ {3, 4, 5} spots at angles a0 + k·360/n ± 18° (a0 uniform), one strength U(15, 25) N
for all of them.

## 10. Assets and licences
The house `Ihlen_0_int` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The workbench, mat, clamp, can, lid,
newspaper, pedestal and tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the
robot of the platform.

## 11. Risks
Prying too hard flings the freed lid off the can (hence one slow lift of 4.5 mm). The far rim point needs the wrist turned 160°
from the heading. The press fit's joints are anchored to the world (the can is static): a scene that moved the can would
break them.
