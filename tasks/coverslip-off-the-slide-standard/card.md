# Lift the coverslip off the slide

| Field | Value |
|---|---|
| Setting / robot | Lab: a molecular-biology lab bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU suction cup `cup`); 1 tool change |
| Hidden property | how hard the water film holds the coverslip on the slide (lift-off force 0.4–1.2 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A molecular-biology lab (visual: vinyl floor, blue walls, cabinets, a reagent shelf, a centrifuge, a pipette stand).
The robot stands on a 12 mm riser plate on an epoxy bench (top z = 0.80; x −0.34…0.80, y −0.48…0.78). A black slide
holder (110 × 50 × 7 mm) lies at (0.46, 0.08) ± 20 / 30 mm, turned ± 15°; a glass microscope slide (75 × 25 × 1 mm,
frosted at one end) is clamped on it by two spring clips over its ends (static). The slide and the tissue give a little
under a push (compliant contacts, 1000 and 1500 N/m, 15 and 5 N s/m per contact point: 0.25 and 0.17 mm per newton under
the coverslip; colliders 8 mm deep), so that a landing with a 1 N guard at the arm's slowest speed stays below 4 N. On the
slide, ± 18 mm from its centre and turned ± 8°, lies a square glass coverslip (22 × 22 × 0.5 mm, a stained sample under
it; mass raised to 2 g and
inertia to 2e-7 kg m² for solver stability; wet, μ 0.05), stuck by a thin film of water. A sheet of blue lens tissue
(110 × 110 mm) lies on the bench at (0.40, −0.22) ± 20 / 30 mm. Tool station at (−0.02, −0.60), beyond the bench's −y
end.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the water film is a breakable D6 joint (world →
coverslip at its start pose; transZ at most 0, no lower limit, the other axes free): it resists only lifting off (the coverslip
can slide and turn on the slide); PhysX breaks it when the lift exceeds the hidden force.

## 2. Goal sentence
"Lift the coverslip off the microscope slide without breaking it, and lay it flat on the lens tissue."

## 3. Design intent
A part too thin to grip: the tool must hold a 0.5 mm glass square by its face (suction), press on it gently (the glass
takes at most 4 N) and carry an unknown lift-off force; the cup must be small enough to seal on the 22 mm square.

## 4. Why the stock gripper fails
The coverslip is 0.5 mm thick and lies flat on the slide: the stock fingers can only squeeze its edges with their tips
just above the slide. Jaws closed all the way push with up to 70 N each, far over the 4 N the glass takes
(`controls/stock_only.py`). A gentle grip slips off: the wet glass has μ 0.05, so 4 N lift 0.2 N, and the film holds with
at least 0.4 N (`controls/stock_gentle.py`).
A suction cup 28 mm across (`controls/wrong_tool.py`, `cup_wide`) is wider than the coverslip: its lip lies partly on
the slide and the seal check fails.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cup` (TPU95A
flange tool: a 10 mm stem and a cup whose lip is 12 mm across; vacuum holding force 60 kPa × lip area ≈ 6.8 N; TCP =
the lip's centre). One tool change, one print. Wrong designs: a lip wider than ~20 mm (no seal), any pinch (too much
force on 0.5 mm edges, or it slips off).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `lifted_off` | the water film let go (the coverslip rose 0.5 mm off the slide) at some time |
| `on_tissue` | its centre inside the tissue's footprint, tilted < 10° (either face up), its underside within 2 mm of the tissue's top |
| `not_broken` | the push on the glass never above 4 N: the larger of the push of the robot and its tool on it and the push of everything else on it (`N`, averaged over 1/30 s; median over any 0.1 s window, 3 rows of the log); between the jaws of a finger tool the forces of both jaws added up (`F`, same median) |
| `released` | no robot/tool contact with it (from 0.02 N, its own weight), no vacuum hold, in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no coverslip–floor contact from 0.02 N |
| `physics_integrity` | the coverslip dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Coverslip lifted off (3 mm above the slide) → coverslip on the tissue → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(26000 + seed)`): the slide holder's place (± 20 / 30 mm) and yaw (± 15°), the
coverslip's place along the slide (± 18 mm) and turn (± 8°), the tissue's place (± 20 / 30 mm). Hidden: the lift-off
force U(0.4, 1.2) N.

## 10. Assets and licences
The lab bench, the slide holder, the slide, the coverslip and the tissue are authored by the scene (this repository,
CC-BY-4.0); the lab backdrop is that of the lab tasks (SimReady stool and bin from the image); Poly Haven indoor HDRI
(CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The water film is a breakable joint (PhysX measures its constraint force each step); the coverslip's mass and inertia
are raised; its breaking is judged from the contact force, not simulated.
