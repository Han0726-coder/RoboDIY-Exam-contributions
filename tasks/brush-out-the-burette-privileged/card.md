# Brush out the burette

| Field | Value |
|---|---|
| Setting / robot | Lab: a biology lab bench set for a titration; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `bore_brush`); 1 tool change |
| Hidden property | how wide the bore is (12–14 mm) and where the residue band lies (15–80 mm below the rim) |
| Author | Yunbei Zhang |

## 1. Scenario
A biology lab set for a titration (the bench and room of the lab tasks; bench top z = 0.80; the robot on a riser
plate). A lab stand (a base plate, a 12 mm rod 600 mm tall, a clamp with cork-lined jaws) holds a burette upright at
(0.46, 0.05) ± 20 / 30 mm, the stand turned ± 20° (its rod 100 mm behind the burette), over a conical titration flask on
the stand's base plate. The burette: a thick-walled, graduated glass column, outer Ø 18 mm, 230 mm long, its bottom
150 mm and its rim 380 mm above the bench; below the column a glass neck, a closed PTFE stopcock (its blue key across
the flow) and the tip, which dips into the flask's neck; 110 g. Its bore is a 24-sided prism (the wall's 24 convex
sectors, inner faces tangent to the bore's radius), closed 4 mm above the column's bottom (the stopcock). A band of
brown residue (visual: a permanganate film) lines the bore between two depths that are not reported; it
shows through the glass in the side camera. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the clamp's grip, a D6 joint world → burette with
every axis locked (`/Mech/ClampGrip`) at the clamp's height, 120 mm above the column's bottom; the burette is a rigid
body held by it (its collisions with the jaws are filtered). The residue is not simulated as matter: the scene records
which of its cells a touch has reached. The flask is visual only.

## 2. Goal sentence
"Brush the dried residue off the inside of the burette, all the way round."

## 3. Design intent
Reach into a bore narrower than a fingertip, find its width (by touch, or roughly by eye), and cover a whole surface
(every direction, every depth of the band) with a light, controlled touch on glass; a tool too fat does not fit.

## 4. Why the stock gripper fails
The fingertips (15 × 18 mm) do not fit a 12–14 mm bore: closed, open with one finger over the mouth, or tilted with
their corner in, they stop on the rim, 15 mm or more above any residue; touching the column from outside brushes nothing
(`controls/stock_only.py`). A fuller brush (`controls/wrong_tool.py`, `bore_brush_wide`: a 15 mm disc) is wider than any
bore and stops on the rim.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `bore_brush` (PA12
flange tool: the mount pad, a 12 mm square shank, a cone, a Ø 5 mm rod 131 mm long and a Ø 9 mm disc 4 mm tall at its
end; TCP (0, 0, 202) = the disc's centre). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `brushed` | at the end, ≥ 90 % of the residue's cells (12 sectors × rows of about 5 mm of the band) brushed |
| `gentle` | the push of the robot and its tool on the burette (vector sum, averaged over 1/30 s) never above 80 N, as the median over any 0.1 s |
| `physics_integrity` | the burette dynamic with gravity at the end; every joint on it declared (the clamp's grip) |

A cell is brushed when the robot or its tool touches the burette's inner wall with more than 0.2 N while the TCP is within
the bore, off the axis in that sector's direction (sector k: 30k° to 30(k + 1)° from world +x), the touch is on that side
too (within 45° of the TCP's direction), and the touch's lowest point lies in that row (a tall brush: the row at its lower
end). A touch from outside does not count, nor does a TCP declared beside the tool book sectors that the tool does not
touch (`controls/one_strip.py`).

## 8. Stages
Into the bore (a touch of the inner wall with the TCP within the bore, 5 mm below the rim) → half the residue brushed → all brushed (90 %) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(48000 + seed)`): the burette's place (± 20 / 30 mm) and the stand's turn (± 20°).
Hidden: the bore's radius U(6.0, 7.0) mm; the residue band's top U(15, 30) mm below the rim and its height U(35, 50) mm.

## 10. Assets and licences
The stand, the clamp, the burette, its stopcock, the flask and the residue are authored by the scene (this repository,
CC-BY-4.0); the lab and the bench are those of the lab tasks; Poly Haven HDRI (CC0). The Franka Panda is the robot of
the platform.

## 11. Risks
Brushing is judged from contacts (a touch above 0.2 N in a cell), not from simulated dirt. The arm moves at 10 mm/s at
least and the burette is held rigidly: a guarded touch overshoots by up to a step and pushes the glass with tens of
newtons for an instant (dev: up to 51 N, all contact forces of the worst physics step added up; the push that is judged
is less), hence the 80 N limit; ramming it gives hundreds.
