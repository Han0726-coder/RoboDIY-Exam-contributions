# Hold the bolt and tighten the nut

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `spanner`, right arm); 1 tool change |
| Hidden property | which way the nut tightens (thread hand) and how hard it turns (0.06–0.12 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (the bay and the fitter's bench of the two-arm bushing task; bench top z = 0.80). Two
arms on riser plates at y = −0.32 (right) and +0.32 (left), both facing +x, each with its own tool station. A steel
bracket (static) stands at (0.50, 0.0) ± 15 / 20 mm: a plate 60 × 100 × 12 mm on two 12 mm legs at its y ends, its
underside 85 mm above the bench, the space under it open along x; on the plate a boss 60 × 60 × 40 mm with a
counterbore 24 mm across and 40 mm deep down to the plate's top (the boss's colliders: walls round a square hole and a
24-sector bore ring, as in the counterbore nut task). An M8 socket-head cap screw: its round knurled head (13 mm
across, 8 mm tall, mu 0.8) hangs under the plate below a static spacer 8.4 mm across and 30 mm long (its centre 51 mm
above the bench); the shank (visual) comes up through the plate into the counterbore, where a 13 mm hex nut (6.5 mm)
sits on a washer, 540° from its seat.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the bolt and the nut are the links of a fixed-base
articulation (`/Mech/BoltArt`): the bolt on a revolute joint about its axis with a friction torque of 0.01 N m (a
saturated velocity-0 drive, in full from 0.5°/s), its collisions with the plate and the spacer filtered out; the nut on
a revolute joint on the bolt with the hidden thread friction (0.06–0.12 N m, the same kind of drive, in full from
3–6°/s; it fades when the turning stops) and limits that let it turn from its start only the tightening way, 540° to its seat (which
way is hidden; the other way it is blocked after 0.5°). The nut does not move down the thread (not modelled).

## 2. Goal sentence
"Hold the bolt's head under the bracket and tighten the nut in the counterbore until it seats."

## 3. Design intent
Two hands for one fastener: the bolt turns freely, so whatever turns the nut must be resisted at the head, under the
plate, by the other arm; the nut sits where no finger reaches, so the turning arm needs a long spanner; and which way it
tightens is found by a test turn, which only tells anything while the head is held.

## 4. Why the stock gripper fails
The right arm's closed fingertips (18 × 30 mm) do not enter the 24 mm counterbore; they stop on the boss's top, 32 mm
above the nut (`controls/stock_only.py`). One finger alone (18 × 15 mm at its tip, 19 × 18 mm 12 mm above it) would jam
less than 12 mm down. A spanner with its prongs 12.4 mm apart (`controls/wrong_tool.py`, `spanner_narrow`) does not go
over the 13 mm nut. The reference spanner on one arm alone (`controls/one_arm.py`) takes the nut and the bolt round
together: the nut creeps on the bolt by 0.5° per second of turning at most, so its seat is out of reach in 900 s.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode for both arms (60 s each).
Reference: right arm T00 → `spanner` (PA12 flange tool: a shaft 20 mm across, 100 mm long overall, and at its foot two
flat prongs 7 × 3 mm, 22 mm long, 13.6 mm apart: an open-end spanner, 0.3 mm of play on each flat; TCP = the middle of
the prongs' tips; the 100 mm length keeps the right hand well above the left arm's wrist during the strokes). A hex
socket was tried first: the printer's collision hulls (CoACD, threshold 0.01 of a 100 mm part) narrowed its hex hole to
0.08 mm of clearance and it stopped on the nut's top; the prongs are boxes, so their hulls are exact. The left arm keeps
its stock fingers. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `nut_seated` | at the end the nut has turned 540° the tightening way on the bolt, within 3° |
| `released` | no contact of either arm or its tool with the nut (from 0.08 N, its weight) or the bolt (from 0.5 N) in the last row, nothing attached |
| `hold_1s_final` | seated and released for the last ≥ 1 s |
| `physics_integrity` | the nut and the bolt dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Nut turning (90° the tightening way) → nut seated → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(42000 + seed)`): the bracket's place (± 15 / 20 mm), the nut's and the head's rest
angles U(0, 60)°. Hidden: the thread hand (tightening counter-clockwise or clockwise, 50/50) and the thread friction
U(0.06, 0.12) N m.

## 10. Assets and licences
The bracket, the bolt and the nut are authored by the scene (this repository, CC-BY-4.0); the bay and the bench are
those of the two-arm bushing task (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI (CC0).
The Franka Panda arms are the robots of the platform (robodiy_sim.bimanual for the second arm).

## 11. Risks
The thread is declared (two revolute joints with friction drives and one-way limits; the nut's travel down the thread
is not modelled). The two arms work within 50 mm of each other; the long spanner keeps the right hand above the left
arm's wrist.
