# Bicycle hub: lock ring, worn sprockets and spacer

| Field | Value |
|---|---|
| Setting / robot | Home: a workbench in a hobby room; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (cap claw, lock ring wrench, bore gripper, spacer claw, press tube); 11 tool changes; `max_prints = 5` |
| Hidden property | the cap's pull-off (28–40 N) and push-on force (10–18 N); the lock ring's friction torque (0.8–1.4 N·m); how hard each worn sprocket sits (24–34 N) and each new one goes on (25–35 N); the grease under the spacer (3.5–5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A hobby room (visual: board floor, painted walls, a pegboard with tools, shelves, a bicycle without its rear wheel). The robot stands on a
12 mm riser plate on a wooden workbench (top z = 0.80). A red clamp holds a rear hub upright. Heights above the shoulder on which the
second sprocket lies, 60 mm above the bench:
- the hub (static): three larger sprockets that stay (Ø 61, 70 and 80 mm, the top one 1.5 mm below the shoulder); the splined body Ø 27 mm to
  7.1 mm, with a groove 9 mm wide and, 90° either side of it, two grooves 6.5 mm wide, their bottoms 9.4 mm from the axis; the axle Ø 10 mm to 41 mm;
- the second sprocket, 0–3 mm: Ø 52 mm, 16 teeth, bore Ø 27.8 mm with one wide tooth (8 mm), four windows between r 15.4 and 23.3 mm; 0.14 kg;
- the spacer, 3–4.5 mm: Ø 36 / 28.4 mm, 20 g;
- the smallest sprocket, 4.5–7.5 mm: Ø 42 mm, 13 teeth, the same bore, no windows; 0.10 kg;
- the lock ring, 7.5–11 mm: Ø 31 mm, 18 mm across between six notches 5 mm wide and 2.5 mm deep; 50 g;
- the axle cap, 36–46 mm: Ø 20 mm, a slot 2.5 mm high at its 12.4 mm neck; the head's underside is flat to Ø 16 mm and bevelled 45° from there; 50 g.
The worn sprockets' bores are rusty (μ 0.60); the new ones' oiled (μ 0.12); all teeth, the cap and the spacer μ 0.12, the ring μ 0.20 (combine "min").
Beside the hub: a green tray with the new sprockets on two stubs, a grey mat (150 × 230 mm) with a wooden post for the spacer (Ø 30.4 mm, 12 mm
high, a peg on it), a blue scrap bin (130 × 110 mm inside, 36 mm high). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Lock ring (`LockRing`): a floating articulation: a thread link without colliders (30 g) and the ring on a revolute joint with a Coulomb friction
  torque (hidden) and a stop at the seat. A fixed joint world → thread link (`RingThread_*`) is the engaged thread: disabled when the ring has
  been loosened 540°; made again when the ring, lifted off in between, lies within 0.33 mm of its height (0.25 mm while it still comes
  down), 1.2 mm of the axis and 1.5° of flat, either face up; turned back 20° or more from there, past 540°, it is off again. The ring does not climb as it turns.
- Tight fits (`Fit_*`): Coulomb friction made by a D6 joint world → part with all axes free and saturated velocity-0 drives: along the axle (the
  hidden force), about it (0.3 N·m) and against rocking (0.15 N·m; the cap 0.3 N·m, and at most 2° of tilt, or as it was put on: the axle in its bore). A sprocket's acts within 1.5 mm
  of its seat, the cap's within 4 mm: disabled when a part leaves, made when one enters (a sprocket, either face up, only with its wide tooth in the wide groove).
- Grease (`SpacerGrease`): a breakable D6 joint world → spacer that resists only lifting (hidden force).

**Measured, not simulated:** the robot's force on a sprocket's teeth (contact points outside the root circle) and on the spacer: the sizes of all
its contact impulses are summed into the trace (`teeth_impulse_Ns`, `spacer_impulse_Ns`). The spacer does not deform.

## 2. Goal sentence
"Change the two worn sprockets of the bicycle hub: take the axle cap, the lock ring, both sprockets and the spacer off, fit the new sprockets with
the spacer between them, and put the lock ring and the cap back."

## 3. Design intent
A long repair on one axis in which every part blocks the one below it, and which then has to be put together again in the right order. The parts
are flat, thin and close together, and the axle standing in the middle keeps every tool open in its centre: a slot, a notched ring round an
axle, a bore on splines, a thin ring without an edge to take hold of, and a stack that must be pressed flat before the lock ring finds its thread.

## 4. Why the stock gripper fails
`controls/stock_only.py`, measured on the public scene: gripped across its glossy head at full force and pulled, the cap stays on (μ 0.12 × 2 × 70 N = 17 N against 28 N or more); twisted and pulled several times more it creeps up and can come off, but the lock ring under it stays: the closed
fingertips (18 × 30 mm) stop on top of the lock ring; gripped from outside, the ring does not turn (about 0.4 N·m of friction against 0.8 N·m or more).
Further down the chain, by geometry and friction: the tips (18 × 15 mm each) do not go into the 1.5 mm between the sprockets, the hub's 6.5 mm grooves or the windows
under the spacer; squeezing the greasy teeth within the 40 N allowed holds some 5 N against 24 N or more, squeezing the spacer's edge within 15 N some 2 N against 3.5 N or more.
`controls/wrong_tool.py` takes the cap off and then uses a lock ring wrench with the right teeth but no bore for the axle: it stands on the
axle's end, 30 mm above the ring.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference sequence: T00 → cap claw → wrench → bore gripper →
spacer claw → bore gripper → press tube → spacer claw → bore gripper → press tube → wrench → cap claw. Other tool sets are possible, for example one
claw for both the cap and the spacer.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `worn_small_in_bin`, `worn_second_in_bin` | the sprocket's middle inside the bin's walls and below its rim |
| `new_second_seated`, `new_small_seated` | height within 0.3 mm, axis within 1.2 mm, tilt at most 1°, wide tooth within 10° of the wide groove (either face up) |
| `spacer_on` | height within 0.3 mm, axis within 1.5 mm, tilt at most 1° (either face up) |
| `lock_ring_tight` | on its thread, at most 20° from its seat, height within 0.4 mm, axis within 1.2 mm, tilt at most 1° (either face up) |
| `cap_home` | height within 0.5 mm, axis within 1.2 mm, tilt at most 3° |
| `teeth_spared` | robot force on the teeth of the sprockets (all contacts added up) at most 40 N, median over any 0.1 s of the 1/30 s means |
| `spacer_not_bent` | robot force on the spacer (all contacts added up) at most 15 N, median over any 0.1 s of the 1/30 s means |
| `released_and_still_1s` | for the last ≥ 1 s the final conditions hold, no robot contact (> 5 mN) with a part, every part slower than 1 cm/s and 0.1 rad/s |
| `nothing_dropped` | no contact of a part with the floor above 0.5 N |
| `physics_integrity` | every part dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Axle cap off (clear of the hub) → lock ring off → worn smallest sprocket in the bin → spacer off → worn second sprocket in the bin → new second sprocket
seated → spacer on → new smallest sprocket seated → lock ring tight → axle cap home → done. A stage counts at or after the time of the one before.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(97000 + seed)`): the hub (0.48, 0.08) ± 15 / 20 mm, turned ± 60°; the ring's notches; the tray (0.36, −0.21) ± 12 mm, each new
sprocket turned ± 60°; the mat (0.57, −0.20) ± 10 mm; the bin (0.42, 0.32) ± 12 mm. Hidden: the values in the table at the top. Public seed 11.

## 10. Assets and licences
The room, the bench, the hub and every part are authored by the scene (this repository, CC-BY-4.0); the pegboard and wall images are the platform's procedural ones;
the indoor HDRI is NVIDIA's. The Franka Panda is the robot of the platform.

## 11. Risks
- The tight fits are friction drives, not contact pressure; the sprockets' teeth are visual (their colliders end in a circle at the tooth tips).
- Sprockets, spacer, ring and cap are heavier than real ones, for solver stability.
- A contact point on a part carries at most 150 N in the solver. With 60 N the tools' teeth and prongs slipped through the parts (measured).
- The lock ring does not climb on its thread: it is caught at its height, up to 0.25 mm above the stack, and turned to its seat there.
- The splines leave a sprocket some ± 6° and 0.6 mm of play; the tolerances are set for it.
