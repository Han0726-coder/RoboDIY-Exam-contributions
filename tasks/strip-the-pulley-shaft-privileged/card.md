# Pulley shaft strip-down: nut, circlip, pulley, key

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (deep socket, circlip pliers, two-jaw puller, key tweezers, press head); 7 tool changes, two of them change-backs; `max_prints = 5` |
| Hidden property | the nut's thread hand and friction torque (0.15–0.35 N·m); the circlip's spring (18–30 N per lug at the release spread); the old pulley's pull-off force (50–75 N) and the new one's press-on force (50–80 N); the old key's hold (2–4 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay (visual: concrete floor, block wall, steel shelving, a rack of spare gearboxes). The robot stands on a
12 mm riser plate on a steel fitter's bench (top z = 0.80). A stand (130 × 130 × 12 mm base, a 56 mm square post) carries a
vertical shaft. Heights above the seat, which is the floor of the stand's round socket, 30 mm above the bench:
- the shaft: a journal Ø 20 mm to 36.3 mm, an M8 stud Ø 8 mm to 50.8 mm (static);
- the socket: Ø 44 mm, its wall 6 mm thick and 7 mm high; in its floor, 16.5 mm from the axis, the key's pocket
  (8.7 × 4.6 × 8.5 mm);
- the key (4 × 8 × 13 mm, μ 0.45; 30 g, heavier than a real 3 g one for the solver), 4.5 mm proud;
- the pulley (0.42 kg, μ 0.20, combine "min"): rim Ø 64 mm from 17 to 30 mm, boss Ø 41 mm below it, bore Ø 21 mm, a key slot
  5.8 mm wide and 6 mm deep across the boss's underside; a 10 mm gap between the rim and the socket's wall;
- the circlip of `circlip-off-the-shaft` (1.2 mm thick, Ø 25.2 mm, two lugs with 2 mm square holes 6 mm apart, 90 g in all)
  on the pulley's top face, the journal's end 5 mm above it;
- the guard cap (Ø 48 × 47 mm, 0.20 kg) over it, a well Ø 24 × 36 mm in its top; at the well's bottom a captive hex nut (13 mm
  across flats, 6.5 mm tall), as in `loosen-nut-in-counterbore`.
Beside it on the bench: a brass rack with the new key, the new pulley standing on its boss, a blue parts tray (120 × 90 mm
inside, 20 mm high), a grey mat (180 × 260 mm). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Guard cap and nut (`CapNut`): a floating articulation, the nut on a revolute joint in the cap with a Coulomb friction
  torque (hidden) and one-way limits (the thread hand, hidden; three turns at most). The thread's hold is a fixed joint
  world → cap (`CapThread`), disabled when the nut has turned 720° the loosening way. The nut does not rise.
- Circlip (`Circlip`): a floating articulation, each lug on a prismatic slide with a spring drive (hidden stiffness,
  preloaded 0.5 mm closed); the groove is a fixed joint world → band (`RingGroove`), lowered to 0.3 N once both lugs
  have been spread 0.7 mm.
- Press fit (`PressFit_*`): Coulomb friction made by a D6 joint world → pulley with all axes free and saturated velocity-0
  drives: along the shaft (the hidden force), about it (1.5 N·m) and across it (0.3 N·m). It exists only while a pulley is
  within 10 mm of its seat on the shaft: disabled when the old pulley leaves, created when a pulley enters.
- Old key's seat (`KeySeat`): a breakable D6 joint world → key that resists only lifting (hidden force).

**Measured, not simulated:** the load on the new pulley outside its hub. The vertical part of every robot contact impulse
(normal and friction) on its top face more than 18 mm from its axis is summed into the trace (`hub_out_impulse_Ns`).

## 2. Goal sentence
"Strip the drive shaft (guard cap, circlip, pulley, key) and fit the new key and the new pulley, pressed down to its seat."

## 3. Design intent
A real service job as a chain in which each part physically blocks the next: the cap covers the circlip, the circlip holds
the pulley, the pulley covers the key, the new key must stand before the new pulley can go over it. Five access problems
(a deep well, 2 mm holes, a gap under a rim, a 12 mm ring beside a shaft, a hub with a shaft end standing out of it)
need five tools, and the shaft's end limits how short each may be.

## 4. Why the stock gripper fails
The closed fingertips are 18 × 26 mm: they stop on the 24 mm well's edge, so the nut cannot be turned and the cap, held by
its thread, does not lift. The fingers reach 47 mm below the hand and the cap is 47 mm tall, so they cannot get beside the
rim either. `controls/stock_only.py` tries the well, gripping, twisting and pulling the cap, and the pulley's rim: nothing
comes off. Further down the chain the 9 mm tips do not go into the 2 mm lug holes, flat pads on an oiled rim slip at about
28 N (the fit holds 50 N or more), and 26 mm wide fingers do not go into the 12 mm ring where the key stands.
`controls/wrong_tool.py` uses a socket with an ordinary thick wall (26 mm across corners): it stands on the well's edge.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference sequence: T00 → socket → T00
→ circlip pliers → puller → tweezers → puller → press head.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cap_on_mat`, `old_pulley_on_mat` | the part's middle over the mat, at most 60 mm above it |
| `circlip_in_tray`, `old_key_in_tray` | the part's middle inside the tray's walls, at most 15 mm above its floor |
| `new_key_in` | its foot within 1.5 mm of the pocket's floor and middle, leaning at most 10° |
| `new_pulley_seated` | underside within 0.5 mm of the seat, axis within 1 mm, tilt at most 1°, slot within 6° of the key |
| `pressed_on_hub_only` | robot load on the new pulley's top face outside r = 18 mm at most 40 N, mean over any 0.1 s |
| `released_and_still_1s` | for the last ≥ 1 s all of the above, no robot contact (> 5 mN) with a part, every part slower than 1 cm/s and 0.1 rad/s |
| `nothing_dropped` | no contact of a part with the floor above 0.5 N |
| `physics_integrity` | every part dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Nut undone (720°) → guard cap off (clear of the shaft) → circlip off the shaft → old pulley off → old key in the tray → new
key in → new pulley on the shaft (within 10 mm of its seat) → new pulley seated → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(93000 + seed)`): the stand (0.50, 0.06) ± 15 / 20 mm; the key's place round the shaft
± 90°; the circlip's lug direction ± 90°; the nut's rest angle; the new pulley (0.40, 0.33) ± 15 / 20 mm, turned ± 90°; the
rack (0.31, 0.13) ± 12 / 15 mm, turned ± 30°; the tray (0.36, −0.24) ± 12 mm; the mat (0.60, −0.25) ± 10 mm. Hidden: the
values in the table at the top. Public seed 11.

## 10. Assets and licences
The bench, the stand and every part are authored by the scene (this repository, CC-BY-4.0); the bay backdrop is that of the
other fitter's-bench tasks (SimReady shelving, totes and drums from the image); Poly Haven textures and warehouse HDRI
(CC0). The Franka Panda is the robot of the platform.

## 11. Risks
- The press fit is a friction drive, not contact pressure; under the pulley's own weight it creeps by 0.04 mm/s.
- Each contact point on a pulley is bounded at 60 N and depenetration at 0.1 m/s: a tool's edge on a seam between two
  sector colliders otherwise gave fighting sideways contacts of thousands of newtons in the solver (measured).
- A finger pair closed far past a wide part saturates both finger drives and the part drifts along the jaw axis; a command
  a few millimetres past the part keeps it centred.
