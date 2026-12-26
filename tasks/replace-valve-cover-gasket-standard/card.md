# Replace a valve cover gasket

| Field | Value |
|---|---|
| Setting / robot | Industrial valve repair shop, maintenance bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×3 (screwdriver bit `driver`, vacuum cup `cup`, gasket hook `hook`); 6 tool changes, with change-backs |
| Hidden property | each screw's thread hand; label spot (centre, east or west; not reported, but the cameras show it); groove depth 2.6–3.0 mm (in the privileged mode it follows from the old gasket's pose); screw friction torque 0.35–0.60 N·m |
| Author | Yunbei Zhang |

## 1. Scenario
A blue valve body is bolted to the bench (top z = 0.80). Its round steel bonnet cover (Ø 90 × 8 mm, 0.4 kg, μ 0.35) lies
flush in a Ø 90.6 mm recess (0.3 mm side play), with a 14 × 40 mm paper label at one of three spots. Two slotted
cheese-head screws (heads Ø 10 × 5 mm, 0.5 mm below the cover top, a 2.0 × 2.5 mm slot with a 0.3 mm chamfer) sit in two
open slots of the cover, 38 mm from its axis. Under the cover, the old gasket (black flat ring, ID 48.6 / OD 55.4 mm,
2.5 mm thick, 6 g, μ 0.9) lies in a groove (ID 48.0 / OD 56.0 mm, 0.5 mm chamfers, 2.6–3.0 mm deep) with a removal notch
(about 5 mm wide, 25.5–36 mm from the axis, 3.2 mm deeper than the groove) at the valve's local +x. The new gasket
(green, the same) lies on three 8 mm pins in a grey tray; a red scrap bin (inner 120 × 90 mm, 45 mm walls) stands on the
bench. The tool station (assumed tool-change and print service) is a cabinet beside the bench. The gaskets are rigid
bodies (24 collision segments each).

**Declared mechanisms** (`DECLARED_JOINTS`; the video footer states them):
- Screws (`/World/Cell/Mech/Screw0`, `Screw1`): links of fixed-base articulations, a revolute joint with a Coulomb
  friction torque (a saturated damping drive, 0.35–0.60 N·m, hidden) and a one-sided stop at the seat in the tightening
  direction; each screw is right- or left-hand (hidden). Axial travel and removal are not modelled: the heads stay in
  the cover's open slots. The screw link (head and shank) is 50 g with 5e-6 kg·m² of inertia.
- Cover clamp (`/World/Cell/Mech/CoverClamp`): a fixed joint cover ↔ world, released when both screws have been
  loosened 720° or more in their loosening direction, and re-created (as `CoverClamp_<n>`) when the cover is seated
  again (within 0.4 mm and 4°) and both screws are back within 30° of their seat. Both switches are logged as events.
  The order is free: screws turned back while the cover is off count too, and the clamp then closes when the cover is seated.
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it.

## 2. Goal sentence
"Replace the gasket under the valve cover: put the old gasket into the scrap bin, the new one into its groove, then put
the cover back and screw it down."

## 3. Design intent
A long-horizon maintenance job with change-backs: open (unscrew, lift), swap the part (hook out, seat), and close in
reverse order (cover back, screw down). Each step needs a different tool, and three of them find something hidden by
touch: which way each screw loosens (the wrong way is a dead stop), where on the cover a cup seals (the label can also be
seen), and how to get under a sunken ring at the notch.

## 4. Why the stock gripper fails (measured)
The cover lies flush in its recess, so the stock fingers (opening 80 mm) cannot straddle the Ø 90 mm cover or grip an
edge; the closed fingertips (18 × 30 mm) do not fit the cover's screw slots (16 mm wide at the heads) and cannot turn a slotted screw; and the old
gasket lies below the seat face, out of reach of any finger. `controls/stock_only.py` opens over the cover and closes,
tries to pinch each screw head, and tries to pinch the cover edge at the recess: nothing moves, the clamp stays on.
`controls/wrong_tool.py` runs the reference program with a Ø 70 mm vacuum cup, turned as the cover
is: at each of the three spots its rim lands on the label, in a screw slot or past the cover's edge, so it does not seal
and the cover stays on.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (failed
attempts) → D:driver → D:cup → D:hook → T00 (new gasket) → D:cup → D:driver: six tool changes, three of
them back to a tool used before.
Recovery: a cup spot that does not seal is tried at the next spot; a gasket that slides off the hook is hooked again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_gasket_in_bin` | centre inside the bin's inner footprint, below its rim |
| `new_gasket_seated` | axis ≤ 0.6 mm from the groove axis (its play in the groove is up to 0.5 mm), bottom within 0.4 mm of the groove floor, tilt < 1.5°, either side up |
| `cover_closed` | on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 4° of the valve's (mod 180°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released |
| `released` | no robot/tool contact with a part (from 0.5 N on the cover, 0.05 N on a gasket of 0.06 N weight), no vacuum hold, in the last row |
| `still` | cover and new gasket: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | every predicate above in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact (from 0.5 N for the cover, 0.05 N for a gasket) |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part is declared (the cover clamp, the suction joint) |

## 8. Stages
1. `screws loosened`: the cover clamp has been released (both screws ≥ 720°).
2. `old gasket in the bin`: the `old_gasket_in_bin` condition.
3. `new gasket seated`: the `new_gasket_seated` condition.
4. `cover closed`: the `cover_closed` condition.
5. `screws tight`: the `screws_tight` condition.
6. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 16000 + seed): valve centre (0.50, 0.02) ± 12 mm, yaw ± 10°; groove depth 2.6–3.0 mm
(hidden); label spot centre / east / west (not reported); screw slot yaws ± 90°; screw friction torque 0.35–0.60 N·m (hidden);
tray (0.36, −0.24) ± 10 mm and new-gasket yaw ± 30°; bin (0.34, 0.26) ± 10 mm; each screw's thread hand, right or left
at even odds (hidden). Public seed 13 (one right-hand, one left-hand screw); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (valve body, cover, screws, gaskets, tray, bin, bench, pipe rack, cart, room) authored in `scene.py`. From
the platform image: ambientCG Metal029 (CC0, bench top); the RoboDojo Franka (Apache-2.0); NVIDIA Skies
`old_bus_depot_4k.hdr` and SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only;
NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- A 4 mm internal hex with a printed key jammed with radial, torque-free contacts (PhysX contact offsets are comparable
  to the feature size), so the screws are slotted. With a bare 4 g head (~5e-8 kg·m²) the blade contacts saturated at
  about 13 N against the heavy hand and the blade sank through the slot wall, hence the 50 g screw link.
- The arm repeats to about 0.2 mm: a 1.6 mm slot with a 1.3 mm blade could not be engaged, and a full-width 9 mm blade
  put its corners inside the head rim. The slot is 2.0 mm, the reference blade 1.4 × 7 mm.
- Hook lift: a straight lift let a ring whose far side stayed in the groove slide off at 20°, a fixed arc overshot once
  the far side came free, and following the edge too far let the ring pivot and slide off at 58° on the shallowest
  groove (all measured). The reference tracks the ring until the hook is 60 mm up and hooks it again if it falls.
- The first collider layout ran at 0.13 × real time (785 contact pairs per step); the scene was simplified and uses the
  platform's `FAST_CONTACTS` path. The reference uses most of the 900 s of simulated time.
