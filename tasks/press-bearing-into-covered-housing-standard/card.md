# Bearing housing service: cover off, bearing in, cover on

| Field | Value |
|---|---|
| Setting / robot | Industrial assembly bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×4 (screwdriver bit `driver`, vacuum cup `cup`, internal-grip prongs `expander`, ring press head `presshead`); 6 tool changes, with change-backs; `max_prints = 4` |
| Hidden property | each screw's thread hand; label spot (centre, east or west); press-in force (spring-shoe preload 48–64 N each); shoulder depth 14.0–15.2 mm; screw friction torque 0.35–0.60 N·m |
| Author | Yunbei Zhang |

## 1. Scenario
The press fixture and housing of `ball-bearing-press-fit` (housing OD 100 mm here, top face 70 mm above the bench, a
Ø 47.5 mm clearance bore with four declared spring shoes, a shoulder 14.0–15.2 mm below the top face, a Ø 48.2 mm lead-in
counterbore under the 1 mm mouth chamfer), with a raised rim round a Ø 76.6 mm recess. In the recess a steel cover
(Ø 76 × 8 mm, 0.3 kg, μ 0.35) lies flush with the rim top (0.3 mm side play), with a 12 × 34 mm paper label at one of
three spots; two slotted cheese-head screws (heads Ø 10 mm, a 2.0 × 2.5 mm slot) sit in open slots of the cover, 31.5 mm
from its axis. The 6204 bearing (OD 47, bore 20, 14 wide, 110 g, one rigid body) lies in a blue tray pocket (Ø 48.6 ×
14.6 mm), its top face 0.4 mm below the tray top. The tool station (assumed tool-change and print service) is a cabinet
beside the bench.

**Declared mechanisms** (`DECLARED_JOINTS`; the video footer states them):
- Press fit (`/World/Cell/Mech/Shoe0`–`Shoe3`): four spring shoes in the clearance bore, a fixed-base articulation each
  with a radial prismatic joint and a spring drive (protrusion 0.4 mm, 10° lead taper, travel 2 mm, k = 20 kN/m,
  preload 48–64 N per shoe, hidden, μ 0.3), like a tolerance ring. No joint references the bearing.
- Screws (`/World/Cell/Mech/Screw0`, `Screw1`) and the cover clamp (`/World/Cell/Mech/CoverClamp`): as in
  `replace-valve-cover-gasket` (a Coulomb friction torque 0.35–0.60 N·m with a one-sided stop at the seat, each screw's
  thread hand hidden; the clamp released when both screws have been loosened 720°, re-created when the cover is
  seated and both screws are back within 30° of their seat).
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it. No
  cup seals on the bearing (recessed shields, open bore; `SEALABLE`).

**Measured, not simulated:** brinelling. Every robot/tool contact on the bearing within 16 mm of its axis contributes
the z component of its normal and friction impulses to the trace (`inner_ring_axial_impulse_Ns`, `inner_ring_axial_N`); so
does the cover's contact with it while the robot or a tool touches or holds the cover.

## 2. Goal sentence
"Take the cover off the bearing housing, press the new bearing into the housing bore, then put the cover back and screw
it down."

## 3. Design intent
`ball-bearing-press-fit` inside a maintenance chain: the housing must first be opened (each screw's direction found by
touch, the cup spot found by a failed seal) and closed again afterwards, so the press is one stage of six, with four
printed tools and two change-backs.

## 4. Why the stock gripper fails (measured)
The cover is flush in its recess: the stock fingers opened over it land on the rim, and the closed fingertips (18 x 30 mm)
can neither turn a 2 mm slot nor pinch the cover edge. The bearing lies 0.4 mm below the tray top in a close pocket, so
the fingers cannot reach its outer ring, and the closed pair cannot enter its 20 mm bore. `controls/stock_only.py` tries
all of these (and presses with the fingertips at the housing in case the bearing came along): nothing moves.
`controls/wrong_tool.py` runs the reference program with a Ø 70 mm vacuum cup: at the cover's centre its lip reaches
into the two screw slots, at the two other spots it hangs over the cover's edge, so it does not seal and the cover stays on.

## 5. Tool structure
Open set: stock fingers T00 plus at most 4 printed designs per episode (`max_prints = 4`, 60 s each). Reference
sequence: T00 (failed attempts) → D:driver → D:cup → D:expander → D:presshead → D:cup → D:driver: six tool changes, two
change-backs. Recovery: a cup spot that does not seal is tried at the next spot; a tilted grip is re-gripped.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bearing_seated` | final lower face within ±0.3 mm of the shoulder, axis within 0.5 mm of the bore axis, tilt < 0.5°; either side up |
| `no_brinelling` | axial force of robot/tool contacts, and of a press through the cover, at r < 16 mm from the bearing axis (normal + friction) ≤ 40 N as the mean over any 1/30 s window (one log row: impulse / time) |
| `cover_closed` | cover on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 5.5° (mod 180°; the screw heads let the seated cover turn up to 5.3°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released |
| `released` | no robot/tool contact of 0.5 N or more with the bearing or the cover, no vacuum hold, in the last row |
| `still` | bearing and cover: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | seated, cover predicates, released and still in every row of the last ≥ 1 s |
| `never_dropped` | no bearing/cover–floor contact above 0.5 N; the bearing never below the bench top − 20 mm |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part declared, no suction joint left on |

## 8. Stages
1. `screws loosened`: the cover clamp has been released (both screws ≥ 720°).
2. `bearing in the bore`: its lower face below the housing's top face, axis within 1 mm of the bore axis.
3. `bearing seated`: the `bearing_seated` condition.
4. `cover closed`: the `cover_closed` condition.
5. `screws tight`: the `screws_tight` condition.
6. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 4000 + seed): housing centre (0.50, 0.06) ± 12 mm; shoulder depth 14.0–15.2 mm (hidden);
shoe preload 48–64 N (hidden); tray (0.34, −0.20) ± 12 mm; bearing yaw ± 30°. A second rng (30000 + seed): label spot
(hidden); cover yaw ± 15°; screw slot yaws ± 90°; screw friction torque 0.35–0.60 N·m (hidden); each screw's thread hand
(hidden). Public seed 15; the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (bench, fixture, housing, shoes, cover, screws, tray, bearing, arbor press, walls) authored in `scene.py`.
From the platform image: ambientCG Metal029 (CC0, bench top); RoboDojo brick texture `material_0564` and the Franka
(Apache-2.0); NVIDIA Skies `carpentry_shop_01_4k.hdr` and SimReady props `industrialsteelshelving_a08`, `tote_b02`,
`steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The reference was first validated with a shoe preload of 28–48 N and a 0.1 s brinelling window. Both are now those
  of `ball-bearing-press-fit` (48–64 N, 1/30 s), where a flat punch on the inner ring passed under 40 N on low-preload
  scenes with the old values (measured); the press step may need that task's measured re-press logic.
- In a 0.25 mm lead-in, a bearing carried about 2° tilted wedged on the mouth and cocked 8–22° when released (measured),
  hence the Ø 48.2 mm lead-in counterbore. Without the rim's mouth chamfer and its small contact offset, a lowered cover
  touched the wall early, lost the cup's seal and dropped in 6° tilted (measured).
- The screw, cover and cup limits are those of `replace-valve-cover-gasket` (see its card).
