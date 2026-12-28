# Fixture changeover with a clamp bolt

| Field | Value |
|---|---|
| Setting / robot | Industrial tool room, fixture-setup bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×4 (13 mm socket `csock`, shim pusher `blade`, thin finger pair `prongs`, setting gauge `gauge`); 5 tool changes, with a change-back; `max_prints = 4` |
| Hidden property | cross-key longitudinal setting (±2 or ±6 mm); clamp bolt thread hand; counterbore depth 20–26 mm; slot width 2.9–3.2 mm; pad preload 14–20 N; shoe preload 18–26 N; clamp bolt friction torque 1.6–3.0 N·m |
| Author | Yunbei Zhang |

## 1. Scenario
The fixture of `fixture-changeover-shim-and-pin` (tooling plate, locator block with a ~3 mm slot and a spring pressure
pad, locating boss with a Ø 24 mm counterbore 20–26 mm deep over a Ø 8.1 mm dowel bore with a spring shoe, the shim and
the pin in blue stands), plus a clamp: a black draw bar from the locator's +x end to a clamp boss (Ø 52 mm, its rim
75 mm above the plate) at (0.60, −0.05) ± 8 / 6 mm, with a Ø 28 mm pocket 55–65 mm deep. At its bottom sits the clamp
bolt (13 mm hex, 5.5 mm head on a washer, μ 0.4), seen through a narrow inspection slot in the boss wall. The tool
station (assumed tool-change and print service) is a cabinet beside the bench.

**Declared mechanisms** (fixed-base articulations whose drives give true forces; listed in `DECLARED_JOINTS`; no joint
references a part):
- Pressure pad (`/World/Cell/Mech/Pad`): prismatic, spring preload 14–20 N, stiff around its stop (k = (preload + 5 N) /
  0.25 mm), so a seated shim is clamped with preload + 5 N. Its clamp lock is the same joint's drive switched to a stiff
  hold (2 MN/m, 4 kN) 1.5 mm past its free stop while the clamp bolt is at its seat: a shim then lands on the pad's flat
  top, a hard stop. Loosened 360° or more, the pad is free; turned back within 30° of its seat, it locks where it is.
  The switches are logged as events (`pad_lock_released`, `pad_lock_engaged`).
- Bore shoe (`/World/Cell/Mech/Plunger`): as in `fixture-changeover-shim-and-pin` (preload 18–26 N, a 0.6 mm lead-in
  below it).
- Clamp bolt thread (`/World/Cell/Mech/Clamp`): a revolute joint with a Coulomb friction torque (1.6–3.0 N·m) and a
  one-sided stop at the seat; the thread hand is hidden; no axial travel.

The shim has central reliefs 4.8 mm wide and 3.5 mm deep. A stamped brass key with a 1.2 mm head and a relieved root rises 1.2 mm from the slot floor.
The 68 mm slot permits all four longitudinal settings. A ground witness shares the key centre and has two accessible
faces. Both the key and witness are colliders. The existing joint list is complete. Fracture is a material state
computed from real contacts at 30 Hz. Overloading the key folds it flush by disabling its raised collider. The dished copper washer crown collapses 0.6 mm onto its backing. Lip scoring leaves a visible mark and latches the rejection. Neither requires a joint.

## 2. Goal sentence
"Change over the fixture: loosen the clamp bolt at the bottom of its pocket so the locator's pressure pad is free, push
the ground shim into the slot of the locator block, tighten the clamp bolt back to its seat so the shim is clamped, and
set the dowel pin into its hole in the locating boss so that it sticks out 12 mm above the counterbore floor."

## 3. Design intent
A dependent chain (open, insert, clamp, then set) that combines the recessed-fastener problem of
`loosen-recessed-hex-bolt` with the fixture changeover: the shim stage cannot start until the bolt has been found to
turn and opened, and the clamp must be closed with the shim in place. Four printed tools and a change-back.

## 4. Why the stock gripper fails (measured)
The closed stock fingers stop on the clamp boss's rim (the hand cannot enter the 28 mm pocket); a shim pushed into the
slot stops on the locked pad; the fingers fit neither the 3 mm slot nor the 24 mm counterbore. `controls/stock_only.py`
(the pocket with closed and straddling fingers and a wrist turn, then the shim and the pin gripped, inserted and pushed
at 40 and 60 N) cannot achieve the changeover. `controls/wrong_tool.py` runs the reference
through the shim stage with a 4 mm rod in place of the blade. The rod stops at the slot mouth. The hurried control finishes the changeover using the nominal slot centre and folds the key.

## 5. Tool structure
Open set: stock fingers T00 plus at most 4 printed designs per episode (`max_prints = 4`, 60 s each). Reference
sequence: T00 (probe and shim placement) → D:csock → D:blade → D:csock → D:prongs → D:gauge: five tool changes, one change-back.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `clamp_opened` | the clamp bolt loosened ≥ 360° (in its own direction) at some time, and the pad lock was released |
| `shim_seated` | lowest point 0.6 mm above to 1.0 mm below the slot floor, the lower corners inside the slot (to 1 mm), tilt < 3°, either long edge down |
| `shim_clamped` | at the end the bolt is within 30° of its seat, the pad locked, last locked on a shim that went from unseated to seated during that opening |
| `pin_inserted` | top face 12.0 ± 0.3 mm above the counterbore floor, axis within 0.3 mm, tilt < 2°, either end up |
| `clamp_pocket_undamaged` | push of robot and tool on the clamp boss (without the bolt's washer and the draw bar; mean over 1/30 s) ≤ 150 N as the median over every 0.1 s window |
| `washer_intact` | median tool/robot push on the dished washer ≤ 95 N |
| `key_intact` | median shim push on the floor key ≤ 22 N |
| `lip_intact` | median pin load on the lead-in ≤ 9 N, counting samples with pin tilt > 4° and tool/robot contact ≥ 0.19 N |
| `released` | no robot/tool contact (≥ 0.19 N, the pin's weight) with the shim, the pin or the clamp bolt, no vacuum hold, in the last row |
| `still` | shim and pin: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `no_part_dropped` | no part–floor contact of 0.19 N or more, never below the bench top − 50 mm |
| `physics_integrity` | both parts dynamic with gravity; no joint references a part |

## 8. Stages
1. `clamp bolt opened`: the bolt loosened ≥ 360°.
2. `shim seated`: the `shim_seated` condition.
3. `shim clamped`: the `shim_clamped` condition.
4. `pin set to height`: the `pin_inserted` condition.
5. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec`: the fixture from rng(2000 + seed) as in the shim-and-pin task (slot width, pad and shoe preloads hidden;
part and fixture positions); the counterbore depth 20–26 mm from rng(9200 + seed) (hidden); the clamp from
rng(32900 + seed): its place, pocket depth 55–65 mm, hex yaw, friction torque 1.6–3.0 N·m and thread hand (hidden).
The key setting uses rng(61300 + seed). Public seed 11 (a left-hand bolt); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (bench, tooling plate, locator, boss, clamp, draw bar, bolt, springs, stands, parts, CNC machine, trolley,
room) authored in `scene.py`. From the platform image: ambientCG Metal009 (CC0); the platform's procedural
`wall_paint.png`; the RoboDojo Franka (Apache-2.0); NVIDIA Skies `ZetoCG_com_WarehouseInterior2b.hdr` and SimReady props
`industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and
materials terms).

## 11. Risks
- When the locked pad was held at its free stop, a 0.25–0.75 mm interference on its chamfer was not a reliable stop in
  PhysX: 40 N stock pushes slid the shim past the stiff-held pad on two scenes (measured). The lock now drives the pad
  1.5 mm into the slot, so a shim lands on its flat top.
- The socket, blade, prongs and gauge limits are those of `loosen-recessed-hex-bolt` and
  `fixture-changeover-shim-and-pin` (see their cards).
