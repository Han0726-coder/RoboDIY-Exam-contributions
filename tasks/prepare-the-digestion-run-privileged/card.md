# Digestion run: stir bar, sample tube and sealed lid

| Field | Value |
|---|---|
| Setting / robot | Analytical chemistry lab, bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (screwdriver bit `driver`, vacuum cup `cup`, long tweezers `tweezers`, thin tube fingers `gapfinger`, hexagonal cap key `hexkey`); 8 tool changes, with change-backs; `max_prints = 5` |
| Hidden property | each screw's thread hand; screw friction torque 0.35–0.60 N·m; cap friction torque 0.40–0.60 N·m. Not reported, but visible to the cameras: label spot (centre, east or west); depth of the holder ring (22–30 mm), once the lid is off |
| Author | Yunbei Zhang |

## 1. Scenario
A black fixture plate (160 × 160 × 30 mm) on the bench (top z = 0.86) carries a stainless digestion vessel (OD 100 mm, its
top face 225 mm above the bench). Its raised rim forms a Ø 76.6 mm recess; in it a steel lid (Ø 76 × 8 mm, 0.3 kg, μ 0.35)
lies flush with the rim top (0.3 mm side play), with a 12 × 34 mm paper label at one of three spots. Two slotted
cheese-head screws (heads Ø 10 mm, 0.5 mm below the lid top, a 2.0 × 2.5 mm slot) sit in two open slots of the lid,
31.5 mm from its axis. Under the lid a Ø 29 mm counterbore ends 22–30 mm down at the holder ring (a ledge); below it a
PTFE-lined bore Ø 22–23 mm (μ 0.08) goes on to 150–180 mm below the lid's seat. The used, brown stir bar (Ø 6 mm, 12–14 mm
long, PTFE, μ 0.1) lies on its floor; the clean, white one lies in a dark grey tray (64 × 64 mm).

A white 2 × 3 rack holds six tubes. Each cap (Ø 25 × 20 mm) stands in a round pocket Ø 32.4 mm, 1 mm (the orange one 0.5 mm) below the rack's top
face: 3.7 mm of room all round it, and nothing to grip from above. Five tubes are static; the orange-capped one is free
and hangs by its collar. The sample tube (50 g): body Ø 16 mm, a hexagonal foot 13.8 mm across flats and 14 mm high, a
collar Ø 27 × 3 mm 60 mm up, a neck Ø 16 × 12 mm above it (μ 0.35). The cap (30 g) is PTFE (μ 0.12, "min" combine: whatever
grips it slips) with a vented hexagonal key recess, 10 mm across flats and 6 mm deep. The decapping stand (Ø 60 × 46 mm)
has a round guide Ø 17.2 mm over a hexagonal socket 14.5 mm across flats. A blue wash tray (80 × 80 mm) and a green cap tray (70 ×
70 mm) stand on the bench. The tool station (assumed tool-change and print service, 340 mm deep for long tools) is a
cabinet beside the robot. The reference uses about 960 s of the 2000 s (its five prints, 300 s, included).

**Declared mechanisms** (`DECLARED_JOINTS`):
- Screws (`/World/Cell/Mech/Screw0`, `Screw1`): links of fixed-base articulations, a revolute joint with a Coulomb
  friction torque (a saturated damping drive, hidden) and a one-sided stop at the seat; each screw right- or left-hand
  (hidden). Axial travel and removal are not modelled.
- Lid clamp (`/World/Cell/Mech/LidClamp`): a fixed joint lid ↔ world, released when both screws have been loosened 720° or
  more, re-created (as `LidClamp_<n>`) when the lid is seated again (within 0.4 mm and 6°; its slots leave about 5° of play) and both screws are back within
  30° of their seat. Both switches are logged as events.
- Cap thread (`/World/Cell/Mech/CapThread`): a revolute joint tube ↔ cap with a Coulomb friction torque (a saturated
  damping drive, hidden) and a stop at the seat; switched off once the cap has turned 150° counter-clockwise relative to
  the tube (a coarse thread). The cap's rise on the thread is not modelled: it rides 0.5 mm above the collar.
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it. The
  cap is declared not sealable (`SEALABLE`): its recess is vented.

## 2. Goal sentence
"Make the digestion vessel ready for the next run: unscrew and lift its lid, move the used stir bar from the vessel's floor
to the wash tray, put the clean stir bar in, take the orange-capped sample tube out of the rack, take its cap off, hang the
open tube in the vessel's holder ring, then put the lid back and screw it down."

## 3. Design intent
A long lab routine whose order is physical: the lid is held until both screws are out, it blocks the bore, the hanging tube
blocks the way to the stir bar, the cap must be off before the tube goes in, and the lid closes over everything. Five
tools for five different kinds of access (a slot, a flush face, a deep bore, a ring gap, a key recess), three of them
fetched twice. The thread hands are found by touch; the label and the ledge can be
seen, but are not reported.

## 4. Why the stock gripper fails (measured)
Opened over the recessed lid, the stock fingertips land on the rim (contact at its top face); closed, they stop on the
screw heads and cannot enter a 2 mm slot; opened to 27 mm over the orange cap they stop on the rack's top face at 0°, 45°
and 90° (15 mm thick tips, a 3.7 mm gap). `controls/stock_only.py` moves nothing: no stage is reached. The bore (Ø 22 mm) and
the counterbore (Ø 29 mm) are both narrower than the closed fingertips (18 × 30 mm).
`controls/wrong_tool.py` runs the reference with tweezers whose prongs reach 140 mm below the carriage: the hand meets the
vessel's rim while the tips are still 33 mm above the used stir bar's centre. `controls/thick_fingers.py` tries the rack with 5 mm thick
finger blades: they stop on its top face.

Each printed tool has a step the others cannot do: only the 1.4 mm blade enters the screw slots; only the cup holds the
flush lid; only the 5 × 3.5 mm prongs reach 180 mm down the bore; those prongs do not fit a cap's ring gap (their outer corners need
16.2 mm of radius, exactly the pocket's), which only the 8 × 2 mm blades enter; and flat fingers squeezing the PTFE cap with
the full 70 N per jaw hold at most 0.21 N·m against a thread that holds about 0.35 N·m or more, which the key overcomes.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference sequence: T00 → D:driver →
D:cup → D:tweezers → D:gapfinger → D:hexkey → D:gapfinger → D:cup → D:driver: eight tool changes. Recovery: a cup spot that
does not seal is tried at the next spot, a missed bar, cap or lid placement is tried again, a foot that stops on the
socket's edge is turned by 2° and tried again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `used_bar_in_wash_tray` | brown bar's centre ≥ 2 mm inside the blue tray's walls, between its floor and rim |
| `clean_bar_in_vessel` | white bar's centre inside the bore, ≤ 5 mm above its floor |
| `cap_in_green_tray` | thread released; centre inside the tray's inner footprint; lowest point within 4 mm of its floor |
| `tube_in_holder_ring` | thread released; collar within 1 mm of the ring's height and 2 mm of the vessel's axis; tilt < 3° |
| `tube_handled_gently` | once open, tilt ≤ 15°; foot inside the vessel: descent ≤ 5 cm/s (0.1 s average); push on the vessel ≤ 25 N (0.1 s median) |
| `lid_closed` | lid on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 6° (mod 180°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released, each screw tightened ≥ 360° since the lid is back on its seat |
| `vessel_intact` | push of the robot and its tools on the vessel (all of it, not the lid, screws or fixture plate) ≤ 25 N as the median over every 0.1 s window |
| `released` | no robot/tool contact with a part (from 0.04 N, a stir bar's weight), no part held by vacuum, in the last row |
| `still` | every part: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.5 N; no part ever below the bench top − 20 mm |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part declared, no suction joint left on |

## 8. Stages
1. `lid screws loosened`: the lid clamp has been released (both screws ≥ 720°).
2. `used stir bar out of the vessel`: its centre above the lid's seat (or beside the vessel).
3. `used stir bar in the wash tray`: the `used_bar_in_wash_tray` condition.
4. `clean stir bar in the vessel`: the `clean_bar_in_vessel` condition.
5. `sample tube out of the rack`: the tube more than 30 mm from its well's axis.
6. `cap unscrewed`: the cap's thread has let go.
7. `cap in the green tray`, 8. `open tube in the holder ring`, 9. `lid closed`, 10. `screws tight`: their conditions.
11. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 91000 + seed): the centres of the vessel (0.50, 0.09), rack (0.50, −0.14), stand (0.36, −0.27), wash
tray (0.33, 0.33), clean tray (0.34, 0.19) and green tray (0.53, −0.32), each ± 10 mm in x and y; bore Ø 22–23 mm and depth
150–180 mm; ring depth 22–30 mm (not reported); both bars' length 12–14 mm and yaw 0–180°, the clean bar's place in its tray ± 8 mm;
the tube's well (1 of 6) and yaw ± 30°; the stand's yaw ± 30°; lid yaw ± 15°; label spot (not reported); screw slot yaws ± 90°;
screw torque 0.35–0.60 N·m, cap torque 0.40–0.60 N·m and each screw's thread hand (hidden). Public seed 13; the
maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (vessel, lid, screws, bars, rack, tubes, stand, trays, bench, lab room) authored in `scene.py`. From the platform
image: the RoboDojo Franka (Apache-2.0); NVIDIA Skies `surgery_4k.hdr` and SimReady props `tote_b02`, `steeldrum_a03`
(visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The screw, lid and clamp mechanisms, the driver, the cup and the tweezers are those of `stir-bar-from-digestion-vessel`.
- Printed tools are simulated rigid: real 2 mm PA12 blades would bend visibly under the grip force (about 24 N per jaw).
- The tube is drawn opaque (a see-through one rendered black through the rack); its foot is seen once it is out of its well.
- Tube and cap inertias are raised to 1e-4 kg·m² across and 1e-3 kg·m² along their axis (64 solver iterations): with less the
  thread does not hold its friction torque; it then gives 0.35–0.46 N·m where 0.44–0.49 is set. The collar rests 0.05 mm above its
  ledge, and the cap's colliders are 0.15 mm smaller all round with a rest offset of 0.15 mm (same surface): without that
  the solver at times threw the hung tube, or shoved the cap through a firm grip.
- A program that prints its thin fingers in TPU still cannot turn the cap: the PTFE's low friction caps every pairing.
