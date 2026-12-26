# Milling spindle: broken cutter, collet and new cutter at a set height

| Field | Value |
|---|---|
| Setting / robot | Industrial workshop bay, bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×6 (lock pin `lock_pin`, split four-lug spanner `nut_spanner`, thin tongs `stub_tongs`, barbed puller `collet_puller`, long tweezers `chip_tweezers`, cutter holder with a stop face `cutter_holder`); 9 tool changes, with change-backs; `max_prints = 6` |
| Hidden property | click force of the lock button 8–16 N; break-away torque of the nut 1.2–2.2 N·m; pull-out force of the stub 10–20 N and of the old collet 20–35 N; press force of the new collet 15–30 N; friction of the cutter in the collet 3–6 N |
| Author | Yunbei Zhang |

## 1. Scenario
The spindle of a small milling machine stands nose up in a bench fixture (block 90 × 110 mm, the spindle's face 85 mm above the bench) inside a
fixed guard ring (inside Ø 40 mm, 30 mm high). Beside the block a boss with a Ø 9 mm hole, 35 mm deep, has the lock button at its bottom.
On the face lies a round collet nut (Ø 34 × 12 mm, hole Ø 17 mm, 64 g) with four closed slots (4.4 × 5 mm, 4 mm deep) in its top face.
Under it: the old collet (Ø 20 × 42.5 mm, 80 g, flush with the face), a slit sleeve with a counterbore (Ø 16.4 × 5 mm), a Ø 8.2 mm bore and
a groove (Ø 11.4 mm) 9–12 mm below its face; the stub of the broken cutter (Ø 8 × 25 mm, 16 g, 5 mm out of the counterbore's floor); on the
ledge 45 mm below the face a steel chip (9 × 3 × 2 mm). The spindle's bore is Ø 20.4 mm with a Ø 21 mm lead-in and a key (3 mm wide,
10–22 mm below the face). On the bench: the new collet (45 mm long, 85 g) in a collar on a tray, a rack with the new cutter (gold head) and
three others, a mat, a scrap bin. The cutters have a smooth Ø 8 mm shank and a Ø 12 mm fluted head, 60 mm long in all, 54 g (carbide).
The tool station (assumed tool-change and print service) is a cabinet beside the bench.

**Declared mechanisms** (`DECLARED_JOINTS`; every switch is logged as an event):
- Spindle (`/World/Cell/Mech/Spindle`): a link of a fixed-base articulation, revolute about its axis with a bearing drag of 0.04 N·m; the lock
  turns the drag into a stiff hold at the present angle.
- Nut thread (same articulation, and `/World/Cell/Mech/NutCoupling`): a collision-free thread link on the spindle with a Coulomb friction torque
  (the hidden break-away torque within 8° of the seat, 0.30 N·m above it) and a one-sided stop at the seat. The nut is a free rigid body held to this
  link by a fixed joint; the joint is switched off 540° above the seat and made again (as `C1`, `C2`, ...) when the nut lies on the face
  (within 1 mm, tilted less than 3°, anywhere inside the guard ring) and is turned 3° clockwise; over the next 60° the thread draws it to
  the middle and down. No other axial travel of the thread is modelled.
- Lock button (`/World/Cell/Mech/Button`): a spring slide with 4 mm of travel; 2 mm below its rest it clicks and toggles the lock; locked, it rests
  1.2 mm lower; it counts again only after it has come back up.
- Friction holds (`/World/Cell/Mech/Hold`): the stub in the old collet, the old collet in the spindle, the new collet over the last 12 mm above its
  seat and the new cutter in the collet's bore are held by dry friction along the spindle's axis: one joint world ↔ part each, free in every
  direction but z, with a stiff spring drive (1 MN/m) whose force is capped at the friction force and whose anchor follows when it slips.
  It pushes as well as it pulls, never more than the drawn force, and is off as soon as the part is out of its bore. The cutter's anchor also moves
  with the collet: a collet that leans in its bore is laid flat by the nut and takes the cutter along.

**Measured, not simulated:** the axial load on the new collet (z impulses, normal and friction, of the robot and its tools) and the contact force
on the new cutter's fluted head, summed over each trace row.

**Simplifications:** the chip's mass is 3 g (a real one of its size has 0.4 g) and the small parts' inertias are raised for the solver.

## 2. Goal sentence
"Change the collet and the broken cutter of the milling spindle: lock the spindle, undo the collet nut, put the stub of the broken cutter, the old
collet and the steel chip under it into the scrap bin, seat the new collet on the spindle's key, set the new cutter 25 mm above the collet's
face, tighten the nut again and unlock the spindle."

## 3. Design intent
A real tool change as one dependent chain in a 40 mm wide well: the nut turns only on a locked spindle, the stub blocks the collet's bore, the old
collet covers the chip, the chip would hold the new collet 2 mm too high, and in this order the nut goes back over a cutter that nothing but a light
friction holds at its height. Six small jobs with six different grips (a push, a torque, two outside pinches, an inside hook, a pinch deep down, a
grip with a height stop) ask for tools designed from the parts' dimensions, and for careful measurement at the end.

## 4. Why the stock gripper fails (measured)
The closed fingertips (18 × 30 mm) do not enter the 9 mm button hole. Round the 34 mm nut the guard ring leaves 3 mm, the fingertips are 15 mm
thick: opened over the nut they stop on the ring, 18 mm above the nut's top face. Closed, the pair enters the 40 mm ring but jams in it with the
wider part above the tips (19 × 36 mm), 2 to 4 mm above the nut. The stub stands in a gap 4.2 mm wide, the old
collet shows no outside, the chip lies 75 mm below the ring's rim in a 20 mm bore. Fingers flat over their whole length that close on the
8 mm shank would press on the wider fluted head first.
`controls/stock_only.py` tries the hole, the nut at three wrist angles and, closed, a press-and-turn inside the ring: neither the button nor the nut is
reached.
`controls/wrong_tool.py` runs the reference's first two steps with a pin whose rod is 25 mm long: its stem stands on the hole's rim 10.6 mm above the
button (measured), the spindle stays free and turns 355° with the nut, which stays at 0° on its thread.

## 5. Tool structure
Open set: stock fingers T00 plus at most 6 printed designs per episode (`max_prints = 6`, 60 s each). Reference sequence: T00 → D:lock_pin →
D:nut_spanner → D:stub_tongs → D:collet_puller → D:chip_tweezers → D:collet_puller → D:cutter_holder → D:nut_spanner → D:lock_pin: nine tool
changes. Why one tool does not do another's job: the tweezers' blades (9.4 mm wide) and the split tools do not enter the 9 mm hole; the pin
grips nothing; the tongs' straight arms hit the 12 mm head of the new cutter, and the holder's jaws are too thick for the 4.2 mm gap round
the stub; only the tweezers reach the ledge; the puller's barbs hook the collet from inside; only the spanner's lugs turn the nut.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `stub_in_bin`, `old_collet_in_bin`, `chip_in_bin` | centre inside the bin's inner footprint, below its rim |
| `new_collet_seated` | lower end within 0.3 mm of the ledge, axis < 1 mm off the spindle's, tilt < 1°, slit within 10° of the key |
| `cutter_at_height` | top 25 ± 0.5 mm above the new collet's face, ≤ 1.5 mm off the spindle's axis, tilt < 1.5° |
| `nut_tight` | was off its thread, on it again, ≤ 20° above its seat, underside within 0.5 mm of the face |
| `spindle_released` | locked at least once, unlocked at the end |
| `button_not_overloaded` | push of robot/tool on the button (`N`, averaged over 1/30 s) ≤ 60 N as the median over any 0.1 s |
| `collet_not_overloaded` | axial load of robot/tool on the new collet, averaged over 1/30 s, ≤ 120 N as the median over any 0.1 s |
| `flutes_not_touched_hard` | contacts of robot, tools, nut and guard ring on the new cutter's fluted head, added up, averaged over 1/30 s, ≤ 5 N as the median over any 0.1 s |
| `other_cutters_untouched` | no push (`N`) above 0.5 N on the three other cutters |
| `released` | no robot/tool contact with a part, no vacuum hold, in the last row |
| `still` | nut, new collet, new cutter: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.5 N |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part is declared; no suction joint left on |

## 8. Stages
1. `spindle locked`. 2. `nut off` (off its thread and more than 50 mm from the spindle's axis). 3. `stub in the bin`. 4. `old collet in the bin`.
5. `chip in the bin`. 6. `new collet seated`. 7. `cutter at its height` (and let go). 8. `nut tight`. 9. `spindle released`. 10. `done`: every
predicate holds.

## 9. What varies between seeds
All from rng 51000 + seed: fixture (0.50, 0.02) ± 12 mm, yaw ± 10°; key and slit directions 0–360°; nut yaw ± 45°; rack (0.545, −0.245) ± 8 mm and the
new cutter's place in it; tray (0.395, −0.170) and bin (0.36, 0.26) ± 10 mm; chip up to 1.5 mm off the axis, any yaw; the hidden forces of the table above.
Public seed 11; the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (fixture, spindle, nut, collets, cutters, rack, tray, bin, bench, bay) authored in `scene.py`. From the platform image: Poly Haven
`concrete_floor_worn_001` and `empty_warehouse_01` (CC0), the platform's procedural wall image, the RoboDojo Franka (Apache-2.0), NVIDIA SimReady props
`industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- Jaws commanded wide open inside a part saturate both finger drives; the part is then no longer centred between them and is dragged aside when they
  close. A moderate command keeps it centred.
- A tool that closes on a thin shank gets only as much force as the jaw drive's position error gives (about 6 N per millimetre and jaw).
- A guarded stop freezes the compliant arm where it is; inside a bore the hand should be brought back over the axis before the next push.
- The collets and the spindle's bore are rings of convex sectors with many contact pairs: an episode of the reference takes 20–40 minutes of
  wall time when several run side by side.
