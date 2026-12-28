# Robot vacuum service: brush guard, roller, hair ring and front wheel

| Field | Value |
|---|---|
| Setting / robot | Home: a table in a living room; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (two-prong fork `latch_fork`, tongs `roller_tongs`, thin fork `hair_fork`, puller `wheel_puller`, tweezers `pebble_tweezers`); 9 tool changes; `max_prints = 5` |
| Hidden property | how hard the latches push back (8–16 N each at the release), the hair grips the shaft (6–15 N), the wheel's snap holds (12–25 N), the wheel (10–18 N) and the guard (14–24 N) must be pressed until they click. The drive angle and the spindle index after stripping are hidden |
| Author | Yunbei Zhang |

## 1. Scenario
A table (top z = 0.80; the robot on a 12 mm riser). Positions are nominal; section 9 gives the ranges.
- **Vacuum** (static): Ø330 × 98 mm, upside down on a 12 mm stand, its underside at z = 0.91; the middle of the guard at (0.515, 0.105). In the
  underside: a recess 202 × 118 × 3 mm for the guard; a bed 189 × 38 × 42 mm for the roller with the drive (a square socket 11 mm
  wide and 10 mm deep, 1 mm lead-in, turned by a random angle) at the end nearer to the robot and an open cradle at the other; the wheel's socket
  40 × 44 × 22 mm, in its floor a well 18 × 22 mm down to 42 mm.
- **Guard** (rigid, 0.16 kg): 200 × 116 × 4 mm, a rib 64 × 12 mm and 14 mm tall, two towers with slots 7 × 14 mm, 18 mm deep, 100 mm apart.
  Under each slot a **latch button** (rigid, 30 g, 4 mm of travel).
- **Roller** (rigid, 0.16 kg, 170 mm long): square end 10 × 10 × 10 mm, a groove Ø10 × 6 mm, collars Ø18 (14 and 22 mm long), bristles
  Ø34 × 88 mm, shaft end Ø10 × 27 mm. On the shaft, 4.6 mm behind the collar, the **hair ring** (rigid, 20 g, Ø16 × 6 mm).
- **Wheel unit** (rigid, 60 g): 36 × 40 × 22 mm; an axle bridge 16 × 10 × 8 mm, open underneath, between two pockets 16 × 12 mm.
- **Pebble** (rigid, 5 g): about 9 × 8 × 7 mm, on the well's floor.
- **Roller stand** (static) at (0.415, −0.14): V-blocks for the groove (3 mm thick: it keeps the roller from sliding) and for the outer
  collar, axis 62 mm above the table, two cheeks 23 mm apart beside the hair; the **bin** (static, 100 × 90 × 36 mm) under the shaft's end; the **mat**
  (static, 300 × 150 mm) at (0.475, −0.335).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`); the runtime hook switches them from measured states only and logs each
change in `audit.json`:
- `LatchA`, `LatchB`: prismatic joints world → button with a spring drive (hidden stiffness);
- `GuardLock`: every axis of the guard locked; taken off when both buttons are 2.5 mm down at once. `GuardSpring`: then lifts it 5 mm, sideways and
  turns locked, until it has been lifted 8 mm; pushed down again before that it meets the force of `GuardPress` and clicks. `GuardPress`: back within 5 mm of its seat a spring pushes it up (the hidden force at the seat); within
  0.4 mm of the seat it clicks: a new `GuardLock`;
- `WheelSnap`: a D6 joint world → wheel with a yielding axial spring and weak rocking springs. Its hidden pull is reached at 1.8 mm of extension. An uneven pull rocks it about the socket floor. `WheelPress` and a new
  `WheelSnap` on the way back, within 3 mm and 0.4 mm. Guard and wheel click either way round (they are the same after half a turn),
  the wheel in every pose its socket allows (up to 6° turned);
- `HairGrip`: a D6 joint roller → ring, every axis locked but ± 2° of cant. The hook measures the push on the ring along the shaft (contact and friction) on
  either side of it (mean over 1/30 s) and takes the joint off when twice the weaker side's push reaches the hidden force: pushed on one side only, the ring
  cants and jams. `HairSlide`: then a slide along the shaft with 2 N of drag at most, until the ring has passed the shaft's end.

- `SpindleIndex` is a roller-to-square revolute joint. When the ring clears, stored twist turns the square through a seeded
  angle of 12–45° in either direction. On reaching its detent it holds. The square and the fixed hub have real colliders.
  `SocketDrag` supplies 2.3 N of axial sliding resistance inside the cleaned socket.
- Wheel hook damage and socket rounding are permanent material-damage flags. The evaluator preserves service-stage credit
  after damage. Hook tilt comes from the wheel pose. Axial load comes from the socket–spindle pair's net normal impulse.

The tufts, the side wheels, the plates and the room are visual only.

## 2. Goal sentence
"Service the robot vacuum: take the ring of hair off its brush roller and the pebble out of its front wheel's socket, both into the bin,
and put the wheel, the roller and the brush guard back."

## 3. Design intent
A household service job as a chain: the guard covers the roller, the hair can be pushed off only once the roller lies in the stand, the
pebble lies under the wheel, and everything has to go back in an order the parts allow. Each step asks for its own tool for a reason one
can see. The agent plans five prints in one episode without resets, keeps a long part level through a 2 mm gap, finds the square index again by light axial probes, and holds back its force on the bristles and the latches.

## 4. Why the stock gripper fails
Measured by `controls/stock_only.py` (public scene):
- a fingertip is 18 × 15 mm, a latch slot 7 × 14 mm: closed, square and turned by 90°, the fingertips stop on the tower's rim, 21 mm above where they would
  have to push; the two slots are 100 mm apart, the jaws open to 80 mm;
- the guard held by its rib and pulled up stays on its latches (0.00 mm), and the roller and the hair are under it;
- the wheel is flush with 2 mm of gap, its pockets are 16 × 12 mm: at three jaw openings and two angles the fingertips stop on its top; it does not move.

Further down the chain, by their sizes (not simulated with the stock fingers): beside the collars there are 10 mm to the bed's wall, 14 and 22 mm of collar and
bristles that may not be squeezed: a fingertip is 15 mm thick and does not go in beside either collar; the gap behind the hair is 4.6 mm; the well is 18 × 22 mm, the closed pair of fingertips 18 × 30 mm. The stock
fingers do carry the loose guard, as in the reference.

`controls/wrong_tool.py`: a poker with one prong pushes either latch to 3.4 mm (it lets go at 2.5 mm), but one at a time: the guard does not move.

With one exception no tool of the reference does another one's step. Tried in development on the public scene: the closed pebble tweezers against the hair from one
side of the shaft: with up to 49 N the ring cants and stays (0.3 mm); opened round the shaft, their 5 mm wide blades stop on the collar and the ring, 10 mm too high.
The exception: closed hard on the ring's rim, one blade on either side, they drag it off by friction where it holds weakly (public scene: 6.2 N); their friction
gives at most about 14 N, the ring holds 6 to 15 N. By sizes and forces, not simulated, the stock fingers could do the same, but only with the roller laid about 8 to 14 mm out of its place in the stand, toward the bin: in its place the cheeks keep them off the ring. By their sizes, not simulated: the tongs' tips are 8 mm wide and do not enter the 7 mm slots; the puller's hooks open to 7 mm at most inside the well, the pebble is
8 to 9 mm; the forks do not grip; the tweezers have no hooks for the axle bridge and take one collar only.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference: T00 → `latch_fork` (PA12 flange
tool, two prongs 7 × 4.6 × 30 mm, 100 mm apart) → T00 → `roller_tongs` (PA12 finger pair, two notched tips per jaw, 102 mm apart) → `hair_fork`
(PA12 flange tool, two tines 2.6 mm thick) → `wheel_puller` (PA12 finger pair, hooks and shoulders for the axle bridge) →
`pebble_tweezers` (TPU95A finger pair, blades 5 × 1.8 mm, 49 mm long) → `wheel_puller` → `roller_tongs` → T00. Nine tool changes, five prints.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `guard_on_and_latched` | at the end ≤ 0.8 mm from its seat's height, ≤ 2 mm off, tilt ≤ 1.5°, latched |
| `roller_in_the_drive` | at the end its square end ≥ 5 mm deep in the socket (≤ 10.5 mm), its axis ≤ 1.5 mm off, tilt ≤ 2° |
| `wheel_clicked_in` | at the end ≤ 0.8 mm from flush, ≤ 3 mm off, tilt ≤ 2°, latched |
| `hair_ring_in_the_bin`, `pebble_in_the_bin` | at the end inside the bin, −2 to 30 mm above its floor |
| `latches_not_forced` | the robot's force on either button ≤ 60 N: per 1/30 s the smaller of the contact force and the net force at the wrist, median over any 0.1 s |
| `bristles_not_squeezed` | the robot's contacts on the bristles together ≤ 15 N (median over any 0.1 s) |
| `released_and_still_1s` | for the last ≥ 1 s all places hold, no robot/tool contact with any part, every part below 10 mm/s and 0.1 rad/s |
| `wheel_hooks_intact` | tilt ≤2.5° while snapped or while pressing home above 10 N (net downward load, 0.1 s median) |
| `drive_socket_intact` | out-of-line axial square/socket load ≤12 N (0.1 s median) |
| `nothing_dropped` | no contact (> 0.5 N) of a part with the floor |
| `physics_integrity` | the eight rigid bodies dynamic with gravity at the end; only declared joints on them |

## 8. Stages
Guard off → roller out → hair ring in the bin → wheel out → pebble in the bin → wheel back in → roller back in → guard back on → done. "Off" and
"out" mean 50 mm from its place. A stage is a state of the world and counts from the time the stage it needs was reached: guard off → roller out → hair ring in the bin → roller back
in → guard back on, and, independent of these, wheel out → pebble in the bin → wheel back in. "Done" is success.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(310000 + seed)`): the vacuum (± 12 mm, ± 8°), the stand with the bin (± 10 and ± 6 mm, ± 4°), the mat (± 10 and ± 6 mm),
the drive's angle (± 45°, all there is for a square), the pebble in the well (± 1 and ± 1.5 mm, any turn). Hidden: the five forces at the top, uniform in
their ranges.

## 10. Assets and licences
Everything on the table is authored by the scene (this repository, CC-BY-4.0). The room is authored too, lit by an NVIDIA HDRI from the image.
The Franka Panda is the robot of the platform.

## 11. Risks
- The latches, the snaps and the hair's grip are joints switched by a hook at 30 Hz, not contact mechanics: they let go and click all at once.
- "Cants and jams" is a rule on the measured push on the two sides of the ring; the ring itself is rigid.
- The square end is a separate dynamic body. The spring and detent approximate release of shaft twist. The damage flags
  model permanent loss of serviceability while keeping the post-damage geometry usable for partial credit.
- The neck and the collars are native cylinder shapes: as convex hulls their flats kept the roller from rolling.
- The guard clicks 0.3 to 0.4 mm above its seat and stays there (the limit is 0.8 mm).
- Hair ring (20 g) and pebble (5 g) are heavier than real ones, for a steady solver. Printed tools are rigid in the simulator; real 1.8 mm blades would flex.
- The bristles are a rigid cylinder; "squeezed" is a limit on the contact force.
