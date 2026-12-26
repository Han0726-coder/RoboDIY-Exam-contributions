# Server node repair: cable, cover, memory and jumper

| Field | Value |
|---|---|
| Setting / robot | Electronics: ESD service bench in a warehouse bay; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (thin fingers with thumbs `net_fingers`, screwdriver bit `driver`, vacuum cup `cup`, memory fork `dimm_fork`, tweezers `jumper_tweezers`); 9 tool changes; `max_prints = 5` |
| Hidden property | each screw's thread hand; the screws' friction torque (0.35–0.60 N·m); the label's spot; the jack's grip (12–22 N); the levers' release angle (12–20°) and spring; the slot's push (12–24 N); the jumper cap's grip (1.0–2.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
ESD worktop z = 0.78, the robot on a riser plate at the origin, its tool station at (−0.02, −0.60). The node (static) is an
open steel box, 260 × 360 × 66 mm with 4 mm walls, at (0.50, 0.00) ± 12 mm. Its cover (250 × 350 × 3 mm, 0.33 kg: aluminium
composite sheet, μ 0.35) lies on a 6 mm ledge in a recess of the rim, 1.2 mm deep, whose sides are 45° slopes (slippery trim, μ
0.15) that start 1.3 mm from the cover's edges; its top is 1.8 mm above the rim. It has an open notch (17 mm wide) round each
screw and a 60 × 25 mm paper label (a collider named `Label`: the platform's seal check fails on it).

- **Ports** in the wall facing −y: four at 14.5 mm pitch, their axis 22 mm above the bench; pockets 16 mm deep, 12.3 × 8.4 mm,
  with 1.2 mm lead-in chamfers, built from static blocks (the floor under them its own collider, `jack floor`). Three static
  cables and the blue one (port 1 or 2 of 0–3), a 40 g rigid body: a plug (15 mm in the jack, 11.7 × 8 mm), a boot (24.5 mm,
  μ 0.15 "min"), a latch pad on it (11 mm wide, its top 8 mm above the axis, a compliant contact of 8 N/mm), 50 mm of
  straight cable (6.5 mm square collider, μ 0.7). The cables' bends are visual only. A cable rest (36 × 30 × 17.5 mm)
  carries the unplugged plug at the ports' height.
- **Screws** at the middle of the long sides: Ø 10 mm slotted heads (slot 2.0 × 2.5 mm), 0.5 mm below the cover's top, 1.3 mm above the rim (so the cover, pushed up the
  slope, still runs against them).
- **Memory**: four slots 10 mm apart along y, 145 mm long, 8 mm tall, with lead-in chamfers; sticks 133.35 × 2.6 × 31.25 mm,
  5 mm deep in them, so 7.4 mm between two sticks. Three are static; the failed one (red mark, slot 1 or 2 of 0–3) and the
  new one (green mark, upright in a stand on the bench) are 30 g rigid bodies. The lever tabs reach 91 mm from the slot's middle;
  their colliders are four rods side by side (within 0.2 mm of the flat top that is seen).
- **Jumper**: a 3-pin header (2.54 mm pitch) in the middle of an 11 mm lane between a heatsink (25 mm tall) and five
  capacitors (12 mm tall); the cap (5.0 × 2.5 × 6.0 mm, 2 g, μ 0.45) on pins 1-2; the pins are visual (inside the cap).
- A red bin (100 × 190 mm inside, 30 mm tall) and the cover's taped place (visual).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`), switched by the runtime hook from measured states only;
every switch is in the audit and the main ones are events:
- `JackHold`: a D6 joint world → plug that resists only pull-out. Break force 1e4 N, or the hidden grip while the robot or a
  tool pushes the latch pad with at least 3 N (measured from the contact points). When the loose plug is within 1 mm of its
  seat with less than 3 N on the pad, a new such joint is made (`JackHold_<n>`): the click.
- `Screw0`, `Screw1`: fixed-base articulations, a revolute joint with a Coulomb friction torque and a one-sided stop at the
  seat; no axial travel.
- `CoverClamp`: a fixed joint world → cover, switched off once the plug is out (16 mm) and both screws are loosened ≥ 360° (the
  interlock and the screws); a new one is made when the cover is seated and both screws are within 30° of their seat.
- `LeverAHinge`, `LeverBHinge`: the end levers of the failed stick's slot, free bodies on revolute joints (0–35°) with a spring
  toward closed. They do not collide with the sticks or their slot.
- `StickLock`, `StickEject`: the failed stick is locked until both levers are open past the hidden angle at once; then a spring
  lifts it 4 mm (guided until it is 6 mm up) and the levers' springs act toward 30° (over centre: they stay open).
- `StickInsert`, `StickLatch`: over the new stick's last 4.5 mm a spring pushes it up, to 12–24 N (hidden) when home; within
  0.6 mm of its seat, tilted at most 2° and with its ends inside the slot's (5.8 mm of play to either side) it is held by a
  fixed joint and the levers' springs act toward closed again.
- `PinGrip`: a fixed joint world → cap that breaks at the hidden grip (a pull or a push of 1.0–2.5 N, in any direction).

Simplifications: the new stick's notch is not modelled (either way round fits); the cap holds on pins 2-3 by standing there.

## 2. Goal sentence
"Repair the server node: unplug its blue network cable, take the cover off, replace the failed memory stick (red mark) by the
new one (green mark) and put the failed one into the red bin, move the jumper from pins 1-2 to pins 2-3, then put the cover
back, screw it down and plug the blue cable in again."

## 3. Design intent
A field technician's whole job instead of one trick of it: eight dependent steps whose order is physical (the interlock and
the screws hold the cover, the cover hides the memory and the jumper, the failed stick fills the slot), then the same
fasteners in reverse. It asks for a set of tools chosen for the whole job within five prints (one pair of fingers serves the
cable and the memory), for thread hands, angles and forces found by touch, and for keeping the state of the world straight
over nine tool changes.

## 4. Why the stock gripper fails (measured)
The stock fingertips are 18 mm wide and 15 mm thick (closed, the pair is 18 × 30 mm). They do not enter the 8 mm gaps between the cables, the 7.4 mm gaps
between the sticks or the 11 mm lane beside the jumper; the lever tabs are 176 mm apart and the jaws open 80 mm; the cover
is wider than the jaws open and lies flat on its ledge (pushed 40 mm against its edge with the closed fingertips once it was
free, it moved at most 4.2 mm and stopped on the screw heads); a closed fingertip does not turn a 2 mm slot. `controls/stock_only.py` (the cable gripped
from above and pulled, the latch pressed and dragged, a screw head turned, the cover pinched) leaves the plug at 0.0 mm, both
screws at 0° and the cover held. `controls/wrong_tool.py` uses thin blades without thumb bars: they grip the blue cable, but
nothing holds the latch down, and the plug stays at 0.0 mm; with it in, the interlock keeps the cover.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference: T00 → D:net_fingers →
D:driver → D:cup → D:dimm_fork → D:net_fingers → D:jumper_tweezers → D:cup → D:driver → D:net_fingers. Why each is needed:
two thin blades and something on the latch at once (cable), and a shoulder over the stick's top edge (the jaws push only a
few newtons on a 2.6 mm stick, far less than the slot's push); a blade in the slot (screws); suction (flat cover, no edge to grip); two
points 176 mm apart pressed at once (levers); blades that fit an 11 mm lane under a hand that stays above the 66 mm walls
(jumper).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cable_was_unplugged` | the blue plug ≥ 16 mm out of its jack at some time |
| `cover_was_off` | the cover's centre ≥ 100 mm sideways from its seat at some time |
| `failed_stick_in_bin` | its middle inside the bin's inner footprint, below the rim |
| `new_stick_latched` | held in the slot, lower edge within 1 mm of its seat, tilt ≤ 3° |
| `jumper_on_pins_2_3` | lifted ≥ 6.5 mm at some time; middle within 0.5 mm of pins 2-3's middle, bottom within 0.5 mm of the base, turned ≤ 10°, tilted ≤ 5° |
| `cover_closed` | within 2 mm sideways, 0.8 mm in height, tilt ≤ 1°, yaw ≤ 2° (mod 180°) of its seat |
| `screws_tight` | both within 30° of their seat, the cover held again after having been free |
| `cable_latched` | the plug latched, at most 1.5 mm from its seat |
| `levers_not_forced` | push (`N`) of the robot and its tools on either lever ≤ 40 N (the median over any 0.1 s) |
| `jack_not_overloaded` | push (`N`) of the plug on the jack's floor (the wall below the ports belongs to it) ≤ 50 N (the median over any 0.1 s) |
| `nothing_dropped` | no contact of a part with the floor (from 0.5 N, or the part's weight if that is less) |
| `released_and_still_1s` | for the last ≥ 1 s all end states hold, no robot/tool contact with a part (from 0.5 N, or its weight if that is less), no vacuum, every part < 1 cm/s and < 0.2 rad/s |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part declared; no suction joint left on |

## 8. Stages
cable unplugged → cover off → failed stick released → failed stick in the bin → new stick latched → jumper on pins 2-3 → cover
screwed down → cable plugged in → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(152000 + seed)`): the node ± 12 mm, the blue port (1 or 2), the other cables' colours, the
failed slot (1 or 2), the header ± 4 / ± 6 mm in the node, the cable rest ± 12 / ± 10 mm, the stand ± 12 mm and ± 8°, the bin
± 10 / ± 12 mm, the label ± 25 / ± 40 mm, the slots' yaw ± 90°, and the hidden values of the table above.

## 10. Assets and licences
The node, its parts and the bench parts are authored in `scene.py` (this repository, CC-BY-4.0); the bay and the bench are
those of the electronics cell (SimReady shelving, totes and drums from the image, NVIDIA Isaac Sim additional software and
materials terms; Poly Haven concrete texture and warehouse HDRI, CC0). The Franka Panda arm is the robot of the platform.

## 11. Risks
- The jumper's grip (up to 2.5 N) needs a firm hold: PA12 tweezers closed all the way slip at 5.2 N, closed only to 1.5 mm at
  2.2 N.
- The arm is compliant: pressing the stick home, the hand gives way sideways by about a millimetre; pressed in many tiny steps
  the stick leaned out of the fingers in development. A few longer moves with the drift taken out press it in upright.
- Contact forces spike when the arm moves. The force limits are therefore judged on the push averaged over 1/30 s, as the
  median over 0.1 s.
- The plug tips over the jack's edge: its floor carries about 1.5 times a push on the latch and about 5 times a push on the
  cable 60 mm from the wall. The instruction says so.
- The plug clicks within 1 mm of its seat; the reference reaches 0.7–0.95 mm when it clicks (the verifier allows 1.5 mm).
- The levers are pressed with about 3 N (limit 40 N).
- Lifting the cover in small steps: every move starts from the measured pose, and the hand jerks up to 1 mm sideways and a few
  tenths of a millimetre down at its start. In the first version the cover (0.70 kg) lay 3 mm deep between upright walls with
  1 mm of play; it ran against a wall and the rigid suction joint broke in 10 of 19 lifts by 1-2 mm steps. A shallow
  recess with sloped sides cured the lifts near the cover's middle; 70 mm off the middle the tilted sheet's far edge still
  struck the ledge at 0.70 kg (all 6 lifts lost), at 0.33 kg it does not. Now 24 of 24 lifts by small steps hold (four
  spots, the cover at 0 to 0.7 of its play to either side) and 5 of 5 covers put back by small steps with errors of up to 0.8 mm
  and 0.2° end within 1 mm of the seat. The closing tolerances did not change: they tell a cover in its recess (at most 1.8 mm
  off) from one that lies on the rim (at least 2.5 mm off).
