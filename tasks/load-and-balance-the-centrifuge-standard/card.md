# Centrifuge run: rotor lid, tilted tubes and balance

| Field | Value |
|---|---|
| Setting / robot | Lab: a bench with a centrifuge and a tube rack; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (wing key `wing_key`, suction cup `lid_cup`, thin tongs `gap_tongs`, 45° holder `tilt_holder`, pin `brake_pin`); 7 tool changes, two of them back to the cup and the key; `max_prints = 5` |
| Hidden property | the clocking of the retaining windows relative to the starting ears (28–92° modulo 120°), the phase of the nut's three lead-ins (uniform over 120°), which way the wing nut undoes and its torque (0.6–1.0 N m); the rotor lid's seal (6–11 N); the snap lid's click (8–14 N at its front edge); how deep the bore opposite the balance is (the tube ends 10–13.5 mm proud); the brake button's depth (12–20 mm) and spring (6–14 N at the end) |
| Author | Yunbei Zhang |

## 1. Scenario
One laboratory bench (top z = 0.80; the robot on a 12 mm riser). Nominal places; section 9 gives the ranges.
- **Centrifuge** (static housing 224 × 224 × 145 mm, a 38 mm console in front) at (0.52, 0.10): a chamber Ø190 mm. Its big lid stands open
  behind the chamber, its face 140 mm from the axis, 200 mm tall.
- **Rotor** (rigid, 1.2 kg, on a revolute joint): eight flat faces (a funnel, 45°), each with a bore Ø16.6 mm square to it, the mouths on a
  40 mm radius 70 mm below the deck; a rubber cushion at the bottom of each bore; a rim Ø132 mm for the lid, 20 mm above the mouths; a
  hub with an M8 stud.
- **Rotor lid** (rigid, 0.25 kg): a disc Ø132 × 4 mm, its top 46 mm below the deck, with a recess Ø36 × 20 mm in the middle. In it
  the captive **wing nut** (rigid, 12 g: hub Ø12.4 × 14 mm, wings 31 × 2.5 mm, their top 5 mm below the lid's top; μ 0.15).
- **Tubes** (rigid, 30 g, Ø15 × 60 mm, rim and cap Ø17 mm): the balance (blue) in the rotor, one without a partner (yellow) 90° from it, 12 mm
  proud; the sample (orange) at an inner place of the rack, its snap lid (rigid, 6 g) on a hinge, 10° open.
- **Rack** (static) at (0.40, −0.195): 4 × 5 wells Ø16.6 mm, 20.5 mm apart along x and 23 mm along y (3.5 and 6 mm between the caps), 19 static
  grey-capped tubes; the caps and 14 mm of neck stand above the plate. One free well 36 mm beside the first row.
- A silicone mat Ø160 mm at (0.36, 0.33). A pinhole Ø5 mm in the console, the brake button (Ø4 mm, 3 mm of travel) at its bottom.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- `RotorArt`: the rotor on a revolute joint with a velocity-0 drive: the brake, 6 N m, until the button is pressed; then 2 mN m.
- `NutArt`: the wing nut on a revolute joint on its washer: a velocity-0 drive as friction (the hidden torque while the thread holds, else
  0.03 N m), a stop at the seat and at 1.5 turns in the undoing direction. The captive washer uses the fixed axial anchor `NutHeld`. On replacement the polymer lead rests 1.8 mm proud except in a 16° entry
  window every 120°. The anchor moves down when the loose insert registers, and rises again if it is backed past the window.
  The wings follow the washer through the articulation. The phase is private. More than 14° of tightening excursion under tool contact on a crest strips
  the lead and disables rethreading. Lifting clear releases the washer to its normal height and permits another search if intact.
- `Thread0`–`Thread5`: fixed rotor → lid, the first on at the start. Off once the nut has been undone 360°; the next one is placed at the lid's pose
  and switched on only with an intact, registered lead when the lid sits on its seat (≤ 0.5 mm, ≤ 2 mm off, ≤ 1°) and the undone nut, wherever it stood when the lid was put back, has been turned
  on by 15° (and is below 345°).
- `KeeperFlex` under `/World/Cell/Mech/` couples the 45 g slotted band to the rotor. A single axial spring (2.4 N/mm, 2 N s/m damping, 12 mm travel) represents the three flexible mounts of a stamped spring retainer. The lid ears and the interrupted band are convex collision shapes. The band moves only through contact with the ears. Pulling over 9 N disconnects the mounts permanently. A seated press or a tangential contact contributes no outward load. The lid has 1.1 mm of axial play under the ledges. Three 18° windows pass three 6° ears.
- Each metal wing has a backed lower land and a 1.4 mm thick, 4.8 mm high upper web. More than 21 N of robot contact on either web folds its crown. The upright crown loses its collision face and a bent profile becomes visible. The lower drive land remains.
- `Seal`: D6 rotor → lid, a velocity-0 drive along the axis capped at the hidden seal; off on an upward lift through 3 mm with the robot holding or contacting the lid assembly. Put back, the lid lies loose.
- `CapHinge`: revolute orange tube → its lid. `CapHalf`: locks the lid 10° open; the hook switches it off once a tool has pushed the lid's top with a
  moment above the hidden force × 17 mm for 4 physics steps (17 ms). `CapShut`: locks it shut, switched on when it is down (< 0.8°).
- `Button`: D6 world → button, 3 mm of travel, a spring that starts at half of the hidden force; 1.6 mm in for 0.2 s releases the brake. Above 34 N the switch carrier cracks and can no longer trip the release.

The thin straight barrel of the orange sample buckles under more than 24 N of tool contact below its reinforced rim.
  Buckling reveals white stress creases on the barrel. Carrier failure reveals a split on the button face. Both failures latch permanently. The simulation keeps their rigid collision surfaces.
  Thread, tube and switch damage are recorded in the trace and event log. Joint changes are recorded in `audit_extra`. No pose writes.

## 2. Goal sentence
"Get the centrifuge ready to spin: close the orange tube and put it into the rotor opposite the blue one, move the yellow tube to
the rack, screw the rotor lid back on and release the rotor's brake."

## 3. Design intent
A laboratory routine whose order is physical: the lid covers the rotor and its nut holds the lid; a snap lid left open is out of reach once the
rotor lid is on; the nut can only be worked while the brake holds the rotor. The heart is a change of angle: a tube that stands upright between
neighbours has to go into a bore that leans 45°, deep in a chamber the hand does not enter. The agent has to plan where to re-grip it (the free
well), how the hand and the tool share the 45°, and that the holder has to let go close to the rotor's face. Five prints serve seven jobs.

## 4. Why the stock gripper fails
By size, and tried in `controls/stock_only.py` on the public scene:
- the hand (200 × 63 mm) does not enter the Ø190 mm chamber; the fingertips end 47 mm below it, the wing nut's wings lie 51 mm below the deck.
  Nor would two fingertips (18 × 15 mm each) with the Ø12.4 mm hub between them fit the Ø36 mm recess;
- the rotor lid is 132 mm across and flat; the fingers open 80 mm;
- a fingertip is 15 mm thick; the lanes beside the orange cap are 6 and 3.5 mm;
- the pinhole is 5 mm across.
Shut fingertips may well press the orange snap lid down (its front edge stands 3 mm above the neighbours); 30 mm across, they come to stand on the neighbours'
caps as it shuts, so only a gentle press keeps the 15 N. Alone that gets nowhere.
Not tried: to lift the orange tube by the sides of its raised lid (1.4 mm above the caps beside it), and to let it go high in its bore. The wing nut,
the yellow tube and the brake button would still need printed tools.

`controls/wrong_tool.py`: a wing key of the right shape but 45 mm long: the hand stands on the deck, the prongs end above the wings.

`controls/recorded_handling.py` replays the public trial's shallow engagement and straight lift using replacement prints. `controls/recorded_lift.py` repeats the same lift after positively releasing the thread on the backed lands.

`controls/hurried.py` runs the whole loading sequence with the working designs, closes fully on the tube, immediately tightens the loose nut and pushes the brake pin to a fixed depth.

The reference's tools against each other's jobs, from their sizes (not simulated):
- `gap_tongs` end 46 mm below the hand's face; the highest point of a tube in the rotor lies 55 mm below the deck;
- `tilt_holder` is 37 mm across its open jaws and holds a tube at 45° to the hand: it does not go down the 6 mm lanes, and with the hand leaned 45° it
  would sweep over the neighbours; at the free well there is room;
- `lid_cup` seals only on the rotor lid; `wing_key`'s prongs (7 × 4 mm) and the tongs' ends do not enter the pinhole.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference: T00 → `wing_key` (PA12 flange tool: four prongs either side
of the wings, 100 mm long) → `lid_cup` (TPU95A flange tool: a lip Ø56 mm at z 90, 60 N, centred on the annulus around the recess) → `gap_tongs` (PA12 finger pair:
tips 10 × 2.2 mm with 6 mm pads, 46 mm below the hand) → `tilt_holder` (PA12 finger pair: V-jaws turned 45° with a lip under the rim, on 80 mm legs) →
`lid_cup` → `wing_key` → `brake_pin` (PA12 flange tool: a pin Ø3.2 × 32 mm). Seven tool changes, five prints.

Another way in: `move_hand` can lean the hand (`tilt_deg`), so a long straight finger pair (about 130 mm) on a leaned hand may do a part of the tilted work. At the
bore opposite the balance, which points to the robot, the hand would have to lean over towards the open big lid. Not tried.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `orange_tube_shut` | at the end the lid has clicked and is open ≤ 2° |
| `orange_opposite_the_balance` | the orange tube in the bore opposite the blue tube's; both with their bottoms within 1.5 mm of the cushion, ≤ 2 mm off the bore's axis, axes ≤ 4° off |
| `yellow_in_the_rack` | the yellow tube ≤ 7 mm off the free well's axis (or that of the orange tube's old well), its bottom within 2 mm of the base, tilt ≤ 12° |
| `rotor_lid_screwed_on` | the lid within 0.5 mm of its seat, ≤ 2 mm off the axis, tilt ≤ 1°; on its thread, the nut ≤ 20° from its seat, ear centres ≥ 18° from a window centre |
| `brake_released` | the button has released the brake |
| `rack_not_overloaded` | force of the orange tube on the rack ≤ 60 N (*) |
| `neighbours_left_alone` | robot/tool force on the static tubes (all contacts) ≤ 15 N (*) |
| `wing_crowns_intact` | peak load on either crown ≤ 21 N (*), each crown judged separately |
| `keeper_band_intact` | outward axial ear–band contact ≤ 9 N (*), retaining mounts intact |
| `sample_wall_intact` | robot/tool force on the orange barrel ≤ 24 N (*), both jaw loads summed |
| `nut_lead_intact` | tightening excursion on the high lead ≤ 14° over the three-sample median |
| `button_not_forced` | robot/tool force on the button ≤ 34 N (*), carrier intact |
| `nothing_dropped` | no contact (> 0.05 N) of a tube with the bench or the floor, nor of the rotor lid with the floor |
| `released_and_still_1s` | for the last ≥ 1 s all of these places hold, no robot/tool contact with any part (the rotor included), nothing attached, each part moves ≤ 1 mm |
| `physics_integrity` | the seven parts dynamic with gravity at the end; only declared joints on them; no suction joint left on |

(*) Magnitudes of the signed pair resultants averaged over eight physics steps (1/30 s), followed by a sliding three-sample median.
The keeper uses the outward projection of the signed ear–band resultant along the rotor axis. The two jaw carriages count separately, as does each grey tube. The rack load uses the orange–rack pair's recorded `N`.

## 8. Stages
Rotor lid off (25 mm up) → orange tube shut → orange tube opposite the balance → yellow tube in the rack → rotor lid screwed on → brake released → done. A
stage is a state of the world, so jobs done in another order count when their turn comes.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(310000 + seed)`): the centrifuge's, the rack's and the mat's places (± 8 to 10 mm), the rotor's turn (the bore opposite the balance
points 180° ± 25°), the yellow tube's side, the orange tube's place (6 inner ones) and its hinge's direction (any), the free well's column (3), the pinhole along the
console (± 80 mm), the wing nut's turn. Hidden: the values listed at the top, uniform in their ranges.

## 10. Assets and licences
Everything on the bench is authored by the scene (this repository, CC-BY-4.0); the backdrop is that of the laboratory tasks (NVIDIA HDRI and SimReady props from the image).
The Franka Panda is the robot of the platform.

## 11. Risks
- The holds are joints: thread, seal and snap lid let go all at once; the nut does not rise on its thread.
- The brake released, "turns freely" means a 2 mN m friction drive; nothing spins the rotor, and the verifier does not measure an imbalance: it checks where the tubes are.
- The snap lid weighs 6 g and the tubes 30 g with raised inertia, for solver stability.
- The vacuum model seals wherever the cup's rim finds the lid's flat top, also with the recess inside a wide cup.
- The tubes are drawn opaque. Printed tools are rigid in the simulator; the tongs' 2.2 mm tips would flex a little.
