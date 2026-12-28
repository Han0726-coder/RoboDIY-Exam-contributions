# Leaking tap: handle, headgear and washer

| Field | Value |
|---|---|
| Setting / robot | Home: the vanity of a bathroom, a pillar tap beside its basin; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×6 (cap pick, long screwdriver bit, two-jaw puller, deep hollow socket, washer hook, washer placer); 12 tool changes, six of them change-backs; `max_prints = 6` |
| Hidden property | the headgear's thread hand and its nut's friction torque (0.8–1.6 N·m); the handle screw's torque (0.08–0.18 N·m); the force that pulls the handle off (25–50 N) and presses it on (25–45 N); the cap's snap forces (6–12 N out, 8–16 N in); how hard the worn washer sticks (2–4 N); O-ring travel (6–10 mm), rolling load (6–10 N), binding load (25–35 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A bathroom (visual: tiles, mirror, bath, towel). The robot stands on a 12 mm riser plate on a vanity top (z = 0.80). A chrome
pillar tap is fixed beside a basin (spout and basin are visual). Heights above the vanity top:
- the body (static): Ø 46 mm to 90 mm; its collar Ø 37 mm inside, 20 mm deep; the headgear's landing at 70 mm; a bore Ø 30 mm down
  to the valve seat at 30 mm, a raised ring Ø 19 / 22 mm, 3 mm above the floor round it, the passage inside it 12 mm deep;
- the worn washer on the seat: Ø 24 × 2.5 mm, hole Ø 9 mm, 10 g, μ 0.25 (combine "min"), up to 0.8 mm off the axis in x and in y;
- the headgear (0.27 kg): a barrel Ø 29 × 28 mm with a tapered foot, a collar Ø 36 × 3 mm, a spindle Ø 9 mm to 37 mm above the
  landing, and round it a captive hex nut 24 mm across flats and 9 mm tall;
- the cross handle (0.34 kg with its screw, μ 0.15, combine "min"), its underside at 93 mm: a hub Ø 30 × 56.5 mm, four arms
  9 × 9 mm to 32 mm from the axis, a socket 14 mm deep for the spindle, a 3 mm web, a well Ø 11 × 35 mm with a captive cheese-head
  screw (Ø 9 mm, slot 2.0 × 2.5 mm) at its bottom, and a recess Ø 22.6 × 4.5 mm for the cap;
- the cap (20 g): a disc Ø 22 × 2 mm on three feet 2.5 mm tall, a notch 7 mm wide from 4.7 mm off its middle to its rim.
Beside the tap: a teal dish (220 × 110 mm inside, 15 mm high), a grey scrap bin (110 × 90 × 45 mm), a white holder (a tube Ø 23 mm,
22 mm high) with the new washer (Ø 24 × 3 mm, hole Ø 12 mm, 10 g). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Headgear and nut (`HeadgearArt`): a floating articulation, the nut on a revolute joint on the barrel with a Coulomb friction torque
  and a one-way stop at its seat (thread hand and torque hidden). The thread's hold is a fixed joint world → barrel (`Thread_<n>`):
  disabled when the nut has been loosened 720°; created again when the headgear, lifted out since, has stood still on its landing for
  0.3 s (within 0.4 mm), or has been turned back by more than 45° while standing there; after that 45° or more of further loosening (and at least 720°) frees it again. There is no axial travel.
- Cartridge O-ring (`ORingGuide`): an annular axial contact under the headgear collar models the rubber lip inside the bore.
  Its spring-loaded follower runs in a groove in the landing. Under pressure its spring rest position advances at most 1 mm
  per 4° of barrel rotation. Either direction rolls the ring. Unloaded rotation gives no advance. PhysX measures the
  headgear–ring net contact push. The guide retracts on seating or cutting and clears the washer bore.
- Handle and screw (`HandleArt`): the same with a right-hand screw. The fixed joint world → handle (`HandleClamp_<n>`) is disabled at
  720° and created again when the handle is home (within 0.6 mm, tilt below 3°) and its screw, at least 360° out at some time since the
  handle is on the splines, is back within 30° of its seat.
- Limescale and spline fit (`SplineFit_<n>`): a D6 joint world → handle: locked about the spindle, as splines are; along the spindle
  (the hidden force) and across it (0.3 N·m) Coulomb friction, made by saturated velocity-0 drives. It exists only while the handle
  is within 10 mm of home on a caught headgear.
- Cap snap (`CapSnap_<n>`): a D6 joint from the handle to the cap keeps the disc square in the recess and leaves lateral motion free.
  The net upward tool load above the hidden pull-out force releases it. The axial drive is capped at that force, with a stop
  at 0.2 mm of play to support the disc during unloading.
  Pressing the cap flush on the screwed-on handle at the hidden snap-in force for 0.1 s engages the snap again.
- Stuck washer (`WasherStick`): a D6 axial stop world → worn washer. Net upward tool load above the hidden stick force releases it.

**Not simulated:** the headgear's jumper pressing the washer on its seat, and the water.

## 2. Goal sentence
"Stop the tap leaking: take off its handle and its headgear, replace the worn washer on the valve seat (the old one into the scrap
bin) and put everything back."

## 3. Design intent
A repair everyone knows, as a chain in which each part physically blocks the next and which has to be undone and redone in order.
Six access problems in one narrow column: a flush cap with a 7 mm notch, a screw 35 mm down an 11 mm well, a stuck slippery handle, a
nut inside a collar with a spindle standing up through it, a flat ring 40 mm down a bore, and laying a ring flat and centred there.
Four of the tools are needed twice, on the way in and on the way out.

## 4. Why the stock gripper fails
The closed fingertips are 18 × 30 mm (35 mm across the corners): they do not fit the cap's notch, the 11 mm well or the 30 mm bore, and opened
round the 24 mm nut they are at least 54 mm across and do not fit the 37 mm collar. On the wet chrome (μ 0.15, "min") their 70 N hold about 21 N, less than the limescale, and the
handle is clamped until its screw is out. `controls/stock_only.py` pries at the notch, twists and pulls the hub, and pulls on two
arms: nothing comes off (cap and handle rise 0.0 mm). `controls/wrong_tool.py` gets the cap out and then uses a screwdriver bit with an ordinary 14 mm shank: it
stands on the edge of the well, its blade more than 20 mm above the screw, which turns 0°. Among the reference's tools none replaces another: the placer's prongs
(8 × 6.4 mm) do not go into the worn washer's 9 mm hole, the hook leaves a ring hanging on edge, the puller's hooks and the
socket do not go down the bore, the driver has nothing to grip with.

The `hard_press.py` control lifts and replaces the cap, then presses it back in with a PA12 bit. The snap can engage despite permanent finish damage.

## 5. Tool structure
Open set: stock fingers T00 plus at most 6 printed designs per episode (60 s each). Reference sequence: T00 → pick → driver → puller →
socket → T00 → hook → placer → T00 → socket → puller → driver → pick. The stock fingers lift the loosened headgear by its spindle.
The reference twists the cartridge as it descends and uses its existing TPU95A pick on the blue-chrome cap.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_washer_in_bin` | its middle inside the bin's walls, below the rim |
| `new_washer_seated` | axis within 1 mm of the seat's, on the seat ring within 0.5 mm, tilt at most 1.5° |
| `headgear_tight` | collar within 0.5 mm of its landing, the thread caught, the nut within 30° of its seat |
| `handle_on` | after having been unclamped: within 1 mm of home, tilt at most 4°, clamped again, its screw within 30° of its seat |
| `cap_in` | after having been out: snapped in, within 1 mm of flush in the handle's recess, tilt in it at most 4° |
| `oring_intact` | no binding push on the O-ring above 20 N; 0.1 s median |
| `chrome_hard_intact`, `chrome_tpu_intact` | no hard contact above 15 N or TPU95A contact above 60 N on the cap; net push per jaw, both jaws added, 0.1 s median |
| `seat_undamaged` | robot push on the seat ring (directly or through a washer it touches) at most 60 N: in each 1/30 s the smaller of the net contact push and the net force at the wrist; median over any 0.1 s |
| `body_undamaged` | robot push on the rest of the tap's body (all of it) at most 150 N, measured in the same way |
| `released_and_still_1s` | for the last ≥ 1 s all the end conditions, no robot contact (> 5 mN) with a part, every part slower than 1 cm/s and 0.1 rad/s (the worn washer: 1 cm/s only) |
| `nothing_dropped` | no contact of a part with the floor above 0.5 N |
| `physics_integrity` | every part dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Cap out (40 mm clear of the tap) → handle off → headgear out → old washer in the bin → new washer on the seat → headgear tight → handle
screwed on → cap in → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(127000 + seed)`): the tap (0.50, 0.05) ± 15 / 20 mm; the handle's yaw ± 44°, the cap's notch any way, the
screw's slot and the nut any way; the dish (0.47, −0.215) ± 12 / 10 mm; the bin (0.35, 0.33) ± 12 mm; the washer holder (0.52, 0.27) ± 15 mm;
the worn washer's place on the seat ± 0.8 mm. Hidden: the values in the table at the top. Public seed 11 (a left-hand headgear).

## 10. Assets and licences
Everything is authored by the scene (this repository, CC-BY-4.0). From the platform image: the RoboDojo Franka (Apache-2.0) and NVIDIA
Skies `hospital_room_4k.hdr` (NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- Long: the reference uses about 1150 s of the 2300 s of simulated time (about 790 s of motion and 360 s for six prints).
- The start of a stroke and the end of the one before can lie 180° apart: a hand that turns the short way round then runs into its
  wrist stop inside the tap's collar (measured: over 1000 N on the body). Long turns have to be walked back in pieces.
- Once the nut is two turns loose the headgear is free and turns with the socket: turning on tells nothing more.
- A socket lifted while it is still wound up on the nut takes the free headgear along; it has to be turned back a few degrees first.
- The fit on the splines is a friction drive, not contact pressure: under the handle's own weight it creeps by hundredths of a millimetre
  per second.
- The washers (10 g) and the cap (20 g) are heavier than real ones (2 to 5 g): steadier in the solver.
- The cap is so light that a hard press needs many solver iterations: it gets 255 instead of 32 while the robot touches it (up to about 200 N tested).
