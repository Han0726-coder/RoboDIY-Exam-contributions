# Coffee grinder service: hopper, adjusting ring and burr

| Field | Value |
|---|---|
| Setting and robot | Café kitchen counter, fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz with TGS |
| DIY | Six prints, ten mounts including four changes back to earlier tools |
| Hidden properties | Bayonet direction, adjuster thread hand, residue pull-out force |
| Author | Yunbei Zhang |

## 1. Scenario

A fixed grinder body carries a 175 g hopper with a 110 mm collar and four torque dogs. Its 65 g cover is 95 mm across, 3.5 mm thick and flush inside the retaining lip. A 28 mm paper price sticker interrupts the smooth face. Underneath, a 140 g adjuster lies 23 mm below the grinder rim. Two 9 mm holes 44 mm apart flank its central lifting port. A 10 g stone lies in the 28 mm throat, about 60 mm below the burr face. Each steel burr weighs 112 g and measures 60 × 34 × 8 mm across its outside diameter, bore and thickness. A notch in its outer sweep accepts a 3.6 mm locating pin.

**Declared mechanisms.** The grinder uses world-to-part D6 guides under `/World/Cell/Mech/`. The `hopperSeat` bayonet allows axial play and a one-sided turn to release at nominally 40°. The `ringSeat` guide has a stop at the seated end. The `ringThread` guide takes over beyond 75° so the part can make a full revolution and switches back below 45° on return. Only one adjuster guide is active at a time. A damped axial drive follows the measured rotation at 2 mm per revolution over 3 mm of travel. The guides apply capped rotational drag of 0.065 N·m for the hopper and 0.035 N·m for the ring. Each releases within 0.65° of its travel limit. A free part rests 1.6 mm below its seated height. It is caught again within 4 mm of the axis, tilted under 2.5° and between −2.5 and +3.8 mm of the seated height: at once when it was taken away and comes back within 9° of the entry, or when it is turned at least 5° towards closed through the entry. The guide takes it up where it lies, lifts it up to 1 mm clear within 1/3 s, and brings it to the axis at 3 mm/s and to the nominal height over the remaining turn. While it takes the ring up, the drag is 1 N·m so that the tool still holding it does not spin it. Invisible round feet, 0.1 mm proud of the undersides of the ring (8) and the new burr (12), keep their edges off the seams between the grinder's collision pieces. At the entry the hopper is released again by 3° of opening turn, the ring by 10°. For 1/3 s after a guide change the jolt of the change does not count as a turn. Guide changes are recorded as events.

The `CoffeeResidue` joint resists axial extraction of the original burr and breaks at 32–36 N. Gravity, collision and friction govern the loose parts and the new burr. The worn burr uses multiplicative friction, with steel coefficients 0.70 static and 0.64 sliding. The short rubber lands retain more traction than the long nylon tips. The price label has its own collider so the platform's vacuum rim probes detect porous paper.

## 2. Goal sentence

Replace the worn upper burr, remove the pebble, and return the grinder to service.

## 3. Design intent

The early parts must be stored where the arm can recover them for reassembly. The bayonet and thread each have an independent hidden hand. The long thread exceeds the wrist's range. Once the opening is clear, the robot must retrieve a small loose object at depth, break an axial hold and register the replacement's notch on a pin.

## 4. Why the stock gripper fails

The cover sits inside a rim with 5 mm radial clearance. A stock finger, 15 mm thick and 18 mm wide at its tip, cannot enter that gap, and the 95 mm cover exceeds the 80 mm stroke. The 110 mm collar exceeds the stroke too, but the stock fingers can turn and lift the hopper by spreading against its dogs from inside. The 9 mm pin holes and deep 28 mm throat exclude a stock pinch. At the burr, the stock fingers reach only 2 to 4 mm into the 34 mm bore, and their hard pads slip out against the hold of the dried coffee: in seven tries, straight and tilted by 8°, the burr did not move. The stock control approaches from two orthogonal directions, closes on the lid and tests the lift. A second control uses a 20 mm vacuum lip with a 118 mm anti-tilt face just behind it. On the smooth part of the cover its guard bridges the raised hopper rim. At the centre its lip meets the price sticker. In the public controls the two stock pinches produced 0 mm of lift. All four guarded-cup attempts failed to seal. On the central attempt six probes hit paper and two found a gap.

## 5. Tool structure

Open-set printer, six designs at 60 s each. The sequence runs from the lid cup through the internal hopper wrench, pin spanner, undercut ring lifter, tweezers and burr expander. The expander handles both burrs. Reassembly uses the ring lifter, spanner, wrench and cup again.

## 6. Reference solution

On the public development episode, the reference used 555.46 s of robot motion and service plus 360 s of printing. The installed burr finished 0.103 mm off axis with 0.091° of notch error. The final adjuster and hopper were 0.586° and 0.025° from their seats. Peak three-sample median forces were 0.00 N on the housing and 11.86 N on the cover. The reference program, printable designs and control programs are in the private package.

## 7. Success predicates

| Number | Recorded condition |
|---|---|
| 1–3 | Lid and unlocked hopper released on their respective mats, disengaged adjuster released on its tray supports. Centre within 12 mm, height within 3 mm, tilt at most 5°. |
| 4–5 | Stone in its bin within 23 mm of centre, old burr in scrap within 19 mm. Their underside centres are −1 to +17 mm from the bin floors. |
| 6 | Replacement axis within 1.5 mm, shoulder height within 0.8 mm, tilt at most 2° and notch error at most 6°. |
| 7–8 | Engaged adjuster and bayonet within 6° and 5° of their respective seats. Axis within 1.5 mm, height within 1 mm and tilt at most 2°. |
| 9 | Lid within 3 mm of hopper axis and 1.5 mm of land, tilt at most 2°. |
| 10 | At most 100 N on the grinder body: per 30 Hz row the smaller of the robot/tool contact force on it and the net wrist force. At most 50 N of contact force on the lid. Three-row rolling median of each, whole episode. |
| 11 | All six parts remain off the floor. |
| 12 | Final fitted and disposal states hold for 1 s, vacuum released, no robot or tool contact with any part above 5 mN. Displacement at most 2 mm and rotation at most 2° from start of window. |
| 13 | All tracked bodies remain dynamic with gravity. All part joints are declared and suction is released. |

## 8. Stages

Lid on mat → hopper on mat → ring in tray → pebble in bin → worn burr in scrap → new burr on pin → ring seated → hopper locked → lid on → done. The verifier credits a state only at or after the moment the one before it was reached.

## 9. What varies between seeds

The seeded generator varies the grinder centre by up to 16 mm per coordinate, destinations by up to 8 mm and initial index and burr orientations within ±18°. It draws the two turning directions independently and the pull-out force uniformly from 32 to 36 N.

## 10. Assets and licences

The grinder, kitchen, parts, dishes and tools are procedural geometry. The kitchen and station use the platform's kitchen-counter scene helpers. The RoboDojo Franka is Apache-2.0. The NVIDIA hospital-room HDRI uses the Isaac Sim additional software and materials terms. Task content is CC BY 4.0.

## 11. Risks

A lip that bridges the price sticker or hopper rim loses its seal. Inserting the spanner while the wrist is still indexing can put a pin on the adjuster face. A carried burr can hang on the locating pin until its notch is aligned. The axial thread drive and residue joint approximate the thread and coffee adhesion.
