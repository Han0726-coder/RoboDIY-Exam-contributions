# Coffee grinder service: hopper, adjusting ring and burr

| Field | Value |
|---|---|
| Setting and robot | Café kitchen counter, fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz with TGS |
| DIY | Five prints, ten mounts including two stock-finger mounts |
| Hidden properties | Bayonet direction, adjuster thread hand, residue pull-out force, replacement burr contact angle, release-spring force |
| Author | Yunbei Zhang |

## 1. Scenario

A fixed grinder body carries a 175 g hopper with a 110 mm collar and four torque dogs. Its 65 g cover is 95 mm across, 3.5 mm thick and flush inside the retaining lip. A 28 mm paper price sticker interrupts the smooth face. Underneath, a 140 g adjuster lies 23 mm below the grinder rim. Two 9 mm holes 44 mm apart flank its central lifting port. A 10 g stone lies in the 28 mm throat, about 60 mm below the burr face. Each burr weighs 112 g and measures 60 × 34 × 8 mm across its outside diameter, bore and thickness. The worn burr is steel and the white replacement is ceramic. A notch in the outer sweep accepts a 3.6 mm locating pin.

**Declared mechanisms.** The grinder uses world-to-part D6 guides under `/World/Cell/Mech/`. The `hopperSeat` bayonet allows axial play and a one-sided turn to release at nominally 40°. The `ringSeat` guide has a D6 angular limit at the seated end. When the adjuster catches over the installed replacement, the seat frame rotates to the seeded contact angle. This limit represents contact of the burr cutting faces inside the assembly. The housing index, free thread and entry remain at their original angles. The `ringThread` guide takes over beyond 75° from the active stop so the part can make a full revolution and switches back below 45° from that stop on return. Only one adjuster guide is active at a time. A damped axial drive follows the measured rotation at 2 mm per revolution over 3 mm of travel. The guides apply capped rotational drag of 0.065 N·m for the hopper and 0.035 N·m for the original ring assembly. On the replacement the ring bears a running drag of 0.40 N·m. Each releases within 0.65° of its travel limit. A free part rests 1.6 mm below its seated height. It is caught again within 4 mm of the axis, tilted under 2.5° and between −2.5 and +3.8 mm of the seated height: at once when it was taken away and comes back within 9° of the entry, or when it is turned at least 5° towards closed through the entry. The guide takes it up where it lies, lifts it up to 1 mm clear within 1/3 s, and brings it to the axis at 3 mm/s and to the nominal height over the remaining turn. While it takes the ring up, the drag is 1 N·m so that the tool still holding it does not spin it. Invisible round feet, 0.1 mm proud of the undersides of the ring (8) and the new burr (12), keep their edges off the seams between the grinder's collision pieces. At the entry the hopper is released again by 3° of opening turn, the ring by 10°. For 1/3 s after a guide change the jolt of the change does not count as a turn. Guide changes are recorded as events.

The brass-headed release pin has its own 25 g rigid body and a world-to-pin `PinSlide` prismatic joint, with upward preload, 750 N/m spring stiffness, 8 N·s/m damping and 7 mm of travel. Its polished 12 mm head sits on a guide boss outside the hopper sweep at a 64 mm radius. Its stem and bushing depict the prismatic guide; the head is the contact surface. At 2.5 mm down the measured pin pose releases the `RingLock` twist constraint. As the pin rises past that point the constraint captures the current ring angle in either direction. It is inactive for a detached ring. The joint never drives the ring to an indexed angle. Applied locked torque above 6.0 N·m or contact load on the pin above 40 N bends it permanently in grading. Both use the three-row rolling median.

The `CoffeeResidue` joint resists axial extraction of the original burr and breaks at 32–36 N. Gravity, collision and friction govern the loose parts and the new burr. The 1.5 mm nominal radial pocket clearance and rounded feet let the aligned burr settle under gravity. The record grades irreversible damage from direct load or closing torque. It preserves each jaw as a separate contact body. The worn burr uses multiplicative friction, with steel coefficients 0.70 static and 0.64 sliding. The short rubber lands retain more traction than the long nylon tips. The price label has its own collider so the platform's vacuum rim probes detect porous paper.

## 2. Goal sentence

Replace the worn upper burr, remove the pebble, and return the grinder to service.

## 3. Design intent

The early parts must be stored where the arm can recover them for reassembly. The bayonet and thread each have an independent hidden hand. The long thread exceeds the wrist's range. Once the opening is clear, the robot must retrieve a small loose object at depth, break an axial hold and register the replacement's notch on a pin without crushing it. The replacement shifts the point where the burr faces meet. The mechanic must feel for contact and reverse the actual ring through a quarter turn.

## 4. Why the stock gripper fails

The cover sits inside a rim with 5 mm radial clearance. A stock finger, 15 mm thick and 18 mm wide at its tip, cannot enter that gap, and the 95 mm cover exceeds the 80 mm stroke. The 110 mm collar exceeds the stroke too, but the stock fingers can turn and lift the hopper by spreading against its dogs from inside. The 9 mm pin holes and deep 28 mm throat exclude a stock pinch. At the burr, the stock fingers reach only 2 to 4 mm into the 34 mm bore, and their hard pads slip out against the hold of the dried coffee: in seven tries, straight and tilted by 8°, the burr did not move. The stock control approaches from two orthogonal directions, closes on the lid and tests the lift. A second control uses a 20 mm vacuum lip with a 118 mm anti-tilt face just behind it. On the smooth part of the cover its guard bridges the raised hopper rim. At the centre its lip meets the price sticker. The previous plain spanner can enter the holes but clears the housing pin; the ring stays locked. The close-only control uses the release but leaves the ring at burr contact. In the public controls the two stock pinches produced 0 mm of lift. All four guarded-cup attempts failed to seal. On the central attempt six probes hit paper and two found a gap.

## 5. Tool structure

The five prints are the lid cup, split-pin driver with a two-piece collar, undercut ring lifter, tweezers and burr expander. Each costs 60 s. Stock fingers operate the hopper on removal and reassembly.

## 6. Reference solution

The reference uses a light internal grip on the replacement. Its divided spanner pins yield against the finger drives during small diagnostic turns. At rising torque and stalled ring motion, it records the index. On reversing, it measures ring rotation through the clearance. The collar rides on the fixed pin at every yaw. Each time the pins re-enter the holes, the reference measures depression and adjusts height for 4.5 mm travel. It maintains that working height as the ring rises. On seed 11 the isolated 540° opening took four pin depressions and released at 83.23 s. Limiting the same pilot to 20° strokes took 28 depressions and released at 373.63 s, with support available at every regrip. A printed driver with only two short bearing sectors lost support after 2.25 s of turning. The reference program, printable designs and control programs are in the private package.

## 7. Success predicates

| Number | Recorded condition |
|---|---|
| 1–3 | Lid and unlocked hopper released on their respective mats, disengaged adjuster released on its tray supports after the tool held the housing pin through thread release. Centre within 12 mm, height within 3 mm, tilt at most 5°. |
| 4–5 | Stone in its bin within 23 mm of centre, old burr in scrap within 19 mm. Their underside centres are −1 to +17 mm from the bin floors. |
| 6 | Replacement axis within 1.5 mm, shoulder height within 0.8 mm, tilt at most 2° and notch error at most 6°. |
| 7 | After the replacement is seated, the engaged ring reaches within 5° of burr contact with the pin held down. |
| 8–9 | Engaged ring opened 90° ± 12° from contact and locked with pin within 0.5 mm of fully up, and hopper within 5° of lock. Both axes within 1.5 mm, heights within 1 mm and tilts at most 2°. Ring reference height follows the 2 mm/revolution lead to the calibrated setting. |
| 10 | Lid within 3 mm of hopper axis and 1.5 mm of land, tilt at most 2°. |
| 11 | Every three-row rolling median at most 100 N on the housing, 50 N on the lid and 25 N on the new burr. Add the 30 Hz net contact magnitudes for individual robot links and jaws. Limit housing load to the measured net wrist force. More than 0.1 s continuously above 1.0 N·m closing torque within 1° of the ceramic stop chips the burr. The wrist moment is translated to the thread axis and signed towards closed. The release pin and locked torque limits above apply throughout. |
| 12 | All seven dynamic bodies remain off the floor. |
| 13 | Final fitted and disposal states hold for 1 s, vacuum released, no robot or tool contact with any part above 5 mN. Displacement at most 2 mm and rotation at most 2° from start of window. |
| 14 | All tracked bodies remain dynamic with gravity. All part joints are declared and suction is released. |

## 8. Stages

Lid on mat → hopper on mat → ring in tray → pebble in bin → worn burr in scrap → new burr on pin → burrs touched → ring set → hopper locked → lid on → done. The verifier credits a state only at or after the moment the one before it was reached.

## 9. What varies between seeds

The seeded generator varies the grinder centre by up to 16 mm per coordinate, destinations by up to 8 mm and initial index and burr orientations within ±18°. It draws the two turning directions independently and the pull-out force uniformly from 32 to 36 N. A separate uniform draw places the ceramic stop 20–140° open from the old seat, a 120° span. The release pin can lie anywhere around the housing. Its spring requires 5–9 N of downward load at release, drawn independently of bearing. The nominal quarter-turn setting is therefore 0.61–1.28 mm above the old seat.

## 10. Assets and licences

The grinder, kitchen, parts, dishes and tools are procedural geometry. The kitchen and station use the platform's kitchen-counter scene helpers. The RoboDojo Franka is Apache-2.0. The NVIDIA hospital-room HDRI uses the Isaac Sim additional software and materials terms. Task content is CC BY 4.0.

## 11. Risks

A lip that bridges the price sticker or hopper rim loses its seal. Inserting the spanner while the wrist is still indexing can put a pin on the adjuster face. Forcing the ring against the new stop can chip the replacement. A carried burr can hang on the locating pin until its notch is aligned. The axial thread drive and residue joint approximate the thread and coffee adhesion.
