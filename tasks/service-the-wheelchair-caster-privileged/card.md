# Wheelchair front wheel: dust cap, lock nut and bearing

| Field | Value |
|---|---|
| Setting / robot | Hospital repair workshop, fixed Franka Panda |
| Simulator | Isaac Sim 5.1, 240 Hz PhysX |
| DIY | Five printed tools, ten mount changes |
| Author | Yunbei Zhang |

## 1. Scenario

A ribbed 49.4 mm brittle plastic dust cap covers the 24 mm well of a removable retaining collar. An M8-style, 13 mm AF captive nut sits at the bottom around the caster stud. The parts below are a three-wave spring-steel washer (0.45 mm stock, 0.20 mm rise) and a 65 g 6203 bearing (40 × 17 × 12 mm). A bin receives the worn bearing. The original hardware goes back on after the repair.

The cap snap is a declared axial spring with rocking compliance. Its release extension varies with retention force. The cap rocks against the real collar pads and cracks when loaded past 4°. The same lip catches again on the refit press. The grease film is an axial breakaway joint. A witness mark tracks the nut. The initial revolute stop opens when contact torque in the loosening direction overcomes static breakaway. A friction-driven revolute joint models the nut and its one-sided thread seat. The collar anchor releases after two turns. It catches again when the collar rests on the washer and the nut turns 10° in the tightening direction (45° if the collar was not lifted since the release). Four independent spring-loaded shoes bear on the bearing OD. The shoulder carries the axial pressing load. The studs, walls, shoulders and tools have contact geometry.

## 2. Goal sentence

Replace the worn caster bearing, then refit the original washer, lock nut and dust cap.

## 3. Design intent

Service a coaxial assembly in physical order while preserving the hardware for reassembly. The fixed stud leaves a narrow annular path from above. Loading the new bearing through its balls risks brinelling the races.

## 4. Why the stock gripper fails

With the hand upright, the stock pads have no undercut to pick up the rolled edge. The cap has a low-friction surface and an axial snap. The hand also cannot turn a 13 mm hex head down inside a 24 mm well or enter the gap around the wave washer.

## 5. Tool structure

Open set. The gripper returns to saved tools during reassembly. The collar can be transferred with stock fingers once its captive nut clears the thread. The bearing is held through its bore during transfer and pressed on its outer race.

## 6. Reference solution

The private reference includes the program, five printable designs and six controls.

## 7. Success predicates

1. Lift the brittle cap evenly against its hidden 40–54 N snap. Watch the rim against the collar as you take up the load. More than 4° of tilt relative to the collar while the snap holds cracks it permanently. Remove the dust cap and move its centre at least 35 mm sideways from the stem.
2. Find the hidden thread hand and breakaway torque (0.8–1.6 N·m). Use the mark on the nut to see when it turns and the wrist torque to feel the initial resistance. The wrong-direction stop is permanently damaged above 2.5 N·m. Once loose, the nut turns with 0.15–0.35 N·m of friction. Turn the captive nut at least 720° in the loosening direction. Rest the collar in the dish: its axis at most 74 mm (lengthwise) and 28 mm (crosswise) from the centre of the dish, its underside within 1.5 mm of the dish floor.
3. The wave washer sticks with 1–3 N of grease. At any time, a squeeze or press above 12 N from the robot or its tools permanently bends it. The net contact pushes on the washer add across the two jaws or other contacting robot bodies. The collar and nut may bear on it. Lift the washer and move it at least 35 mm sideways from the stem.
4. Put the worn bearing in the scrap bin. Its centre must clear every inside wall by at least 20 mm (a bearing that touches a wall may be too close) and lie 5–22 mm above the bin floor.
5. Seat the replacement bearing on the shoulder. Centre it within 0.5 mm of the axis, with its lower face within 0.35 mm of the shoulder and tilt at most 0.6°. The axial load on the replacement's inner ring (within 13.5 mm of its axis) from tools, robot and worn bearing must stay at or below 40 N. Only the vertical parts of the contact forces there count; their sizes add up, averaged over 1/30 s; what counts is the median over any 0.1 s, at any time in the episode.
6. Lay the washer back on its seat. Washer and replacement bearing may lie either way up.
7. Rest the collar on the washer again and turn the nut in the tightening direction: its thread catches after about 10°. Turn it to its original seat, where it stops (within 30°). A collar that has just been freed and never lifted needs 45° of reverse turn to catch. For the thread to catch, keep the collar axis within 2.1 mm of the stem, its underside within 0.55 mm of its seated height and its tilt below 2°. If it fails to catch, lift, reseat and try again.
8. With the washer seated and the nut against its original stop (within 1°), maintain 1.10–2.10 N·m in the tightening direction about the nut axis for at least 0.20 s. Use small wrist turns and read the reaction torque after each. More than 2.10 N·m for longer than 0.10 s against the stop crushes the new bearing permanently. If you back away by more than 1°, seat and torque it again.
9. Refit the cap flat on the collar and press its crown with at least 8 N and at most 70 N, so that the edge snaps on. To engage the snap, align the cap to the collar lip within 1.6 mm laterally, 0.8 mm in height and 2.4° in tilt. Reposition and press again if it misses. A press above the 70 N ceiling permanently damages the crown. For steps 6–9, the washer must finish within 1.25 mm of the stem axis, collar and nut within 2.2 mm and the cap within 3.4 mm, each within 0.8 mm of its seated height and tilted at most 2.5°.
10. Keep every part off the room floor throughout (contacts above 0.005 N count; the bench is allowed). Release all parts and turn off vacuum. All final positions must hold for the last 1 s, with no tool or robot contact above 0.005 N on a part. During that second each part may move at most 0.5 mm and rotate at most 1° from its initial pose in the window.

Floor and release contact thresholds, the washer and crown force ceilings, and the wrong-direction torque ceiling use the median of three consecutive 1/30 s readings (0.1 s). Nut torque is the applied moment about the nut axis. The wrist reports the opposite reaction at the flange in world coordinates.

## 8. Stages

Dust cap off → nut in dish → washer out → worn bearing in bin → new bearing seated → washer seated → nut tight → nut at its torque → cap snapped → done.

## 9. What varies between seeds

The fixture axis varies by ±12 mm, the replacement's support and the scrap bin by ±10 mm. The thread hand varies, with 0.8–1.6 N·m breakaway and 0.15–0.35 N·m running friction torque. The cap snap ranges from 40 to 54 N, and grease adhesion from 1 to 3 N. The worn bearing takes 20–35 N to extract. Each press-fit shoe has a preload of 48–64 N. Shoulder depth varies from 12.6 to 13.8 mm.

## 10. Assets and licences

Procedural fixture, cabinet, parts and hand-tool geometry by Yunbei Zhang (CC BY 4.0). The worktop uses ambientCG Metal029 (CC0). The platform supplies its tool station and RoboDojo Franka (Apache-2.0). The NVIDIA Skies old bus depot HDRI is distributed with the Isaac Sim additional software and materials terms.

## 11. Risks

The verifier records material damage from the load histories. Each washer contact is summed as a vector on its robot link before the magnitudes of the two jaw loads are added. The nut load includes normal and frictional moments about its measured axis. The thread resolves torque and angle; axial release occurs at two turns. The bearing is a single rigid body with separately measured inner-ring load.
