# Wheelchair front wheel: dust cap, lock nut and bearing

| Field | Value |
|---|---|
| Setting / robot | Hospital repair workshop, fixed Franka Panda |
| Simulator | Isaac Sim 5.1, 240 Hz PhysX |
| DIY | Five printed tools, ten mount changes |
| Author | Yunbei Zhang |

## 1. Scenario

A ribbed 49.4 mm aluminium dust cap covers the 24 mm well of a removable retaining collar. An M8-style, 13 mm AF captive nut sits at the bottom around the caster stud. The parts below are a 2 mm thrust washer and a 65 g 6203 bearing (40 × 17 × 12 mm). A bin receives the worn bearing. The original hardware goes back on after the repair.

The cap snap and the grease film are declared axial breakaway joints. A friction-driven revolute joint models the nut and its one-sided thread seat. The collar anchor releases after two turns and catches when the collar returns over the stud. Four independent spring-loaded shoes bear on the bearing OD. The shoulder carries the axial pressing load. The studs, walls, shoulders and tools have contact geometry.

## 2. Goal sentence

Replace the worn caster bearing, then refit the original washer, lock nut and dust cap.

## 3. Design intent

Service a coaxial assembly in physical order while preserving the hardware for reassembly. The fixed stud leaves a narrow annular path from above. Loading the new bearing through its balls risks brinelling the races.

## 4. Why the stock gripper fails

The stock pads have no undercut to pick up the rolled edge. The cap has a low-friction surface and an axial snap. The hand also cannot turn a 13 mm hex head down inside a 24 mm well or enter the gap around the flat washer.

## 5. Tool structure

Open set. The gripper returns to saved tools during reassembly. The collar can be transferred with stock fingers once its captive nut clears the thread. The bearing is held through its bore during transfer and pressed on its outer race.

## 6. Reference solution

The private reference includes the program, five printable designs and three controls.

## 7. Success predicates

1. Remove the dust cap and move its centre at least 35 mm sideways from the stem.
2. Turn the captive nut at least 720° in the loosening direction. Rest its collar in the dish, within 74 mm along its long axis and 28 mm across from its centre, with its underside within 1.5 mm of the floor.
3. Lift the washer and move it at least 35 mm sideways from the stem.
4. Put the worn bearing in the scrap bin. Its centre must clear every inside wall by at least 20 mm and lie 5–22 mm above the floor.
5. Seat the replacement bearing on the shoulder. Centre it within 0.5 mm of the axis, with its lower face within 0.35 mm of the shoulder and tilt at most 0.6°. Axial tool and robot loads on the inner ring, within 13.5 mm of its axis, must average at most 40 N in every 0.1 s window throughout the episode.
6. Lay the washer back on its seat.
7. Refit the collar, start its thread and turn the nut to within 30° of its original seat.
8. Refit the cap and press its crown until the edge snaps on. For steps 6–8, each part must finish within 1.25 mm of the stem axis and 0.8 mm of its seated height, tilted at most 2.5°.
9. Keep every part off the floor throughout (floor contacts above 0.005 N count). Release all parts and turn off vacuum. All final positions must hold for the last 1 s, with no tool or robot contact above 0.005 N on a part. During that second each part may move at most 0.5 mm and rotate at most 1° from its initial pose in the window. Parts must retain dynamic rigid-body physics, gravity and only their declared mechanisms.

## 8. Stages

Dust cap off → nut in dish → washer out → worn bearing in bin → new bearing seated → washer seated → nut tight → cap snapped → done.

## 9. What varies between seeds

The fixture axis varies by ±12 mm and the accessory stands by ±10 mm. The thread hand varies, with 0.15–0.35 N·m friction torque. The cap snap ranges from 40 to 54 N, and grease adhesion from 1 to 3 N. The worn bearing takes 20–35 N to extract. Each press-fit shoe has a preload of 48–64 N. Shoulder depth varies from 12.6 to 13.8 mm.

## 10. Assets and licences

Procedural fixture, cabinet, parts and hand-tool geometry by Yunbei Zhang (CC BY 4.0). The worktop uses ambientCG Metal029 (CC0). The platform supplies its tool station and RoboDojo Franka (Apache-2.0). The NVIDIA Skies old bus depot HDRI is distributed with the Isaac Sim additional software and materials terms.

## 11. Risks

The thread resolves torque and angle; axial release occurs at two turns. The bearing is a single rigid body with separately measured inner-ring load.
