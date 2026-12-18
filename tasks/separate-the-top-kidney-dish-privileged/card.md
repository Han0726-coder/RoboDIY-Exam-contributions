# Separate the top kidney dish

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which stand location is occupied |
| Author | DwanZhang |

## 1. Scenario
The stack sits in a dispenser. Two 62 mm high side guides flank each long side, leaving a 14 mm wide vertical slot at the centre of each side. The inner faces are 76 mm apart. Three kidney-shaped dishes nest on the bench. A raised teal stand is beside them. Three dishes, 150 by 70 by 30 mm with 1.5 mm rims. The receiving surface is 175 by 95 mm. Each dish is a free body built from 32 sectors. Gravity sets the nesting depth. The raised stand can be mounted in either of two positions. Locate its actual surface before placing the dish. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Move just the top dish of the nested stack to the empty stand.

## 3. Design intent
Test selective grasping where the accessible rims are closely spaced. The lower dishes must stay in place during the entire transfer.

The closest comparison is [petri-dish-lid-off](../petri-dish-lid-off-standard/). The top two rims overlap around a non-circular perimeter. Grasping the outer wall can put load on the whole stack. Both lower dishes are protected throughout the episode.

## 4. Stock gripper control
On seed 11, the fingers met the dispenser guide at 21.46 N and barely engaged the top rim. Its base rose from 11.47 to 11.51 mm above the bench. A printed 40 mm shoe also caught on the guide. Its peak base height was 11.58 mm. Neither opened the required 30 mm gap above the middle dish. In both reference runs the top base reached 117.59 mm and settled at 12.00 mm on the stand. The middle base stayed within 0.01 mm of its initial height.

## 5. Tool structure
The two 14 mm slots limit the width of each contact. At the start, adjacent bases are only 5.73 mm apart, so even a narrow finger can catch the next rim if it reaches too deep. Straight 10 mm fingers succeeded by friction alone. A hook under the lip is optional.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Keep each lower dish within 10 mm of its initial horizontal position and at most 5 mm above its initial height throughout. Lift the top so its base is over 30 mm above the middle base. Finish with the top supported only by the stand, within 12 mm horizontally of its centre and 2.5 mm vertically of its surface. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 5 mm/s and rotate below 0.15 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
separated → supported → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 14 degrees in either direction. The two possible centres are 120 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Friction varies from 0.22 to 0.28 and each dish weighs 67.5 to 82.5 g.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
The rim is a polygonal approximation. Check for contact with two dishes during closure and for uplift of the lower pair during withdrawal. The slot and the contact depth both matter. An earlier open-stack setup allowed other stock grasps and does not support the same conclusion.
