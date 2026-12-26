# Adjust the telescopic crutch

| Field | Value |
|---|---|
| Setting / robot | Hospital equipment service bench, one fixed Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 printed finger pair, one change |
| Hidden property | Axial force of the spring plate at the short setting |
| Author | Yuan Liu |

## 1. Scenario
A returned crutch is in a service fixture with the rubber foot removed. The shortened test section has a fixed 30 mm sleeve with a 26 mm bore and two pairs of 10 mm holes at 25 mm pitch. A 210 g leg of diameter 25 mm carries two opposed 5 g buttons of diameter 8 mm. A pair of guided 5 g pushers on the fixture operate the buttons. A separate 35 g spring-loaded follower bears on the bare tube end. The service fixture is a proposed bench design.

The leg passes through a fixed radial guide beside the follower. Its 50 mm housing starts 120 mm from the first holes and ends 5 mm before the initial plate position. The housing has a 46 mm outside diameter and a nominal 27 mm bore. The sleeve ends 39 mm from the first holes, leaving 81 mm of exposed tube between the sleeve and the guide. A fixed lug stands on the sleeve end, 16 mm wide, from 29 to 45 mm along the axis, with its top 40 mm above the axis. The 24 convex sectors leave at least 0.88 mm of radial clearance at the flats. The leg slide already enforces alignment. The guide housing and its pedestal occupy physical space and can contact the robot and its tools.

Two fixed guide bases support separate reduced-coordinate articulations. One carries the shaft and the two buttons. The other carries both fixture pushers. Each pusher can slide radially while its guide takes the side load at the edge of the moving hole. Contacts between the two articulations remain enabled. The six declared prismatic slides are the leg, two buttons relative to the leg, two fixture pushers and the end plate. The leg slide models the axial guide and short stop. It fixes rotation and concentricity. The sleeve and leg running surfaces have 0.5 mm radial clearance and their mutual contact is excluded on this guide. The buttons still collide with the sleeve and its hole edges. The radial springs have rates of 720 N/m for the buttons and 120 N/m for the pushers. The button and pusher slides use 30 and 3 N s/m of effective damping. The follower rate is 160 N/m. Its piston extension inside the guide is visual, with the plate and outer housing used for contact. The follower, buttons and pushers move through physical contacts. No latch state is switched in code.

## 2. Goal sentence
"Extend the crutch by one setting and leave both buttons locked under the test load."

## 3. Design intent
The release points stay on the bench as the leg moves. The operator has to maintain traction against the test plate during the transition from the first holes to the bore while working between the sleeve and the fixed guide.

## 4. Why the stock gripper fails (measured)
The stock fingers can reach the opposed pushers, or reach the bare tube further along the axis. The fixed pushers cannot travel along the leg. On the public scene, the stock fingers pressed both buttons together by more than 7 mm. The leg did not advance during this attempt. Pulling on the bare leg at 0 and 14 degrees moved it about 1 mm and it settled back at the short stop. The lug keeps the palm of a tilted hand off the bare leg while the fingers hold the pushers in. Without it, the palm could drag the leg to the next holes.

## 5. Tool structure
Open set. One printed pair of fingers, one change, no change back.

## 6. Reference solution
The controller and design are held separately in the private reference package.

## 7. Success predicates
Both buttons move in at least 4 mm together within 2 mm of the initial position (the heads clear the bore at about 4.5 mm). The leg extends 23.6 to 26.4 mm. The buttons return within 0.45 mm of full height and the follower tracks the end to within 0.45 mm. For the last second those conditions hold, all six parts move below 0.01 m/s and 0.1 rad/s, no part is attached, and robot or tool contacts on them stay at or below 0.05 N, the weight of one button. The verifier checks gravity, rigid bodies and declared joints.

## 8. Stages
Both buttons depressed, shaft extended, both buttons engaged, done after the released hold.

## 9. What varies between seeds
The initial hole centre varies from 366 to 400 mm in x and 15 to 65 mm in y. The unreported plate preload varies from 10 to 14 N.

## 10. Assets and licences
Procedural task geometry by Yuan Liu, CC BY 4.0. The platform supplies the robot and tool station.

## 11. Risks
Short contacts at the hole edges depend on convex cooking and the solver time step. A successful final lock alone cannot establish that the hand maintained traction throughout.
