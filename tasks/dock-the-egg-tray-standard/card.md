# Dock the egg tray

| Field | Value |
|---|---|
| Setting / robot | Kitchen / Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | 3 prints, 5 tool changes |
| Hidden property | egg friction |
| Author | Han0726-coder |

## 1. Scenario
The brown carton sits in an open bin. Its lid turns about the rear hinge. The blue tray and covered shelf are on the right. The storage patch is on the left. The carton, tray and shelf locations vary. Egg surface friction is hidden in both modes and varies across scenes. Eggs are rigid, flat-bottomed proxies. There is no fracture model. Lengths use metres, angles use degrees, and world z points up. The carton and tray each weigh 180 g. The 60 g lid has a declared revolute hinge with limits −115 to 0 degrees. Each egg weighs 55 g and has 21, 21 and 27 mm principal radii.

The carton and lid are connected by the single declared revolute joint `/World/Cell/CartonHinge`. Its local X axis allows motion from −115° to 0° and the two bodies can collide. All four eggs and the tray are free rigid bodies. The model reports contacts on the robot links. The contact reporting threshold does not limit handling force.

## 2. Goal sentence
Place just the orange egg in the left tray cup, dock the tray under the shelf and store the closed carton with the other three eggs in their original cups.

## 3. Design intent
Transport a loaded container under a low shelf without upsetting its contents. The hinge and real contact supports create intermediate states that affect later moves.

## 4. Stock gripper comparison
The stock control first tries to lift the loaded carton out of the bin by its handles. In the public control trial, the highest sampled carton position was 24.5 mm above its starting height. The carton settled back in the bin, about 804 mm from its storage mark. The orange egg was outside the tray cup at the end. This trial did not establish whether the stock fingers alone could dock a loaded tray.

## 5. Tool structure
The task allows custom tools. The verifier evaluates the final placement, support, stability and release of the objects independently of the chosen tool geometry.

## 6. Reference solution
The reference passed both public trials with three prints in each. All four eggs were supported in their assigned cups and the loaded tray remained under the shelf during the final hold.

## 7. Success predicates
The left cup is the one at the smaller world x at the start, when the tray's axes are parallel to the world axes. The tray looks the same after half a turn, so the cup on that side at the end counts too. Each of the four egg centres must be within 18 mm horizontally of its assigned cup centre, 15 to 42 mm above the container origin, with supporting contact over 0.05 N. The origin of the carton and of the tray is the middle of its floor plate, that of the lid the middle of its hinge line, that of an egg its centre. Leave white, blue and green in their starting cups.

Fit the entire tray envelope (local half widths 118 and 93 mm, z from −22 to 40 mm) under the shelf roof: within its outline, and at most 1 mm above its underside. The carton centre must be within 15 mm horizontally of its mark. Both containers must be supported by the bench above 0.05 N and within 5 degrees of upright. Close the lid within 5 degrees of the carton and within 3 mm of the hinge position.

Release all objects. No attachment or robot or tool contact above 0.05 N may remain. Both the hand flange and the TCP must be at least 200 mm from every movable part origin. Throughout the two-second final hold (at least 1.9 seconds measured), all conditions must hold. Each part may span at most 2 mm per world axis and rotate at most 2 degrees from its first held orientation. The contact thresholds measure support and release, with no peak-force limit during manipulation.

## 8. Stages
Record the first ordered occurrence of stored carton, supported orange egg in the tray, closed carton, supported tray inside the shelf, and full success. The progress order does not restrict legal solutions.

## 9. What varies between seeds
The bin holds a carton with ±12 mm horizontal displacement on each axis. The tray varies by ±12 and ±10 mm and the shelf by ±12 and ±8 mm. Hidden egg dynamic friction ranges from 0.45 to 0.60 and static friction is 0.10 higher.

## 10. Assets and licences

The carton, rigid eggs, tray and shelf are procedural. The robot and tool station come from the platform image. The Franka asset is supplied via [RoboDojo](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md) under Apache-2.0. This task's original content is licensed under CC BY 4.0.

## 11. Risks
Check shelf clearance, motion of the eggs and lid contact during withdrawal. The final hold must satisfy all placement and stability conditions.
