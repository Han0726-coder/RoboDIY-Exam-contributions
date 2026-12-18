# Transfer the respiratory Y connector

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which cradle position is occupied |
| Author | DwanZhang |

## 1. Scenario
The stem sits in an open storage channel 17 mm wide with 32 mm high sides. Both branches project beyond the channel. One stem and two branches rest on three separate pads. The second cradle is inside a low rectangular rim. The stem has a 6 mm radius and each branch a 5 mm radius. The stem support is 16 mm wide. Three rigidly connected capsule colliders form one free body. The receiving cradle can occupy either of two mounting positions. Locate the fitted cradle by sight or touch. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Move the Y connector from its three supports to the matching empty cradle without tipping it.

## 3. Design intent
Test whether the robot can keep a branched connector level while lifting it from three separated supports and setting it into a matching cradle.

The closest comparison is [petri-dish-lid-off](../petri-dish-lid-off-standard/). The load has three round branches on separated supports. A balanced lift must resist rolling around the stem even after all contact with the source is lost.

## 4. Stock gripper control
On seed 11, the stock fingers approached the stem from the sides, a grasp that had worked on an open bench. The 12 mm stem now sits in a 17 mm channel, leaving 2.5 mm per side. The fingers contacted the channel walls before reaching the stem. The connector rose less than 0.1 mm against a 50 mm requirement. The printed stem gripper hit the same obstruction. Both reference runs lifted the connector 139.0 mm and seated it in the other cradle.

## 5. Tool structure
The branches protrude beyond the channel. Spaced contacts on the two branches resist roll and share the load. They must also leave room for the support pads when the connector is lowered into the cradle.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Lift the centre more than 50 mm from rest. Once more than 12 mm above rest, keep tilt below 20 degrees. Finish within 6 mm horizontally of the cradle centre, less than 2 mm from the initial height and with upright cosine above 0.985. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
lifted → seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 13 degrees in either direction. The two possible centres are 110 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Friction is 0.25 to 0.55 and mass is 45.9 to 62.1 g.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
A separate stock grasp on one exposed branch carried the connector to the cradle on seeds 11, 21 and 31. All three runs exceeded the 20° tilt limit while the connector was in transit. A final image alone would miss this violation. The simulation tests handling and placement and cannot establish seal integrity or lumen damage.
