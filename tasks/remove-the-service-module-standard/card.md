# Remove the service module

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which end has short latch travel |
| Author | DwanZhang |

## 1. Scenario
The two ends of the module have different latch recesses. Each latch pad has a raised grip along its top edge. Side ribs flank the middle of the housing. A 115 g housing 52 mm long carries four 7 g latches. Four sprung slides have physical stops on the housing. Stop load is the summed normal impulse rate per tab against the housing. One end has shorter latch travel. Its backing feet rise higher than the recessed feet at the opposite end. The end assignment and latch spacing vary. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Free the wheelchair service module and place it upright in the receiving tray without overloading the stops.

## 3. Design intent
Test whether one grasp can release latches at unequal depths while limiting contact loads and keeping the module upright.

The closest comparison is [ribbon-cable-out-of-connector](../ribbon-cable-out-of-connector-standard/). Four catches must clear together. The short stops can be overloaded while the other end is still retained. The two ends swap roles independently of fixture heading.

## 4. Stock gripper control
On seed 11, the stock fingers closed on the central ribs at 70.13 and 70.06 N. The module centre stayed at 5.00 mm above the bench, below the 38 mm clearance requirement. A printed four-point fork with equal reach lifted the centre to 125.63 mm and delivered the module, but the tab-to-housing load peaked at 23.47 N against an 8 N limit. The reference reached 125.76 mm with a peak stop load of 2.58 N in both runs.

## 5. Tool structure
Each jaw needs access to two separated latches. As the long-travel pair retracts, the short-travel pair can bottom out. A difference in pad reach compensates for the unequal travel. The offset must face the correct end of the module, which can change independently of its heading.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Raise the module centre above 38 mm from the bench. Keep each tab contact load against the housing below 8 N. Finish less than 10 mm horizontally from tray centre, within 1.8 mm of 5 mm above the bench, with upright cosine above 0.985. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
module clear → module seated → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 12 degrees in either direction. Half span varies from 17.8 to 19.4 mm. End assignment swaps. Travel is 2.3 to 3.1 or 5 to 6 mm. Springs span 270 to 510 N/m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
A clean final pose can conceal a transient overload at release. Check the contact record for each tab against the housing throughout closure. The gripper-to-tab force and the load at the internal stop are measured at different interfaces. These simulated loads do not establish a material damage threshold.
