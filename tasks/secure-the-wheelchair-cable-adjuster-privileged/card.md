# Secure the wheelchair cable adjuster

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which side carries the holder release handle |
| Author | DwanZhang |

## 1. Scenario
A smaller nut sits above a hexagonal adjuster barrel and spring washer. A sliding holder with an offset release handle sits behind the barrel. The 12 g lower and upper hexagons measure 18 and 13.2 mm across the flats. The washer weighs 1 g. A fixed trainer base carries revolute bearings, a coupled axial slide, a 4000 N/m washer and a passive guided holder. The thread advances 0.4 mm/rad. A weak reverse torque on the nut tests retention. The return handle can be on either side of the slide. Locate it and leave the holder clear of the barrel. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Tighten the upper jam nut without changing the wheelchair cable adjustment.

## 3. Design intent
Test whether the robot can apply torque to the upper nut while keeping the lower barrel in adjustment and leaving the washer under compression.

The closest comparison is [hold-bolt-and-tighten-nut](../hold-bolt-and-tighten-nut-standard/). One arm must isolate the setting from the tightening torque. The washer has to remain compressed under reverse load after all external support is removed.

## 4. Stock gripper control
On public seed 11 the stock fingers gripped across the upper flats but also contacted the barrel at 58.14 N. The barrel turned 5.10° and exceeded the 5° limit. The controller unloaded the jaws at that point. Relative nut rotation reached only 0.220 rad against the required 0.72 rad. A socket with a 16.4 mm opening rotated around the 13.2 mm flats with less than 0.001 rad of relative nut travel. Both reference runs finished at 0.860 rad and 0.274 mm of washer compression. Peak barrel rotation was 3.03°.

## 5. Tool structure
The wrench must transmit torque through the upper flats while leaving the lower barrel free of the drive surfaces. A separate reaction path can resist barrel motion. The handle side determines the withdrawal path for the support after tightening.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Turn the upper nut counterclockwise as seen from above by more than 0.72 rad relative to the barrel. Keep barrel rotation below 5 degrees throughout and thread advance error below 0.03 mm. Finish with washer compression above 0.10 mm under reverse load. Finish with the holder centre more than 24 mm horizontally from the barrel centre. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
relative rotation → preload → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 12 degrees in either direction. The handle lies 28 mm to either side of the slide centreline. Barrel drag is 0.008 to 0.016 N m and thread drag 0.028 to 0.048 N m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
Forcing the stock fingers to keep turning after the setting limit was lost produced a large contact impulse in development. On seed 38 the peak between the barrel and the holder fell from about 90 kN to 53.41 N when the controller unloaded the grip on detecting the violation. The setting still drifted by 6.50°. This is a simulator contact measurement. The coupled thread model omits cross-threading, and final holder clearance alone does not establish that the mechanism was used.
