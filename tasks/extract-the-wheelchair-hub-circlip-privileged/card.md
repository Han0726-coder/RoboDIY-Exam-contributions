# Extract the wheelchair hub circlip

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which ring tray position is occupied |
| Author | DwanZhang |

## 1. Scenario
An open ring sits inside the recessed bore. Each end has a small through hole. A 16-link ring of radius 15.8 to 16.2 mm inside a bore of radius 16 mm. End holes are 2 mm across. Fifteen passive in-plane hinges represent the elastic ring. The housing is rigid. This is a compliant training ring. Its hinge stiffness is a simulation parameter, not calibrated to a steel service part. The model omits out-of-plane torsion. The collection tray has two possible positions. Locate the tray and the ring ends. The ring orientation, groove height and radius vary. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Remove the internal retaining ring from the wheelchair hub and leave it flat in the collection tray.

## 3. Design intent
Test whether the robot can clear the full circumference of a recessed retaining ring while keeping the links within the allowed bend and load limits.

The closest comparison is [circlip-off-the-shaft](../circlip-off-the-shaft-standard/). An internal ring must contract inside a recessed bore. The existing external ring spreads around a shaft. The distant arc here can remain trapped after both ears rise.

## 4. Stock gripper control
On public seed 11 the stock pads met the hub at 41.52 N. The hand backed out, moved towards the bore centre and probed four narrower openings. The pads never contacted the ring. Its lowest link stayed at 31.10 mm above the bench and needed to clear 53.31 mm. The reinforced pins had 16 mm of exposed length. Their bosses hit the hub at 39.35 N before the tips reached the ears. In both reference runs the lowest link reached 64.85 mm and the ring settled flat on the tray.

## 5. Tool structure
The groove lies 18–22 mm below the lip. Pin reach, clearance around the shafts and control of the distant arc all matter. Compressing the two ears can leave the back of the ring in the groove. Long straight pins also succeeded on development seeds 21, 31 and 38. The short-pin comparison isolates usable reach. It does not establish a need for a taper.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Clear the top of the bore with every link centre more than 0.45 mm above the lip. Keep every hinge within 0.06 rad of rest and contact loads on the ring below 80 N. Finish with each link centre within 29 mm on both local tray axes and less than 6 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 3 mm/s and rotate below 0.2 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
ring clear → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 12 degrees in either direction. The two possible centres are 92 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. The ring also rotates by up to 0.39 rad inside the hub. Ring radius ranges from 15.8 to 16.2 mm, groove height from 31 to 33 mm and lip height from 51 to 53 mm. Friction ranges from 0.25 to 0.35 and bending stiffness from 0.24 to 0.32 N m/rad.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
During development, a straight pin striking an ear on descent could eject the ring or produce a non-finite pose before the fingers closed. The simulator now limits the speed of overlap correction to 0.1 m/s per link. With the same straight pins and controller, seeds 31 and 38 then completed with peak ring contacts of 1.36 and 1.74 N. The hinges approximate planar bending. Neither the measured loads nor the simulated stiffness are calibrated to a steel service ring.
