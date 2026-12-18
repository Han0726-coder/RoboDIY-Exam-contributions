# Remove the segmented vial crimp

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which tray carries the receiving post |
| Author | DwanZhang |

## 1. Scenario
The vial is fixed upright. A 12 mm tall, 12 mm diameter centre post in the receiving tray supports the cap disk and leaves the curled tabs clear of the bench. The edge of the closure curls under the neck all the way around. The fixed neck has a 9 mm radius and a rolled bead with a lower chamfer rising 1.5 mm over 2 mm leading to an 11 mm radius. A 7 g cap 25 mm across with twelve 0.8 g skirt tabs around a fixed vial. Twelve independent passive torque-limited bending joints approximate the skirt. The hinge stiffness is 0.07 N·m/rad with a 6–8 mN·m torque limit. The skirt bends elastically without fracturing. The tray with its short post can be mounted at either of two sites. Find the actual post before lowering the cap. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Remove the entire crimped aluminium closure and place it in the tray with the skirt attached.

## 3. Design intent
Test whether the robot can release a curled skirt around a fixed neck while retaining all twelve tabs and controlling the cap after release.

The closest comparison is [uncap-the-crimped-vial](../uncap-the-crimped-vial-standard/). The existing task releases a breakable crimp and drops the cap into a beaker. Here twelve connected sections flex around a continuous bead. The whole skirt must arrive attached and settle around a post.

## 4. Stock gripper control
On public seed 11, the stock fingers lifted the cap centre from 45.3 to 50.1 mm above the bench. The skirt slipped back around the neck and the centre settled at 45.3 mm. The jaws can squeeze the cap, but their pads do not stay under the rolled edge as the tabs open. The cap never reached the 85 mm clearance threshold. A printed tool with a thicker lip also lost the cap, peaking at 50.0 mm. Both reference runs reached 155.4 mm and finished at 12.8 mm on the receiving post.

## 5. Tool structure
The lower contact has to fit between the glass shoulder and the rolled edge. A thicker lip can bear more load but leaves less clearance for entering that gap. As the skirt springs back, the grip must keep the disk from sliding sideways until it reaches the tray.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Lift the cap centre above 85 mm from the bench. Keep all twelve tabs connected. Finish less than 12 mm horizontally from tray centre with the cap centre below 25 mm above the bench. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
crimp clear → in tray → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 16 degrees in either direction. The two possible centres are 74 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Tab torque limits vary from 0.006 to 0.008 N·m.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
The elastic hinges omit tearing and permanent deformation. Inspect snap-back and any transient contact with the neck or the support post.
