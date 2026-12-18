# Remove the prosthetic foot shell

| Field | Value |
|---|---|
| Setting and robot | Hospital equipment bench, Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU dynamics at 240 Hz |
| DIY | One printed tool per reference episode |
| Hidden property | Which receiving tray position is occupied |
| Author | DwanZhang |

## 1. Scenario
The toe and flexible heel wrap around a raised fitting block. The tray is on the heel side. A 78 g shell 92 by 50 mm with a 16 g heel panel. A passive hinge models the heel only. The fitting block and raised retention shoulders are fixed to a cantilever supported by a post on the toe side. The tray has two possible mounting positions. Identify the fitted tray. The fitting block is supported from the toe side. The cell is on a repair bench in a clinical equipment workshop. The background cabinets and room are visual only.

## 2. Goal sentence
Slide the prosthetic foot shell off the fitting block and leave it sole down in the tray.

## 3. Design intent
Test whether the robot can free an enclosing shell from an overhang while limiting heel flexion and controlling the final orientation.

The closest comparison is [muffin-tray-from-the-oven](../muffin-tray-from-the-oven-standard/). The shell wraps around a fixed last. Pulling straight up traps the toe and heel. Clearance requires a change in orientation that stays within the heel bend limit.

## 4. Stock gripper control
On seed 11 the stock jaws contacted both the shell and the fixture at peaks of 33.54 and 34.80 N. The sole centre ended 77.30 mm above the bench and never met the combined withdrawal and height condition. A short printed spoon freed the shell but left it tipped over, with the sole centre at 46.00 mm against a 16 mm limit. Both reference runs placed it upright at 3.00 mm.

## 5. Tool structure
Broad blades distribute the grip along the shell. The shaft length sets how close the wrist can approach the raised fitting block as the shell pivots. Extraction alone is insufficient. The tool also needs clearance to set down or regrasp the shell sole down.

## 6. Reference solution
The private review package contains the reference program, tool designs and operating sequence.

## 7. Success predicates
Move the sole centre over 55 mm horizontally from its original position with the sole centre below 45 mm above the bench. Keep heel bend below 0.5 rad throughout. Finish within 12 mm horizontally of tray centre, sole centre below 16 mm above the bench and upright cosine above 0.94. Release every part and keep the final conditions for at least 1 second. Every tracked body must move below 10 mm/s and rotate below 0.1 rad/s. No hand or tool contact above 0.001 N or active attachment may remain during this interval. The verifier checks body dynamics, gravity and declared joints. The recorder writes 30 samples per simulated second. A valid record includes 30 settling samples, optional action and tool-service samples, and 60 final samples. Doing nothing is scored on the physical conditions.

## 8. Stages
shell free → sole down → done. The final stage requires all conditions to hold.

## 9. What varies between seeds
The source shifts by up to 26 mm along either horizontal axis. The fixture turns by up to 10 degrees in either direction. The two possible centres are 96 mm apart across the fixture. Only the mounting sites are reported. Inspect the receiver itself to identify the occupied site. Heel stiffness ranges from 0.08 to 0.12 N m/rad.

## 10. Assets and licences
Procedural geometry with the platform robot and tool station. Task content is CC BY 4.0 and code is Apache 2.0.

## 11. Risks
Look for incidental palm contact with the cantilever during the pivot. A shell that slips free can land on its side, making the return path and regrasp sensitive to orientation. A single heel hinge approximates bending and cannot reproduce the distributed deformation of an elastomer shell.
