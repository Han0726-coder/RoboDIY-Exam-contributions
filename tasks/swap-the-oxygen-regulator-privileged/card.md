# Oxygen cylinder: regulator, seal and index pins

| Field | Value |
|---|---|
| Setting | Hospital equipment room, isolated supply |
| Robot | Fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX at 240 Hz |
| Printing | Five designs, nine tool changes |
| Author | Yunbei Zhang |

## Scenario and design intent

A regulator must come off two index pins before the arm can reach an 18 mm sealing ring. Its replacement must fit the same pins and land flat on the new seal. The gauge bodies are 90 × 60 × 70 mm and weigh 0.60 kg. The rack allows inspection beneath each foot, with a removable protector across its sealing surface. The public scene uses seed 11.

## Declared mechanisms

- The captive 13 mm bolt at `/World/Cell/Mech/Vent` has a revolute thread model with a one-sided seat and a capped damping drive. Loosening takes two turns. Thread hand, guard depth, initial head yaw and friction vary. A prismatic carriage at `Mech/Vent/LeadSlide` raises the head onto the thread crest and lowers it 0.4 mm at a seeded angular start. The revolute joint gains a one-sided stop if the lead crosses, allowing an unforced jam to be backed off. Near seat the drive becomes torsionally compliant under load. The signed normal contact moment on the flats measures torque against a jam. The soft washer’s seating dwell and permanent overload use the restoring torque of the compliant seat (0.24 N·m per degree), with contact from the replacement foot to the ring at the outlet.
- The bar pivots on `Mech/YokePivot`. The fixed joint `Mech/BoltClamp` models the bolt clamping the bar. It releases at 720° and engages when the bar and bolt return to seat. The bar physically obstructs removal of the regulator.
- The protective shoes use `Mech/Snap_a` and `Mech/Snap_b`, fixed joints between each shoe and its regulator. A contact hook releases the snap at the sampled extraction load. The shoe must still be drawn clear of the foot and stand.
- The pins, foot holes, shoulder, regulator shells, ring groove, removal notch, trays and printed tools use rigid contact. Gravity acts on all workpieces. The cylinder and its cradle are fixed. The tool station uses the platform's print and mount service.

## Access and tool changes

The guard has a 28 mm bore and the bolt head sits 55–63 mm below its rim. The stock hand cannot reach and surround the head. The fork's thin toes support the regulator shoulder under load. The hook passes under the old ring through the outlet notch. Opposed internal prongs fit inside the new ring while its outer rim is surrounded by the parts tray. The short lipped jaws enter the pull-stud guard; the stock fingers can also take the protector by the outside of that guard. The bar handle accepts the stock fingers. Each first print costs 60 simulated seconds. The episode budget is 1,800 simulated seconds, including prints.

## Stages and grading

The trace must show, counted in this order, bolt release, a clear yoke, the old regulator in the red tray, the old ring in scrap, the new ring in the groove, the matching cap in waste, the replacement seated and the yoke secured. The grader checks both pin entrances, positive foot-to-seal contact, foot height, face tilt, seal centring and depth, yoke angle and clamp state. It also checks the unused assembly throughout, straight withdrawal, face and guard loads (for the guard the smaller of contact force and net wrist force), tightening torque, thread and washer integrity, washer torque dwell, that the bolt was tightened onto the returned bar, floor contacts, the physics audit and one full second of released, settled final state. The exact thresholds appear in the task instructions.

## Assets and scope

The cell geometry is procedural. The room uses the platform hospital HDRI and visual SimReady stool and waste bin. The robot, printer and tool station come from RoboDIY. The ring has rigid contact geometry. Elastic take-up is represented at the clamp. Gas flow and leak testing are outside the task. Capacities and thread parameters are benchmark geometry and contact parameters.
