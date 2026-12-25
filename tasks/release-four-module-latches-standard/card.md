# Release four module latches

## 1. Scenario
An electronics technician takes a board module out of a socket for service. Four hooks hold down its metal flange.

## 2. Goal sentence
Release the four latches together, lift the ivory electronics module out of its socket and leave it upright on the green pad.

## 3. Design intent
Each button drives a different hook through contact. The four colored faces sit below a rigid surround. The
module is a single free rigid body. Each rocker is a rigid hook, stem and button on a revolute joint under
`/World/Cell/Rockers`. The hinges are parallel to y. The two sides rotate in opposite directions from their
closed stops to 11 degrees. Each has a torsion spring with a target 4 degrees past the closed stop and viscous
damping of 0.00012 N m per degree per second. A rising flange pushes a resting hook against its closed stop.
Gravity stays on. There are no software latches, suction seals or changes to the module's pose.

## 4. Why the stock gripper fails (measured)
The centers of buttons on opposite sides span at least 136 mm. The stock jaw planes open by up to 80 mm.
Each side has two wells, with opposite depth order across the socket. This limits access while lifting.
In the public stock-only trial, the fingers stopped above the rim without pressing the buttons.
The module tilted as it was pushed. That tilt displaced a rocker by 5.09 degrees when the first
flange corner reached 14 mm at 48.4 s. No rocker reached the required 7 degrees at that sample.
The module never cleared the socket.

## 5. Tool structure
The housing masks the mechanisms except at four recessed faces. The robot needs to leave the central exit open.
The grade depends on physical states without prescribing the tool, method or arm assignment.

## 6. Reference solution
The reference passed both public trials with one print per trial. All four catches stayed open
during the required crossing, and the module came to rest upright on the pad.

## 7. Success predicates
Physics integrity requires a dynamic module and four gravity-enabled rockers with only the declared hinges.
The four angles must reach at least 7 degrees and stay there over the 14 to 24 mm flange crossing described
in the task. Until the full flange bottom clears the housing rim, lowering all four corners
below 14 mm resets the crossing and clears any previous violation. The bottom must then rise above the housing. In the final second the lower corners must land
inside the pad within 3 mm of the surface. The module stays within 3 degrees of upright, at most 5 mm/s
and 0.08 rad/s, unattached and free of hand and tool contact. The pad must contact it at least once that
second. Contacts count above 0.005 N.

## 8. Stages
Four catches open together. The flange passes the hooks. The module clears the socket. The module rests
independently on the service pad and every condition holds.

## 9. What varies between seeds
The socket, the pad and the individual button positions vary. Each diagonal takes a different depth band.
Spring rates vary independently and are hidden from both modes.

## 10. Assets and licences
Original socket, rockers, module and pad. The bay, bench, lighting and arm layout adapt RoboDIY Exam's
[pull-bushing-with-two-arms](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/pull-bushing-with-two-arms-standard) under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). SimReady props and the Poly Haven warehouse HDRI come from
the platform image.

## 11. Risks
The recessed buttons can occlude the contact faces. A tilted lift can bring one corner into
the crossing interval before the other corners rise. The verifier checks all four corners.
