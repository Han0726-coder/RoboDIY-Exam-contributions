# Measure forceps unloading curves

| Field | Value |
|---|---|
| Setting / robot | Lab, single Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | One print and one change, open set |
| Hidden property | Handle spring stiffness |
| Author | Yuan Liu |

## 1. Scenario

A 40 g pair of forceps rests loose on a bench. Two 6 g jaws turn at a
free hinge. Each 14 g handle connects to its jaw through an angular
spring with three locked translations. The two handles have 24 mm outer
and 18 mm inner diameter rings. Opposed physical sawteeth have a 2.5 mm
pitch and 0.98 mm engagement. These three joints are the declared
mechanism. There is no joint to the bench. A fixed load pin 2.1 mm in
diameter rises 8 mm between the tips, initially 38 mm from the pivot.

## 2. Goal sentence

"Record three complete unloading curves of the forceps on the test pin."

## 3. Design intent

Measure how the load on a test pin falls as the handles open. A catch that
takes load again leaves part of the spring response unobserved. Each cycle
uses its own hands-off baseline. The article stays where the last
measurement left it. The task models a bench experiment and makes no
clinical claim.

## 4. Why the stock gripper fails (measured)

The level stock fingertip has a 20.6 mm chord at the ring midplane,
larger than the 18 mm bore. A tilted approach can lift one side, but
the instrument can spring open or catch again during the handoff.
In the public scene the stock control held the third notch with about
25 N per tip, then tried three wrist angles with staged opening. The
first attempt left both tips loaded above 21 N. In the second the tips
lost the pin while the catch remained engaged. None produced a curve.
In 29 additional prototype releases, 12 reached clearance and none
covered more than two eligible force bands.

## 5. Tool structure

The station prints and mounts one pair of fingers. The same pair serves
all three cycles. Any tool, regrasp or use of bench support is allowed.

## 6. Reference solution

The program, designs and steps belong to the private reference package.

## 7. Success predicates

The recorder stores eight 240 Hz samples per trace row. A missing sample
breaks continuity. Force is the sum of contact impulse magnitudes per
physics step divided by the timestep. Unloaded contact is below 0.01 N.

* Hold for 0.8 s at signed rack displacement within 0.25 mm of +2.5 mm.
  Both tip forces exceed 1 N, teeth carry at least 0.01 N, the robot lets go
  and no other collider loads the pin. Use the median smaller tip load.
* Traverse 70–80%, 60–70%, 50–60%, 40–50%, 30–40% and 20–30% of this
  baseline, lower endpoints included, upper excluded. Each consecutive
  band needs at least three samples with strictly increasing median
  ring distances across bands, teeth unloaded and only tips on the pin.
* Reach rack displacement below −6.1 mm and tip gap above 2.1 mm,
  all five measured loads below 0.01 N for 0.12 s. Repeat three times.
* Finish open and free for a full second, with every part moving below
  5 mm/s and 0.1 rad/s between successive poses at 30 Hz. Gravity must be
  enabled, the four bodies dynamic and the three mechanism joints declared.

## 8. Stages

Third-notch hold, first complete curve, second complete curve, third
complete curve, then done with release, stillness and integrity.

## 9. What varies between seeds

The initial pivot lies at x = 360–400 mm and y = −25 to +25 mm.
The test pin and instrument turn together by −6° to +6°. Lateral spring
stiffness ranges from 10 to 12 N m/rad. The privileged observation gives
geometry and poses only.

## 10. Assets and licences

The bench, sensor and instrument use original procedural geometry
(CC BY 4.0). The platform supplies the robot, tool station and printer.
The built-in NVIDIA Skies hospital_room_4k.hdr lights the bench under
the NVIDIA Isaac Sim additional software and materials terms.

## 11. Risks

Force readings depend on the contact solver and the probe station can
move along the jaw as the instrument shifts. The score measures continuity
and coverage. It does not compare an estimated material stiffness to a
known value or require a particular grip.

Rotary inertia is an effective parameter for the light links. The moving
jaw includes an extra 6 × 10⁻⁶ kg m² on each transverse axis to stabilize
joint dynamics. Neither the inertias nor the force readings have been
validated against a physical instrument.
