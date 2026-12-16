# Retrieve B7 from a spring-loaded rack

## 1. Scenario

A fixed lower rack and a free upper tray each carry six 13 g vials. A prismatic guide gives the tray 132 mm of travel. A spring and damper return the tray. The worktop also contains a dispenser and four loose objects. Contact of the nozzle with the table dispenses one adhesive dot. A finite spring-damper bond can develop beneath a flat object after 0.2 s of continuous wetting. The shear capacity rises to 2.4 N over 0.9 s and exceeding it breaks the bond.

## 2. Goal sentence

Remove the orange-capped B7 from the lower rack, hold it clear for two seconds, then set it down and release it on the worktop outside the rack.

## 3. Design intent

The only hand has to gain access under a loaded, moving tray while preserving neighboring samples. Alternative ways to maintain the opening are allowed.

## 4. Why the stock gripper fails (measured)

The target is recessed between closely spaced vials. The upper tray can spring back while the fingers transfer from its tab to the target. A stock-only control pushes the tab and tries to grasp the exposed vial at two different openings. On public seed 11, this control scored 0 and completed no stages.

## 5. Tool structure

Open tool choice. The private reference uses one printed tool and changes tools once.

## 6. Reference solution

The design and reference program are supplied privately to the maintainers.

## 7. Success predicates

Remove the orange-capped B7 from the lower rack, hold it clear for two seconds, then set it down and release it on the worktop outside the rack. Keep the other eleven vials upright in their original pockets throughout. The upper tray slides and springs back when the load on it changes. Its position in the workcell varies, and the strength of the spring is hidden. The worktop also holds a dispensing bottle, a polymer block, wood, card and a round rod. Touching the dispensing tip to the worktop leaves one dot of adhesive. A flat surface over the dot wets in 0.2 seconds and gains strength over the next 0.9 seconds. An overloaded bond breaks.

During the two-second hold the whole B7 must be clear of its pocket, carried by the robot and clear of other supports. Leave B7 on the bench beyond the footprint of the lower rack with the hand clear. Its position may vary by at most 2 mm over the last two seconds. Each neighboring vial must stay within 9 mm of its own pocket centre and within 15 degrees of upright, including while the upper tray moves.

## 8. Stages

First the target is held free of its pocket for two seconds. Completion adds released and stable placement on the worktop, neighbor retention throughout and physical integrity.

## 9. What varies between seeds

The rack centre along the slide axis ranges from 440 to 460 mm in world x. Spring stiffness varies between 7 and 10 N/m and can be inferred through physical interaction.

## 10. Assets and licences

The rack, vials, bench and props are procedural. The arm, printer, and tool station come from the platform. Code is Apache-2.0 and task content is CC-BY-4.0.

## 11. Risks

Releasing the spring abruptly can displace the upper vials. The adhesive is a finite point-contact approximation and does not model fluid flow.
