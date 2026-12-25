# Release five pipe couplings

## 1. Scenario
A maintenance worker disconnects a rigid five-line manifold and parks it on a nearby stand.

## 2. Goal sentence
Unplug the five linked pipes together and rest their carrier on both green stands.

## 3. Design intent
The five release surfaces have different heights and surround stems under one beam. Fixed hoods cover the side openings and raised rims protect the manifold on both sides. Each spring can return its catch to the locked position during extraction.

Each colored rim and its catch form one rigid body. Five independent prismatic joints under `/World/Cell/Slides/` guide the bodies at 30 degrees from vertical. A downward displacement of d moves the corresponding catch by d / √3 toward +Y or -Y, according to its orientation, out of the pipe groove. A spring and damper return each collar when pressure is removed. A mechanical stop limits travel to 3 mm beyond the release displacement. The pipe shoulders and catches interact by physical contact throughout.

## 4. Stock gripper comparison
The outer pipe centers span 178 to 182 mm. The stock fingers have to reach past fixed guards to hold five separated collars at different heights. A collar can spring back as soon as contact is lost.

The stock gripper scored zero on the public scene. It failed to meet the requirements for simultaneous release, full extraction, stable placement on both supports.

The printed control scored zero on the public scene. It failed to meet the requirements for simultaneous release, full extraction, stable placement on both supports.

## 5. Tool structure
The intended contact surfaces must clear the pipes and remain engaged through the release travel. Other physical solutions are permitted.

## 6. Reference solution
The two public reference runs reached the same final positions to the precision checked by the gate. The same program succeeded on 9 of 10 additional layouts. The reference program and controls are in the private package.

## 7. Success predicates

Each moving part must remain dynamic with gravity and the declared guides. From the first shoulder reaching a 9 mm rise until all five have reached it, every sampled state must show all five collars unlocked, including the endpoints. All pipe tips must then clear the highest original collar top.

At least one second must elapse after clearance. Throughout the final second, keep all pipe ends above the bench, release the assembly, and keep its linear and angular speeds at or below 5 mm/s and 0.08 rad/s. No attachment or robot or tool contact above 0.005 N may remain. Both supports must contact the carrier above 0.005 N in the same sample at least once in that second.

## 8. Stages
All unlocked, shoulders at release height, pipes clear, done. The release height is the 9 mm crossing defined in the instructions. The last stage requires success on all predicates.

## 9. What varies between seeds
The manifold and stands shift. The pipes alternate between two rows. In the row of three, the middle sleeve sits higher or lower than both neighbors. The other two ports fill the remaining levels. Slide direction, guard opening side, spacing, radii and stroke also vary. The clearances under the hoods and the rim elevations follow the unloaded collar heights. Spring stiffness stays hidden.

## 10. Assets and licences

The room, workbench and lighting adapt [Yunbei Zhang’s pull-bushing-with-two-arms](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/pull-bushing-with-two-arms-standard) from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). This task changes the working scene, objects and interaction.

The platform image supplies the Franka robot assets via RoboDojo (Apache-2.0), Poly Haven warehouse lighting and concrete textures (CC0), and the generated wall texture. The shelving, totes and drums are NVIDIA SimReady props under the Isaac Sim asset terms. See the [platform asset inventory](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md). No third-party asset files are included in these task folders.

## 11. Risks
The crossbar can obscure a collar. One catch can return while a pipe shoulder is still crossing the release height. A tilted carrier can also clear every socket and then touch only one stand after release.
