# Release five pipe couplings

## 1. Scenario
A maintenance worker disconnects a rigid five-line manifold and parks it on a nearby stand.

## 2. Goal sentence
Unplug the five linked pipes together and rest their carrier on both green stands.

## 3. Design intent
A flush insulating cover protects the top of the carrier. Its recessed lifting ports open beneath opposing lips. The cover and pipes are one rigid part. Orange cross sections on the ends show the shape of the recesses.

The five release surfaces have different heights and surround stems under one beam. Fixed hoods cover the side openings and raised rims protect the manifold on both sides. Each spring can return its catch to the locked position during extraction.

Each colored rim and its catch form one rigid body. Five independent prismatic joints under `/World/Cell/Slides/` guide the bodies at 30 degrees from vertical. A downward displacement of d moves the corresponding catch by d / √3 toward +Y or -Y, according to its orientation, out of the pipe groove. A spring and damper return each collar when pressure is removed. A mechanical stop limits travel to 3 mm beyond the release displacement. The pipe shoulders and catches interact by physical contact throughout.

## 4. Stock gripper comparison
The outer pipe centers span 178 to 182 mm. The stock fingers have to reach past fixed guards to hold five separated collars at different heights. A collar can spring back as soon as contact is lost.

The stock jaws open to 80 mm. They cannot span the 94 mm cover from front to back. The top is flush, and the bearing surfaces lie inside the recesses.

In the public trial, the stock fingers never unlocked all five collars together.
The printed control also missed that first stage. Neither control freed the pipes or parked the carrier.

## 5. Tool structure
The intended contact surfaces must clear the pipes and remain engaged through the release travel. The carrier must also be held through extraction, transport and release. No contact location, grasp type or number of tools is prescribed.

## 6. Reference solution
The private reference package contains the program, printable designs and controls for this task.

## 7. Success predicates

Each moving part must remain dynamic with gravity and the declared guides. From the first shoulder reaching a 10 mm rise until all five have reached it, every sampled state must show all five collars unlocked, including the endpoints. If all shoulders return below 10 mm of rise before any tip has cleared the four lower walls of its socket, the next attempt starts fresh. Once the lowest point of any tip rises above its socket walls, lowering the pipes cannot erase a violation. All pipe tips must then clear the highest original collar top.

At least one second must elapse after clearance. Throughout the final second, keep all pipe ends above the bench, release the assembly, and keep its linear and angular speeds at or below 5 mm/s and 0.08 rad/s. Linear and angular speeds come from the displacement and shortest rotation between consecutive recorded poses. No attachment or robot or tool contact above 0.005 N may remain. Both supports must contact the carrier above 0.005 N in the same sample at least once in that second.

## 8. Stages
All unlocked, shoulders at release height, pipes clear, done. The release height is the 10 mm crossing defined in the instructions. The last stage requires success on all predicates.

## 9. What varies between seeds
The manifold and stands shift. The pipes alternate between two rows. In the row of three, the middle sleeve sits higher or lower than both neighbors. The other two ports fill the remaining levels. Slide direction, guard opening side, spacing, radii and stroke also vary. The clearances under the hoods and the rim elevations follow the unloaded collar heights. The lifting ports vary in lateral position and spacing. Their two rows stay aligned. Spring stiffness stays hidden.

## 10. Assets and licences

The room, workbench and lighting adapt [Yunbei Zhang’s pull-bushing-with-two-arms](https://github.com/RoboDIY-Exam/RoboDIY-Exam/tree/main/tasks/pull-bushing-with-two-arms-standard) from RoboDIY Exam under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/). This task changes the working scene, objects and interaction.

The platform image supplies the Franka robot assets via RoboDojo (Apache-2.0), Poly Haven warehouse lighting and concrete textures (CC0), and the generated wall texture. The shelving, totes and drums are NVIDIA SimReady props under the Isaac Sim asset terms. See the [platform asset inventory](https://github.com/RoboDIY-Exam/RoboDIY-Exam/blob/main/platform/assets/README.md). No third-party asset files are included in these task folders.

## 11. Risks
The crossbar can obscure a collar. One catch can return while a pipe shoulder is still crossing the release height. A tilted carrier can also clear every socket and then touch only one stand after release. The hands can interfere when both work close to the carrier.
