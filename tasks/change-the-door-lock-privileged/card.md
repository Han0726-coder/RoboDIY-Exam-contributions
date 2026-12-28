# Door lock change: rose, clamp screw and cylinder

| Field | Value |
|---|---|
| Setting | Home hallway, paneled door on trestles |
| Robot | Fixed-base Franka Panda, one arm |
| Simulator | Isaac Sim 5.1, PhysX, 240 Hz |
| Equipment | Stock fingers and five prints |
| Author | Yunbei Zhang |

## Scenario and design

A flush rose with an embossed crest covers both service openings in an outer door face. The 90 mm rose has 0.4 mm of radial clearance. Two captive slotted screws retain it. A brass cylinder lies below a narrow counterbore. Its service holes are 6.3 mm across, 22.6 mm apart and 16 mm deep. The shell is 17 × 33 × 60 mm. Its narrow toe matches the asymmetric case with about 0.4 mm play. A silver replacement stands upright on a teal pad. The bolt can be seen emerging at the door edge.

The native fingers measure 26 mm across. They cannot enter the screw slots, get underneath the rose, rotate around the recessed bow, descend to the 13 mm hex in its 28 mm pocket or grip the flush shell. Pulling on the weak axial key retention releases the key. The five working interfaces are a thin flat blade, a compliant-material vacuum lip, a slotted turner, a deep hex socket and two expanding pins. The expander has a 17.4 mm minimum gap between its pins, wider than the 14 mm key bow. The reference normally makes eleven mounts. Each new print costs 60 simulated seconds.

## Declared mechanisms

All workpieces move under gravity. The rose screws and the clamp screw use fixed-base revolute articulations with a saturated damping drive and a one-sided seat stop. The two rose threads are right-hand. The clamp thread can be right- or left-hand. Angles represent thread progress without axial screw motion. A stamped floating keeper joins the two 0.7 mm pitch screws. Travel of each guided end saturates at two turns. A differential above one turn sets a permanent bent-tab state, releases the rose restraint and disables refastening. The intact restraint releases after both screws pass two turns. It re-engages when the rose is back in its recess and both screws are within 30° of their seats.

Each shell carries a revolute plug. Its friction torque is 0.15–0.35 N·m and the free direction is seed-dependent. The other direction has a stop at rest. A separate axial keyway slide transmits twist and yields at 3 N. It disengages after 8 mm of withdrawal and engages again when the key is set upright on its plug, within 2 mm and 15° of the slot, either way round. A steel cam lobe rotates in a relief inside the case. The old cam and clamp restrain the cylinder until the key reaches 84° and the clamp screw reaches 720°. A world-to-shell axial press fit resists extraction at 9–15 N. Once the spare sits in the profile with the screw backed off two turns, a spring-backed shoe acts on its threaded zinc boss. The shoe stands 0.20–0.85 mm proud of the old seat on the 1 mm pitch spindle. The comparator has a preloaded stem and a seed-dependent lever ratio of 3–9. Its unloaded angle varies through a full turn. Its pointer follows screw rotation past pickup and spindle drag rises by 0.0045 N·m per degree of indicator rise. At 48° of rise the shoe holds the shell and its working band ends at 64°. A three-sample median above 100° rise or 36° spindle compression strips the shallow zinc boss. The pointer springs back, the clamp releases, and the verifier records both peak travels. The stamped keeper uses the same filter.

The clamped plug drives the bolt through its existing prismatic joint, at 21 mm per quarter-turn. On clamp engagement the retracted follower picks up only in the first 18 mm of free throw. This avoids applying stored load to a stationary assembly. The bench strike surrounds its tip with a fixed opaque housing. A stop pad supported by a thin stainless-steel test leaf sits 18.4–20.2 mm into the throw. The bolt makes real contact with the pad. An 18 kN/m axial drive represents the compliance of the transmission and feeler. A 4 mm wide, 0.30 mm thick stainless cantilever with 6.6 mm free span gives approximately this stiffness. The 30 Hz net pair load is median-filtered over three samples, reflected to the plug through the transmission, and shown by a magnified white index at 0.8 mm/N. Over 8 N the leaf bends and its stop collider is disabled. The red index stays out. The pointer and index are visual linkages under the declared clamp indicator and proof-box paths. Only their visible poses are surveyed. Opposed contact forces on the housing do not count as bolt-to-leaf load.

The spare carries a notched die-cast disc on its plug. A steel tooth in the upper guide catches the disc 6–10 mm before the shell seats. The opening passes the tooth at a seed-dependent angle. A capped axial damper in the final sliding fit resists a 3–8 N insertion push after allowance for the weight of the shell assembly. Below the tooth, the disc can turn in the relief during the bolt test.

The two keyways and the cam have permanent fracture states. Each uses the median of three 30 Hz contact samples. At each inserted bow the scene measures transverse net force per contacting robot link or tool body (including each jaw) and the signed moment about the plug axis. Above 6 N laterally or 0.8 N·m in twist, the bow separates and the keyway can no longer engage it. Above 25 N of axial reaction between the tooth and disc, the cam rim shears and loses its collision surface. The disc sectors and tooth have real contacts, with speculative continuous collision detection on the rotating plug. Only the fracture and the final sliding fit are declared mechanisms.

These mechanisms live under the scene's declared rose, screw, cylinder, clamp, fit and edge-bolt joint paths. The printer and station use the platform tool service. Its vacuum attachment uses measured rim contact and a pressure-limited hold. The raised crest is an unsealable surface. The printed elastomer is simulated as rigid.

## Grading

The verifier measures the twenty numbered conditions in the instruction from the episode record. It timestamps the eleven mechanical stages in order, from screw release through reassembly. The bolt test requires at least 76° of measured key rotation in the free direction, 18 mm of bolt travel and a sustained 1 N touch while the new shell is clamped. At the end it checks the fit, scrap bin containment, screw angles, release and motion throughout the final second. The load on the door and key bows is the smaller of the contact force of the robot and its tool on them and the net wrist force, as the median of three samples. A push through another part is not counted. The verifier also checks floor contact and the gravity, rigid body and declared joint audit. It reports the first fracture time and peak three-sample medians for each fragile part independently of stage progress.

## Variation and risks

The planar door pose, screw slots, hex pose, pocket depth, pad, spare orientation and bin move between seeds. The hidden clamp hand, key direction, friction torques and extraction force affect the response to contact. A misaligned bit can ride over a screw slot. A twisted replacement catches on its narrow toe. The crest can leak, and a tilted rose can catch the rim when lowered.
