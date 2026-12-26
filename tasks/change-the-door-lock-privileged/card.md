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

The native fingers measure 26 mm across. They cannot enter the screw slots, get underneath the rose, rotate around the recessed bow, descend to the 13 mm hex in its 28 mm pocket or grip the flush shell. Pulling on the weak axial key retention releases the key. The five working interfaces are a thin flat blade, a compliant-material vacuum lip, a slotted turner, a deep hex socket and two expanding pins. The expander has a 17.4 mm minimum gap between its pins, wider than the 14 mm key bow. The reference makes nine tool changes. Each new print costs 60 simulated seconds.

## Declared mechanisms

All workpieces move under gravity. The rose screws and the clamp screw use fixed-base revolute articulations with a saturated damping drive and a one-sided seat stop. The two rose threads are right-hand. The clamp thread can be right- or left-hand. Angles represent thread progress without axial screw motion. The rose restraint releases after both screws pass two turns. It re-engages when the rose is back in its recess and both screws are within 30° of their seats.

Each shell carries a revolute plug. Its friction torque is 0.12–0.20 N m and the free direction is seed-dependent. The other direction has a stop at rest. A separate axial keyway slide transmits twist and yields at 3 N. It disengages after 8 mm of withdrawal and engages again when the key is set upright on its plug, within 2 mm and 15° of the slot, either way round. A steel cam lobe rotates in a relief inside the case. The old cam and clamp restrain the cylinder until the key reaches 84° and the clamp screw reaches 720°. A world-to-shell axial press fit resists extraction at 9–15 N. Once a replacement sits in the profile and the screw returns to its seat, a declared clamp holds the shell. Backing the screw out again releases it. The edge bolt runs in a prismatic joint. Its drive follows a clamped plug from rest to a nominal 21 mm stroke at 90°. The bolt trace records actual motion.

These mechanisms live under the scene's declared rose, screw, cylinder, clamp, fit and edge-bolt joint paths. The printer and station use the platform tool service. Its vacuum attachment uses measured rim contact and a pressure-limited hold. The raised crest is an unsealable surface. The printed elastomer is simulated as rigid.

## Grading

The verifier measures the fourteen numbered conditions in the instruction from the episode record. It timestamps the eleven mechanical stages in order, from screw release through reassembly. The bolt test requires both measured bolt travel and key travel while the new shell is clamped. At the end it checks the fit, scrap bin containment, screw angles, release and motion throughout the final second. The load on the door and key bows is the smaller of the contact force of the robot and its tool on them and the net wrist force, as the median of three samples. A push through another part is not counted. The remaining checks cover that load, floor contact and the gravity, rigid body and declared joint audit.

## Variation and risks

The planar door pose, screw slots, hex pose, pocket depth, pad, spare orientation and bin move between seeds. The hidden clamp hand, key direction, friction torques and extraction force affect the response to contact. A misaligned bit can ride over a screw slot. A twisted replacement catches on its narrow toe. The crest can leak, and a tilted rose can catch the rim when lowered.
