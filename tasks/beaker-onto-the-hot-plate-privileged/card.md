# Beaker onto the hot plate

| Field | Value |
|---|---|
| Setting and robot | Chemistry bench, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX CPU dynamics at 240 Hz |
| DIY | Five prints, six tool changes |
| Author | Yunbei Zhang |

## Scenario and design intent

Set up a heated stir and switch on the plate. The original smooth steel beaker, bench, ceramic hot plate and tool station remain. A metal cover and retaining rim shield the plate. A deep cylinder stores a PTFE stir bar. A separate rest holds the keyed glass lid, and a parking tube supports the collared temperature probe. The completed assembly is tall and leaves little clearance for the hand beside the selector.

The cover has no exposed edge and its label leaks air. The storage bore admits slender fingers below the reach of the stock hand. The heavy hollow beaker requires an upright, rotation-resistant grasp. The lid must cover the opening without excessive pressure. The probe head offers a shoulder for extraction. The recessed slotted selector requires axial load and torque at the same time.

## Geometry and mechanisms

All workpieces are dynamic. The beaker bottom and segmented walls collide, with a gap in the rolled rim for the tongue. The fill is visual and contributes to the rigid body's mass and inertia. A shallow glass pilot registers the lid inside the mouth. The eccentric opening passes through the entire lid. The bar, probe, collar, bearing surfaces and centring ring have real contacts. The stock hand opens to 80 mm. The beaker diameter is 132 mm.

Three axial guides under `/World/Cell/Mech` model short-range retention. `Film`, `Magnet` and `ProbeClip` apply capped downward traction and disengage after 0.8 mm of upward travel. `Selector` is a spring-loaded D6 joint with a twist brake, a one-way pawl and a stop at the target. Its brake releases at 2 mm depression. Each mechanism appears in `DECLARED_JOINTS`. The platform models suction by a breakable joint after rim raycasts and measured contact. Label colliders reject a seal.

The lamp and damage latches use measured poses and contact loads. At 30 Hz the scene measures each part's net contact forces and preserves separate jaw contributions for a pinch. Three consecutive samples define the sliding median. The simulation keeps a damaged body rigid so its final pose and the load that broke it can be inspected.

## Ordered stages and verification

Cover parked → bar inside → beaker seated and aligned → lid keyed → probe seated → heat set → done. The verifier reads the ordered stage count, current geometry, peak median loads and the gravity/joint audit. The final second must show the entire assembly released and still with the lamp lit. The instruction gives the tolerances and recovery procedure.

## Variation and limits

Seeded properties include the fixture positions, initial angles, target index, beaker mass, floor depth, three retention forces, spring strength and turning direction. The cameras show the marks, seating and travel. The wrist reports contact force and torque. Liquid motion, magnetic fields and material fracture are represented by rigid-body load, short-range traction and damage thresholds.

## Assets

Task geometry by Yunbei Zhang, CC-BY-4.0. Lab backdrop inherited from the original task, including the Poly Haven indoor HDRI (CC0). The robot and printer are platform assets.
