# Inspect and relock the cash box

| Field | Value |
|---|---|
| Setting | Home office, one fixed-base Franka Panda |
| Simulator | Isaac Sim 5.1, PhysX 5, CPU TGS at 240 Hz |
| Author | Yunbei Zhang |
| Reference | Five printed designs, seven tool changes |

## Scenario

A 3 kg steel box stands loose on a wooden desk. Its front ledge surrounds a warded plug. The separate key rests upright in a shallow dish. Inside, a 650 g insert spans two ledges. A recessed steel bar carries the insert. Two loose, equally sized coin blocks rest on one side. A paper sleeve lies underneath. The mat and blue folder are separate contact surfaces.

## Access and sensing

The stock fingers cannot close around the bow inside the 23 mm recess or get beneath the recessed bar. The insert shields the sleeve until lifted. A small test lift at either end transfers some of the weight to the wrist while the other end stays on a ledge. A seal requires all eight cup rim samples on the glossy window. A captive thumb pad slides along a sprung front strip. The difference between its two visible end gaps under a gentle press indicates the direction of the concealed strike. A broad shoe can maintain pressure on the positioned pad while a driver turns the key.

## Declared mechanisms

All task joints are under `/World/Cell/Mech/` in `DECLARED_JOINTS`. The floating box and plug form an articulation. The plug's angular drive resists with the sampled friction torque and its limits determine the opening hand. The groove, ward, blade, lifting bar, tray and both stacks use contact geometry. The key and stacks are independent free bodies.

The box-to-lid hinge travels from 0 to 110°. A damped opening drive and rising force cap in the last 6° model the hinge spring and front compression spring. A tension-only catch across the front edge disengages at 85° with the correct blade seated. After opening, it re-engages only through a continuous 85° loaded return stroke with the lid within 1.5° of shut. The bolt limits separation at the current keeper position with up to 0.2 mm of running clearance, so the spring loads it as the hand withdraws. A hinged strip represents the local twist of the sheet at the buried strike. The pad has a damped prismatic guide. A 1 N downward front-edge load engages its brake at the measured slide position, and unloading releases it. The contact-weighted centre of downward pressure on the lid, including the pad and strip, must remain within 12 mm of the strike throughout the stroke. The hinge overload indicator trips at a 0.1 s median above 70 N. A breakable vertical constraint models the sleeve's adhesion. The platform models the cup seal with a breakable suction joint. Porous paper colliders reject the seal.

## Seed variation

The box shifts and turns, the dish shifts and turns, and the keyway orientation varies. Hidden values are opening hand, plug friction (0.15–0.35 N·m), coin mass (0.4–0.9 kg in total), film release force (4–8 N), closed-lid spring load at the edge (20–35 N) and strike displacement along the front edge (±25 mm). Neither observation mode reports them.

## Scoring

The verifier reads ordered records of key seating, lid opening, parking, filing, reseating, the loaded reverse turn and the final key placement. It measures containment, real support and release at the placement stages. The final second requires the latch engaged, key in its dish, coins supported, sleeve filed, box in place and all workpieces still and released. A tray tilt above 8°, key fracture, hinge overload, floor contact or failed physics audit fails the episode. All numeric acceptance conditions appear in the instruction.

## Assumptions and assets

Coin loss, hinge damage and key fracture are irreversible inspection failures. While the blade is in the plug, the fracture indicator trips above 6 N transverse load over a 0.1 s median or above 0.8 N·m axial torque in any 1/30 s sample. The contact moment is taken about the shoulder, projected onto the blade axis. Each jaw contributes its own net transverse force. A dark shoulder seam marks fracture. Damage is recorded permanently while subsequent motions and stages continue. The latch and sleeve film stand in for internal parts and adhesion. The printed tool station is the platform service. The room, desk, dish, folder, box and contents are authored geometry under CC-BY-4.0. The indoor Poly Haven HDRI is CC0. The Panda and station are platform assets.
