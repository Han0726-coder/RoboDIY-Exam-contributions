# Smoke detector battery swap

| Field | Value |
|---|---|
| Setting / robot | Home office (BEHAVIOR-1K `Wainscott_1_int`, rooms `private_office_0` and `playroom_0`, chair `straight_chair_dxusxd_0` removed); Franka Panda, one arm, fixed base on a pedestal, facing +y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house and the desk are BEHAVIOR-1K assets, the detector, batteries and bin are the task's own |
| DIY | ×6 (`lifting_pair`, `socket`, `plate_key`, `latch_cup`, `slot_blade`, `pin`), 10 tool changes |
| Hidden property | which end of the battery bay holds the spring latch (+x or −x) and its preload (0.6–1.3 N), thread hand/friction, bayonet direction/travel and button load, paint breakaway force, test depth/click force and test-stem clock position |
| Author | Yunbei Zhang |

## 1. Scenario
The office desk `breakfast_table_skczfi_1` (top z 0.7892). The smoke detector (the task's own, ABS, a disc R 65 mm ×
40 mm) lies face-down in a cradle fixed to the desk; its body is a static collider built from 15 convex pieces (19
with the latch at −x: an empty pocket at +x then keeps the closed detector from showing the latch's end): the bay (x
−29…+29 mm, y ±14.25 mm, floor at 16.5 mm), the channel for the cover (x ≥ −36 mm, |y| ≤ 25.5 mm, z 37–40 mm), the
latch pocket and the lever notch at the latch's end. The cover (15 g, μ 0.05 combine `min`) and the latch (4 g, steel,
a 10 mm chamfer on top, its face 17.5 mm from the bay's centre) are dynamic parts on declared prismatic joints along
the detector's x, links of one small articulation whose base is fixed to the world: the cover 0–66 mm with a velocity
drive (target 0) capped at 10 N (rail friction), the latch 0–10 mm toward its end wall with a spring drive whose
target lies 5 mm past its rest stop (preload = stiffness × 5 mm). Batteries: 48.5 × 26.5 × 17.5 mm, 45 g, μ 0.5; the
old one centred in the bay (each end 4.75 mm from its wall; the latch overhangs it by 6.75 mm, its underside 0.3 mm
above the battery's top); the new one on the desk. A bin (100 × 100 × 50 mm, 150 g). The arm stands on a 0.24 × 0.24 m
pedestal at (−3.45, −0.33), base z = 0.86, facing +y; the tool station is east of it at (−2.85, −0.33).

## 2. Goal sentence
Service the smoke detector. Remove and park its mounting plate, replace the battery, run the self-test, then lock and tighten the plate.

## 3. Design intent
The technician must measure the spinning hole pattern and maintain three points of engagement while turning. Recessed screw and switch heads exclude the stock fingers. The plate covers the earlier slot-and-latch battery service and must return at its release heading.

`ServiceJoints` declares the captive screw (revolute with friction, a compliant seat washer and a compression stop), rotating bayonet (limited revolute with a brake and a position stop when the interlock is up), moving button and recessed test switch (spring prismatic slides). Drive-hole occupancy comes from short rays through both bores. Real contact with the moving button releases the brake only after the screw has backed out. The bayonet joint releases at the detent and catches again at its entry alignment. Die-cut paper colliders named Label reject suction rim probes on the type label. The slot, screw flats, mat, switch bore and plate are contact geometry. The one-use paint ring under `ServiceJoints/paint` uses the caster snap model. Axial stiffness is 14,500 N/m, with compliant rocking while the rim is held. It releases at the seeded axial load or after cracking. The two collars and their lifting lips use real contact. The green lamp models the powered switch circuit.

The retaining tooth rides on the declared spring slider. A cell pushing upward on its underside above a 5 N median over 0.1 s fractures the moulded root and retracts the tooth. The eccentric stem uses the declared test prismatic joint. A silver contact island marks the stem at one of three seeded clock positions. Normal contact impulses give the two bending moments about that support. Their resultant above 0.016 N·m for a 0.1 s median breaks the stem and disconnects the switch. Neither limit is evaluated from commanded poses.

## 4. Why the stock gripper fails (measured)
The stock fingertip cross-section cannot enter the screw well or the test bore. With the plate removed in the original battery-only task, fingertips pressed on the cover (1 mm past contact) and slid move it less than 1 mm (μ 0.05 top, 10 N rail friction: a drag would need a press of 200 N); a fingertip (18 × 15
mm) does not fit the 1.6 mm slot; with the cover open the battery offers no pinch (3 mm below the channel floor, 1 mm
at its sides) and the latch holds it. `controls/stock_only.py`: a friction drag, a fingertip at the slot, a straddle
of the cover's end, a pinch of the battery. A sturdier blade (`controls/wrong_tool.py`: 2 mm) does not enter the slot,
and the cover moves by about 2 mm at most.

## 5. Tool structure
A sixth printed finger pair spreads two toes into the undercuts to break the paint and park the plate. The socket fits the well and turns the hex. A three-point plate key works the two drive holes and moving button. A cup with an outrigger handles both the plate and the battery latch. The blade slides the cover and probes the latch. A slim pin reaches the test switch.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Seated (bay floor ±1 mm, tilt < 5°, axis ±1.5 mm, ≥ 0.5 mm under the latch, other end inside the bay, terminals within
20° of +x), latched (≤ 0.5 mm), cover closed (≤ 2 mm), old battery in the bin (touching only it), released and still for
the last ≥ 1 s, never dropped, physics integrity (the battery rail and latch are declared under `DetectorJoints`, the service mechanisms under `ServiceJoints`).
The plate must be parked, returned and locked. The switch must register 3.0 s of continuous powered contact and the captive screw must register 0.20 s at 0.40–0.80 N·m. The final parts must be released. A 0.1 s median above 15 N on the switch or 0.80 N·m at the screw seat causes permanent failure. The torque measurement sums normal contact moments about the screw axis over each recorded interval. For the switch the net pushes from individual jaw actors are added before taking the median.

## 8. Stages
Screw loose → plate parked → cover opened → old battery in bin → new battery latched → cover closed → test passed → plate locked → screw tight → done. The verifier requires the complete ordered record as well as the final battery predicates, intact switch and thread.

## 9. What varies between seeds

The original seed distribution sets the detector pose, new battery pose, bin position, latch end and preload. The plate pattern rotates relative to the detector. Bayonet hand and travel, spring forces, switch depth, thread hand and friction vary independently of the visible fixtures.

## 10. Assets and licences
The house `Wainscott_1_int` and its desk are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence: downloaded by each
host with `robodiy platform data behavior`, mounted read-only, never redistributed). The detector, the batteries, the
bin, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the
robot of the platform.

## 11. Risks
The drives' force caps act as the rail friction and the spring (measured: a blade in the slot pushes the cover with
10.0 N). In the version before the correction for platform 0.5.0 the two joints went straight to the world: the rail gave
way to about 0.3 N, so that fingertips could drag the cover open, and a prong could sink into the latch without moving
it. The spring keeps the force that it really had there (0.6–1.3 N preload, not the 3.5–8 N written then). The seat is
precise (0.5 mm from the far wall, 2.5 mm under the latch): the program centres the battery by observing it before
lowering it.
