# Open the panel fuse holder

| Field | Value |
|---|---|
| Setting / robot | Electronics: ESD service bench in a warehouse bay; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `fuse_driver`); 2 tool changes |
| Hidden property | how stiff the cap's push spring is (2–4 N/mm) and how hard it turns on its bayonet (0.08–0.15 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench of the DIP-switch task (worktop z = 0.78; robot at the origin on a riser; tool station at (−0.02,
−0.60)). A power amplifier (260 × 340 × 90 mm, static) lies on its front at (0.47, 0.04) ± 15/20 mm, its rear panel up:
mains inlet, fan grille, jacks and binding posts (visual) and, at (−70, −110) mm from its middle, a panel-mount fuse
holder: a bezel 20 mm across, 3 mm proud of the panel, over a 14.4 mm bore (static rings), a narrower bore for the
fuse under it and a floor. The cap (a rigid body, 20 g): a head 13.6 mm across and 12 mm tall whose top, 7 mm below
the bezel's top, is grey and carries a dark slot 2.4 × 9 × 2.5 mm (four convex pieces round it), knurled sides (μ 0.8),
and the 5x20 mm fuse under it (33 mm long in all); the slot's direction U(−30°, 30°). A parts tray (80 × 80 mm, walls
16 mm) at (0.36, −0.25) ± 10 mm.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the bayonet, a D6 joint world → cap whose frames are
turned so that the joint's x is world z: along x −3 to +17 mm with a linear spring drive toward 0 (stiffness hidden,
U(2, 4) N/mm, damping 20 N s/m); turning about x 0 to 90° with an angular drive (velocity target 0, damping 1e4) whose
force cap the runtime hook switches between 1000 N m (locked) and the hidden turning torque, U(0.08, 0.15) N m
(unlocked: pushed in 2 mm or turned 10°); every other axis locked. At 85° the hook moves the spring drive's target to
+16 mm (the cap pops up 9 mm out of the bezel); once it is up, the hook switches on a ledge under its head (a static
ring 0.7 mm below where it stands), so that a cap that is let go of again stays up; once the cap is pulled 0.8 mm
further up, it lowers the joint's break force to 6 N.

## 2. Goal sentence
"Open the fuse holder in the amplifier's rear panel and put its cap, with the fuse, in the parts tray."

## 3. Design intent
A real service step behind any mains-powered device: the fuse holder's cap is a push-and-turn bayonet that sits down
its bezel, made to be opened with a small screwdriver, not with fingers. The push (against an unknown spring), the
turn (against an unknown torque) and the moment it lets go must be managed through the tool; then the cap pops up and
the stock fingers can take it out. Two tool changes, one print.

## 4. Why the stock gripper fails
The cap's top is 7 mm down a 14.4 mm bore: a fingertip (18 × 15 mm) reaches at most about 5.1 mm into it,
corner first, so nothing of the stock fingers touches the cap; unpushed it does not turn (1000 N m). `controls/stock_only.py`
(closed tips pressed onto the bezel and turned 90°, then tilted 40° corner-first, then the jaws closed round the bezel):
the cap stays locked. A blade 3.0 mm thick (`controls/wrong_tool.py`, `fat_driver`) does not enter the 2.4 mm slot: it
lands on the cap's top and pushes it in, and the program gives up.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `fuse_driver`
(rigid PA12 flange tool: a 10 × 10 mm shaft down to z 55, a taper to a flat blade 7.5 × 1.5 mm from z 64 to 80; TCP
(0, 0, 80) = the middle of the blade's tip) → T00. Two tool changes, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cap_in_tray` | its middle within 35 mm of the tray's middle in x and in y, 2 mm below to 25 mm above the tray's floor, in the last row |
| `released_and_still_1s` | so for the last ≥ 1 s, no robot/tool contact > 0.15 N with the cap (it weighs 0.2 N), the cap still |
| `nothing_dropped` | no cap–bench or cap–floor contact > 0.15 N |
| `physics_integrity` | the cap dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Cap pushed in (2 mm) → cap turned (85°) → cap out (20 mm up) → cap in the tray → done. The first does not show that the
slot was found: a blade that presses beside the slot pushes the cap in too.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(74000 + seed)`): the amplifier's place (± 15 mm in x, ± 20 mm in y), the slot's
direction (± 30°), the tray's place (± 10 mm); hidden: the turning torque, U(0.08, 0.15) N m, and the spring,
U(2, 4) N/mm.

## 10. Assets and licences
The amplifier, the fuse holder, its cap and fuse and the tray are authored by the scene (this repository, CC-BY-4.0);
the bay and the bench are those of the DIP-switch task (Poly Haven warehouse HDRI, CC0). The Franka Panda is the robot
of the platform.

## 11. Risks
The bayonet's lock, pop, ledge and release are changes made by the scene's runtime hook (declared here and in
scene.py); at the pop the cap's spring presses on the blade (up to about 50 N) until the blade is lifted; the blade
carries the turning torque on a 1.5 mm section (rigid in simulation).
