# Weight onto the balance pan

| Field | Value |
|---|---|
| Setting / robot | Lab: molecular-biology lab, epoxy bench; Franka Panda, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `balance_tweezers`); 1 tool change |
| Hidden property | how hard the draft shield's lid slides (3–8 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab and bench of the dewar task (bench top z = 0.80; robot at the origin on a riser; tool station at
(−0.02, −0.60)). An analytical balance (static): a housing 250 × 220 × 90 mm with its pan (90 mm across, a static
collider, its top 15 mm above the housing) at (0.50, 0.10) ± 12/15 mm; a glass draft shield round it, 170 × 170 mm
inside, 4 mm walls, 150 mm tall; rails along both sides of its top, running 130 mm on behind it. The lid (a rigid body,
0.3 kg: a plate 178 × 178 × 5 mm 0.5 mm above the walls, glass with a metal front edge 30 mm wide, and on that a
handle bar 10 × 80 × 12 mm). A 100 g calibration weight (a rigid body, steel, μ 0.35: body 26 mm across and 24 mm tall, a neck 12 × 4 mm, a
knob 16 × 9 mm) on a felt pad (60 × 60 × 3 mm) at (0.38, −0.20) ± 10 mm.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the lid's slide, a D6 joint world → lid along x from
0 to 130 mm (back, away from the robot), every other axis locked, with a capped linear drive along x (velocity target
0, damping 1e4, force cap = the hidden sliding friction, U(3, 8) N): it slides only while pushed harder than that and
stays where it is let go.

## 2. Goal sentence
"Put the 100 g calibration weight on the balance's pan, gently, and close the draft shield."

## 3. Design intent
A daily lab chore where the instrument's enclosure, not the object, makes the hand useless: the draft shield's only
opening (at most 126 × 170 mm) is smaller than the hand (about 200 × 63 mm) whatever its yaw, and the pan is 140 mm
below the lid, while the stock fingers reach only 46 mm below the hand. The weight has to arrive on the pan gently
(a dropped weight damages a balance), so a long printed tweezers that sets it down from above is needed; the lid has to
be slid open and closed again, which the same tweezers do by pushing its handle.

## 4. Why the stock gripper fails
The hand meets the rails and the lid before its fingertips are below the shield's top; the lowest the stock fingers can
hold the weight leaves it about 70 mm above the pan, and let go there it lands at about 1 m/s (a drop of more than
about 5 mm already exceeds 0.15 m/s). `controls/stock_only.py` (the lid slid back by its handle, the weight taken by its
knob and let go as low as the hand goes, the lid pushed shut): the weight is dropped. Tweezers 68 mm shorter
(`controls/wrong_tool.py`, `short_tweezers`) stop on the rails with the weight about 50 mm above the pan.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `balance_tweezers`
(PA12 finger pair: a stem 16 × 10 mm under each carriage, a neck tapering to a flat blade 12 mm wide and 5 mm thick down
to z 168; TCP (0, 0, 160) = between the blades, 8 mm above their tips, 152 mm below the hand's lower face; grip force
26 N per jaw at that TCP). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `weight_on_pan` | its middle ≤ 10 mm from the pan's middle, its underside within 1 mm of the pan's top, tilt < 5°, in the last row |
| `set_down_not_dropped` | slower than 0.15 m/s in the 0.1 s before it touches the pan, each time it comes down on it (30 Hz positions) |
| `pan_not_overloaded` | the push of the weight, the tool and the robot on the pan, added up, ≤ 10 N (`N`, averaged over 1/30 s; median over any 0.1 s) |
| `shield_closed` | the lid open < 3 mm, in the last row |
| `released_and_still_1s` | all this for the last ≥ 1 s, no robot/tool contact > 0.5 N with the weight or the lid, the weight still |
| `nothing_dropped` | no weight contact > 0.5 N with the bench, the floor or the balance outside its pan |
| `physics_integrity` | the weight and the lid dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Lid open (100 mm) → weight lifted (20 mm) → weight on the pan → lid closed again → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(73000 + seed)`): the balance's place (± 12 mm in x, ± 15 mm in y), the felt pad's
place (± 10 mm); hidden: the lid's sliding friction, U(3, 8) N.

## 10. Assets and licences
The balance, its draft shield and lid, the weight and the felt pad are authored by the scene (this repository,
CC-BY-4.0); the lab and the bench are those of the dewar task (SimReady stool and bin from the image; Poly Haven
surgery HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The lid is guided by its joint only (0.5 mm above the walls, 1 mm from the rails); the long blades are rigid in
simulation; the hand passes about 20 mm above the rails while the weight goes down.
