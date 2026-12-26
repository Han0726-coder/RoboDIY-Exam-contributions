# Olives from the stoneware jar

| Field | Value |
|---|---|
| Setting / robot | Kitchen (BEHAVIOR-1K `Ihlen_1_int`, rooms `kitchen_0`, `living_room_0`, `dining_room_0`, `corridor_0`); Franka Panda, one arm, fixed base on a pedestal, facing −y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house, the bowl and the olives are BEHAVIOR-1K assets, the jar and its lid are the task's own |
| DIY | ×1 (`blade_tongs`); 2 tool changes, with a change back to the stock fingers |
| Hidden property | the neck's inner diameter (38–44 mm), the olives' friction (μ 0.08–0.13) and where they lie inside the opaque jar (not reported; seen only through the open neck, clearly in the depth image) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen peninsula (top z 0.900). The jar (the task's own, glazed stoneware, 2300 kg/m³, μ 0.5 combine `min`): a body
of 40 mm inner radius and 4 mm wall, a rounded shoulder, a 25 mm neck (3.5 mm wall) with a rolled lip, 177 mm tall; its
collision is 113 convex pieces (base disc, 32 body staves, 32 shoulder segments, 24 neck and 24 lip segments); a free body.
The lid (the task's own, 50 g, μ 0.5): a 12 mm plug 1.5 mm narrower than the neck with a 2 mm lead-in, a 5 mm flange
2 mm wider than the lip, an 18 × 40 mm knob; a free body. Six BEHAVIOR-1K olives (category `olive`, models
ghjddf/gtitsg/mhnfdr/npbtjs/rstwkd/rzktwr, scale 0.94–1.02, 4.5–6 g) spawned in layers inside the jar settle into a pile;
their skin friction is a material bound to them before the simulation plays (static = dynamic, combine `min`). The
BEHAVIOR-1K bowl `hitnkv` west of the jar. The arm stands on a 0.24 × 0.24 m pedestal at (−1.85, 4.15), base z = 0.86,
facing −y; the tool station is north-east of it at (−1.25, 4.25). No declared mechanism.

## 2. Goal sentence
"Get three olives out of the narrow-neck stoneware jar into the bowl, then close the jar again with its lid."

## 3. Design intent
Deep, nearly blind access through a narrow, unreported neck: a tool must be long and thin enough to open inside the neck
yet grip slick olives; the neck is measured by contact, the olives are found by trying, or in a depth image taken through the
open mouth (the jaw opening says whether something is held), and the jar, light and free, must not be knocked over. The
lid adds a change back to the stock fingers and a precise re-insertion.

## 4. Why the stock gripper fails (measured in the original setup)
The closed fingers (18 × 30 mm at the tips, 21 × 48 mm from 35 mm above them on) jam in the neck (38–44 mm): 11 mm below the
lip in the public scene, less than 35 mm in the widest neck; the olives lie 14–16 cm down.
`controls/stock_only.py`: straight and tilted reaches into the neck between lifting and replacing the lid. Thin tweezers
(`controls/wrong_tool.py`: 4 × 3 mm blades) let most of the slick olives squirt out: one try in many brings one up, not
three (measured: 4 mm pads can lose even a centred olive, 14 mm pads hold within ±4 mm of centre). Pouring needs no printed
tool and is not allowed: with the jar gripped by its neck and turned over, the stock fingers brought five olives into the
bowl (`controls/stock_pour.py`).

## 5. Tool structure
Open set. T00 (lid off) → `blade_tongs` (PA12 finger pair: a uniform 12 × 2.5 × 206 mm blade per finger, the last 16 mm
the pads; 21 N per jaw after lever derating; TCP 8 mm above the tips) → T00 (lid back). Recovery: a missed grasp is
retried at the next grid point; something other than an olive is dropped back into the jar.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Three in the bowl, nothing spilled (every olive in the bowl or the jar; none ever on the floor), jar upright (< 10°, moved
< 30 mm; at no moment tilted by 45° or more: no pouring), bowl upright (< 15°, moved < 50 mm), lid back (≤ 3 mm off the axis, flange −1.5…+2.5 mm from the lip's top,
< 6°, touching only the jar), lid removed at some moment (> 30 mm from the mouth), released and still for the last ≥ 1 s,
physics integrity. A touch counts from 0.5 N (on the lid 0.49 N, on an olive 0.04 N).

## 8. Stages
Lid off → an olive out of the jar → three olives in the bowl → lid back → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(17000 + 3 · seed)`). Hidden: the neck's inner diameter U(38, 44) mm (the lid's plug follows
it), the olives' μ U(0.08, 0.13). Varies: the olive models, scales and masses, their spawn points (and so the pile), the
jar's and the bowl's places (±20 mm, ±15 mm).

## 10. Assets and licences
The house `Ihlen_1_int`, the bowl and the olives are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence: downloaded
by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The jar, the lid, the
pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the robot of the
platform.

## 11. Risks
The blind search can take long (the episode has 2400 s of simulated time). The olives' friction is bound before play;
the measured bounds of the bowl and the olives come from the authored stage. Olives are rigid (a real olive is
compliant); no brine, friction only.
