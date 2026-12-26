# Orange egg into the tray

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a counter by the window; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 egg tongs `egg_tongs`, a finger pair); 2 tool changes |
| Hidden property | how hard the orange egg can be squeezed before its shell cracks (12–20 N, all robot/tool contacts added up, so both jaws count) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the carafe task (counter top z = 0.80; the robot on a 12 mm riser). An egg box (118 × 170 × 35 mm,
static) at (0.47, 0.06) ± 15 / 20 mm: six cups in 2 rows (x) × 3 columns (y) at a 52 mm pitch, each a seat (Ø18, its
top 25 mm above the counter); a top plate with 36 mm square openings round the eggs; posts between the cups (two cones
Ø24 → Ø16 between four cups, six Ø12 along the walls; 40 mm above the box). Six eggs (convex hulls of 55 points: 43.6
mm across flats at half height, 57 mm tall, a flat bottom to stand on; reaching 47 mm above the box; wet, friction
0.15 with combine mode min): five static, the orange one a free rigid body (50 g). The lid (a rigid body, 60 g; 118 ×
170 × 55 mm with 2 mm walls and a 36 × 40 × 2 mm tab at the top of its front) on the declared hinge. An egg tray with
two cups (a seat as in the box in a socket Ø52 outside whose inside stays 1 mm outside an egg's lower part, Ø39
at its top 14 mm above the seat; 60 mm apart along y) at (0.38, −0.22) ± 10 mm. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the lid's hinge, a revolute joint world → lid about y
at the box's back top edge, 0–120°; opening lifts the front. The lid's collisions with the box are filtered (the hinge
guides it). Its centre of mass is above the hinge at about 58°: past that it falls onto its stop, short of it shut.

## 2. Goal sentence
"Open the egg box, move the orange egg into the left cup of the egg tray without cracking it, and close the box."

## 3. Design intent
A fragile, slippery part in a tight array: the only place a wet egg can be held is its middle, where the gaps to its
neighbours are 8 mm; a hidden limit on the squeeze, judged from the contact log; a hinged lid to open and close with
the stock fingers around the printed tool (two tool changes).

## 4. Why the stock gripper fails
The fingertips are 15 mm thick and the gaps between the eggs at their middle 8 mm; turned 45°, past the posts. They
stop on the neighbouring eggs (or the posts) above the orange egg's middle and close on its upper half, whose wet
shell (friction 0.15) slides out from between them; closed harder, it cracks (pressed down between
the eggs with 40 to 60 N they lifted it in two of three tries, with 29 and 45 N on its shell). `controls/stock_only.py` (the lid opened
as the reference does; then the jaws along y, open 60 mm over the egg, down until they stop, closed to 36 mm and
lifted; the box closed): the egg stays in its cup. Turned 45° the fingertips stop on the posts; turned 90° over an egg
of the back row the hand meets the open lid. Tongs with 12 mm blades (`controls/wrong_tool.py`, `thick_tongs`) stop on
the neighbouring eggs before they reach the orange one's middle.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `egg_tongs` (a PA12
finger pair: under the stem a blade 16 mm wide and 2 mm thick, 50 mm long, down to z 80; TCP (0, 0, 72) = between the
blades, 8 mm above their tips) → T00. Two tool changes, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `egg_in_left_slot` | its middle ≤ 10 mm from the left cup's axis, its underside within 6 mm of the cup's seat, tilt < 30° |
| `egg_not_cracked` | the robot/tool contact force on it (`F`: all contacts added up, each 1/30 s with its highest value; median over any 0.1 s) never above the hidden limit |
| `box_closed` | the lid open < 3° at the end |
| `released_and_still_1s` | all so for the last ≥ 1 s, no robot/tool contact from 0.49 N (the egg's weight) on the egg or the lid, the egg still (< 1 cm/s, < 0.1 rad/s) |
| `nothing_dropped` | no egg–counter or egg–floor contact from 0.49 N |
| `physics_integrity` | the egg and the lid dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Box open (90°) → egg lifted (20 mm) → egg in the left cup → box closed again → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(69000 + seed)`): the box's place (± 15 / 20 mm), which egg is orange (one of six), the
tray's place (± 10 mm); hidden: the shell's limit U(12, 20) N.

## 10. Assets and licences
The box, the eggs, the posts and the tray are authored by the scene (this repository, CC-BY-4.0); the kitchen, the
counter and the station are those of the carafe task (NVIDIA HDRI and SimReady props from the image). The Franka Panda
is the robot of the platform.

## 11. Risks
The eggs are 55-point convex hulls (dodecagons in plan, flats facing the jaws), not smooth, with their centre of mass
3.5 mm below the middle, inertia x3 and angular damping 2 (solver stability between two stiff jaws); the shell's crack
is a force threshold on the contact log, not a fracture; the seats, the sockets and the posts are polygonal (16 sides);
the tab turns between the stock fingers' pads under friction while the lid swings; an egg held by
friction creeps and turns slowly between the blades (about 0.5 mm/s in the reference).
