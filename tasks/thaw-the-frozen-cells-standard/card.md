# Thaw the frozen cells: dewar, cryo tube, warm medium and dish

| Field | Value |
|---|---|
| Setting / robot | Lab: a cell-culture bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (T-key `t_key`, tweezers `long_tweezers`, tongs `bath_tongs`, lid flipper `flipper`, suction cup `lid_cup`); 6 tool changes, one of them back to the T-key; `max_prints = 5` |
| Hidden property | the stopper's weight (0.8–1.1 kg) and seal (10–16 N on top); how hard the frost holds the tube (1.5–4 N), the tube lid's latch (2–5 N at the tab), the flask's clamp (6–10 N); how the petri dish's lid sticks, pulled (8–14 N) and turned (35–55 mN m) |
| Author | Yunbei Zhang |

## 1. Scenario
One laboratory bench (top z = 0.80; the robot on a 12 mm riser), its stations within 0.72 m of the base. Nominal places;
section 9 gives the ranges.
- **Dewar** (static, Ø200 × 250 mm) at (0.57, 0.07): a bore Ø103 with a recess Ø124 × 15 mm at its top. In it the **stopper**
  (rigid, 0.8–1.1 kg: a cap Ø120 × 15 mm, flush, over a plug Ø100 × 40 mm with a tapered end). Its only handle is a T-slot 12 ×
  30 mm through a 4 mm plate over a chamber Ø34 × 9 mm. A rubber mat (160 × 160 × 5 mm) at (0.33, 0.17).
- **Insert** in the dewar, its top 105 mm below the rim: three wells Ø10.2 on a 26 mm radius. Two static closed tubes with
  blue lids and the **marked tube** (rigid, 30 g: body Ø9 × 43 mm with a tapered bottom, rim Ø12 × 1 mm) with its red **lid** (rigid, 5 g: Ø12
  × 2 mm, a tab 3 × 5 × 0.8 mm), hinged on the tube. A seated tube's neck stands 10 mm clear of the well under the rim.
- **Thaw block** (static, 76 × 112 × 40 mm) at (0.42, −0.17): 4 columns (x, 16 mm apart, 4 mm between rims) × 5 rows (y, 20 mm
  apart, 8 mm between rims), 19 static closed tubes, one free well in the back column (rows 2–4).
- **Water bath** (static, 184 × 294 × 274 mm) at (0.33, 0.47): under a cover with one opening 130 × 105 mm stand three flasks, 85 mm
  apart; the middle **flask** (rigid, 0.35 kg, base Ø80, neck Ø32, lip Ø38, 130 mm tall) stands under the opening, its lip 124 mm
  below the cover's top. A cork mat (Ø120 × 8 mm) at (0.55, 0.34).
- **Petri dish** (rigid, 0.15 kg, Ø90 × 14 mm) at (0.55, −0.33) on a silicone mat (150 × 150 × 3 mm, μ 1.2), its **lid** (rigid, 25 g, Ø95 mm)
  lying on its rim, stuck.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- `Seal`: D6 world → stopper, rotations locked, a velocity drive along z (damping 1e4) capped at the hidden seal; 20 mm up the
  runtime hook lowers its break force and torque and the stopper is free. Put back, it lies loose.
- `Frost`: D6 world → tube (z and uprightness locked), breaks at the hidden force.
- `LidHinge`: revolute tube → lid, 0–110°. `LidLatch`: D6 tube → lid that locks only the turn about the hinge; the runtime
  hook switches it off once a tool has pushed the lid's underside up with a moment above the hidden pop force × 13.5 mm for 4
  physics steps (17 ms) running.
- `Snug0`–`Snug3`: D6 world → tube (turns locked, z limited upward only), off at the start. When the tube has stood in the free
  well for 0.3 s (≤ 1.2 mm off its axis, ≤ 0.8 mm from its floor, ≤ 3°, still) the hook places the next one at the tube's pose and
  switches it on: a snug fit that breaks at a pull of 20 N.
- `Clamp`: D6 world → flask, all locked but the height, which is a spring (10 N/mm) that only a pull up loads; breaks at the hidden
  hold, so the flask comes free when it is pulled up with the hold plus its weight (3.4 N), 9.4–13.4 N. No torque limit.
- `DishSeal`, `DishTwist`: D6 dish → dish lid; the first locks everything but the turn (0.3 mm of play
  sideways; z limited upward only: the rim carries a press) and breaks at the hidden pull, the second
  locks only the turn and breaks at the hidden twist. Once the lid has turned 2° (or left its seat) the hook switches the first off.

Every runtime change is logged (`audit_extra`). No pose writes.

## 2. Goal sentence
"Get the frozen cells ready for plating: move the red-lidded cryo tube from the dewar into the thaw block and open its lid there,
close the dewar again, stand the middle flask of warm medium on the cork mat, and lay the petri dish's lid beside the dish."

## 3. Design intent
A real bench chore made of small jobs, each asking for its own tool for a reason one can see: a flush cover with only a slot, a
deep vessel, an opening the hand does not pass, a thin tab in a narrow gap, a flat stuck lid. The jobs depend on each other: the
stopper hides the tube and has to go back; how the tube is set down (which way its tab points) decides how its lid can be opened
later; the tube must stay in its well while its lid is forced. The agent plans five prints for six jobs in one episode without resets.

## 4. Why the stock gripper fails
Tried by `controls/stock_only.py` (public scene):
- the stopper is 120 mm across and flush in its collar, the fingers open 80 mm: across it they stop on its top and close on nothing; the
  two closed tips (18 × 30 mm) do not enter the 12 mm slot, nor did one tip (18 × 15 mm) at its side: they stop on the top, the stopper stays;
- with the stopper on, the tube is out of reach; without it the fingers (46 mm below the hand, which does not enter the 103 mm neck)
  would end about 50 mm above its neck. In the block a fingertip (18 × 15 mm) enters neither the 8 mm nor the 4 mm gaps;
- through the bath cover's opening the fingertips end about 80 mm above the flask's lip: the hand (200 × 63 mm) does not pass;
- the petri dish's lid is 95 mm across and flat: the tips stop on its top and close on nothing.

`controls/wrong_tool.py`: a T-key with a head 10 mm thick: the chamber is 9 mm deep, the head stops 2.5 mm below the stopper's top, still
inside the slot, and cannot turn; the stopper stays on.

With the tube's tab turned to the open side of the block (+x) the T-key could, by its size (not tried), also open the lid; that is
allowed. With the tab toward −x, over the 4 mm gap, as in the reference, no tool of the reference does another one's step:
- tried in development (public scene): `long_tweezers` and `bath_tongs` stop on the stopper's top (wider than the slot either way) and on
  the petri lid; `long_tweezers` end above the flask's lip, the hand on the bath's cover; `bath_tongs` can lift the tube out of the open dewar,
  but over the thaw block their 13 mm thick pads stop on the neighbours' lids, 14 mm too high to set it down;
- by their sizes (not tried): the T-key, the flipper and the cup have no jaws for the tube or the flask; the T-key's 7 mm shaft and 24 mm
  head do not enter the 4 mm gap at the tab, nor do the tweezers' tips; the cup seals only on the petri dish's lid.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference: T00 → `t_key` (PA12
flange tool: a 7 mm shaft, a head 24 × 7 × 5 mm at z 100) → `long_tweezers` (PA12 finger pair: stiff legs to z 100, thin tips 13 × 2.5
mm with pads 7 mm tall at z 120, 6 mm apart with the jaws shut) → `t_key` → `bath_tongs` (TPU95A finger pair: prongs 16 × 8 mm, pads
30 mm tall, 186 mm long; by friction they hold about 13 N, at a stronger clamp the flask slides 5 mm until its lip lies on the pads) → `flipper` (PA12 flange tool: a blade 1.8 × 2 mm with a T-foot 10 mm long, its arms rising 0.5 mm toward their tips) → `lid_cup` (TPU95A flange tool: a lip
20 mm across on a 90 mm stem, 18.8 N). Six tool changes, five prints.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `dewar_closed` | at the end the stopper's top within 2 mm of the collar's, ≤ 4 mm off the axis, tilt ≤ 2° |
| `tube_in_the_thaw_block` | at the end the marked tube ≤ 2 mm off the free well's axis, its bottom within 2 mm of its seated height, tilt ≤ 5° |
| `tube_open` | the latch let go while the tube stood in the free well (as above); at the end the tube there, its lid open > 90° |
| `flask_on_the_cork_mat` | at the end its base within 1 mm of the mat's top, ≤ 25 mm off its middle, tilt ≤ 3° |
| `dish_open_lid_beside_it` | at the end the lid's middle ≥ 95 mm from the dish's, its lowest point ≤ 3 mm above the bench; the dish moved ≤ 15 mm, tilt ≤ 5° |
| `dish_stays_down` | the dish never more than 2 mm off its mat |
| `flask_never_tipped` | the flask never tilted more than 20° |
| `neighbours_left_alone` | the robot's and its tools' push on the static tubes and flasks (`N` of each one, averaged over 1/30 s, added over all of them: jaws opened between two of them push on both; median over any 0.1 s) never above 15 N |
| `nothing_dropped` | no touch (from 0.5 N; the tube with its lid, 0.34 N heavy, from 0.3 N; the dish's lid, 0.25 N, from 0.2 N) of the stopper, the tube with its lid, the flask or the dish with the bench or the floor, nor of the dish's lid with the floor |
| `released_and_still_1s` | for the last ≥ 1 s all of these places hold, the robot and its tool touch no part (the same forces), nothing attached, each part moves ≤ 1 mm |
| `physics_integrity` | the six parts dynamic with gravity at the end; only declared joints on them; no suction joint left on |

## 8. Stages
Stopper off the dewar (60 mm up) → marked tube in the thaw block → stopper back in the dewar → flask on the cork mat → tube open →
dish open → done. A stage is a state of the world and counts on its own: the jobs may be done in any order, and one that is
skipped does not hide the others.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(230000 + seed)`): every station's place (± 8 to 10 mm in x and y), the slot's direction (± 25°), the
insert's turn (0–120°), which of its three wells holds the marked tube, that tube's turn (± 40°), the free well's row (one of three).
Hidden: the weight and the forces listed at the top, uniform in their ranges.

## 10. Assets and licences
Everything on the bench is authored by the scene (this repository, CC-BY-4.0), after the laboratory tasks it is made of; the backdrop is
theirs too (NVIDIA HDRI and SimReady props from the image). The Franka Panda is the robot of the platform.

## 11. Risks
- The holds are joints: they let go all at once. The latch is judged from the contact log, not from a deforming snap.
- The marked tube weighs 30 g and its lid 5 g (a real one about 2 g and 0.3 g) with raised inertia: solver stability for a hinged pair of
  small parts between stiff jaws.
- The tubes and flasks are drawn opaque: the renderer shows see-through parts through the walls in front of them.
- The stopper's roughness and the frost on the tubes, which keep a suction cup from sealing, are declared (`SEALABLE`), not simulated.
- Printed tools are rigid in the simulator; the tweezers' thin tips and the flipper's blade would flex by a millimetre or so.
