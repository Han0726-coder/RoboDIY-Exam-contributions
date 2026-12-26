# Birthday table: cake, candle, wine and muffins

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a kitchen counter; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (suction cup `cover_cup`, wide jaws `ring_jaws`, narrow fingers `gap_fingers`, cork puller `cork_prongs`, oven hook `tray_hook`); 5 tool changes; `max_prints = 5` |
| Hidden property | how hard the baking ring sticks to the cake (6–14 N), the cork grips the glass (8–14 N), the grease holds the muffin tray (3–7 N on top of its friction) |
| Author | Yunbei Zhang |

## 1. Scenario
One kitchen counter (top z = 0.80; the robot on a 12 mm riser), all stations 0.33–0.70 m from the robot's base. Positions are
nominal; section 9 gives the ranges.
- **Cake** (static) at (0.49, 0.03) on a gold board Ø236 × 4 mm: Ø150 × 64.5 mm. Round it the **ring** (rigid, 0.25 kg, steel:
  Ø159 outside, Ø156 inside, 60 mm tall), 3 mm clear of the cake, its rim 4 mm below the cake's top. On the cake the holder (static, Ø28
  × 16 mm) with a hole Ø9.4 × 14 mm. Over it all the **cover** (rigid, 0.32 kg, clear acrylic: Ø200 × 115 mm, wall 3 mm, a flat
  closed top) with a paper sticker Ø52 (a collider of its own, 0.8 mm proud; the platform's seal check refuses it).
- **Mat** (static, Ø230 × 4 mm) at (0.36, −0.25); **sink tray** (static, 210 × 210 mm, floor 3 mm, rim 12 mm) at (0.02, 0.42).
- **Candle box** (static, 90 × 75 mm, 45 mm tall) at (0.34, 0.185): 4 rows of 5 candles at a 15 mm pitch, 8 mm across flats and 75
  mm long, 33 mm of each standing out of the box. 19 are static; the **candle** in the birthday colour (rigid, 8 g, μ 0.45) is not. The
  greeting card (static, a folded tent 104 mm wide) at (0.715, 0.165) shows the colour on both faces.
- **Bottle** (rigid, 2.8 kg, free) at (0.61, −0.24): body Ø105, 280 mm tall, a bore Ø24 × 46 mm in its neck. In it the **cork** (rigid,
  Ø18 × 44 mm, 8 g, μ 0.7), flush with the lip. A saucer (static, Ø120 mm, rim 10 mm) at (0.66, −0.07).
- **Oven** (static, 260 deep × 300 wide × 250 mm tall) at x = 0.42, its front at y = 0.48, opening toward −y: a cavity 260 mm wide
  and 180 mm tall, the rack 85 mm above the counter, the open door (190 × 280 mm) 2 mm lower. On the rack the **muffin tray** (rigid,
  0.9 kg, 150 × 210 mm, μ 0.3; a sheet, skirts, six cups, six muffins), its front edge 30–60 mm inside; in its front margin a
  handle slot 30 × 18 mm.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- `RingStick`: a D6 joint world → ring (height and level locked, the rest free) that breaks at the hidden force, lifted or pushed down;
- `CorkGrip`: a fixed joint bottle → cork that breaks at the hidden force; the cork then slides freely in the bore;
- `Grease`: a D6 joint world → tray that keeps it square on the rack (sideways and turns locked, height free) with a capped drive along
  the way out (velocity target 0, damping 1e4, force cap = the hidden hold). Once the tray is entirely out of the oven the
  runtime hook lowers the joint's break force and torque: it lets go (logged in `audit.json`).

The berries, the wicks, the bands on the candles, the plates, the glasses and the party decoration are visual only.

## 2. Goal sentence
"Finish the birthday table: take the cover and the baking ring off the cake, stand the candle in the birthday colour in the holder
on the cake, pull the cork out of the wine bottle onto the saucer and the hot muffin tray out of the oven onto its door."

## 3. Design intent
A chain of three jobs on one cake (the cover hides the ring; the ring's way up is blocked by a candle that was set too early, and
the hand cannot reach the holder under the cover) and two free jobs beside it. Each asks for its own tool for a reason one can
see: no edge to grip, too wide, a crowd of neighbours, a thin deep gap, an opening too low for the hand. The agent reads the
colour off a card, finds a sealing place beside a sticker, plans its prints (at most five) in one episode without resets, and holds back its force
on the cake and on the tray.

## 4. Why the stock gripper fails
Measured by `controls/stock_only.py` (public scene):
- the cover is 200 mm across and the ring 159 mm, the fingers open to 80 mm; lowered onto the cover's top, in the middle and at its edge, the fingertips stop on it and close on nothing; it does not move, and it covers the ring;
- the gaps between the candles are 7 mm, a fingertip is 15 mm thick and 18 mm wide: square (two ways) and at 45° the fingertips stop on the neighbours' tops, about 20 mm above where they would hold, and close on nothing
  (by the sizes, not simulated: a candle in one of the box's four corners has two free sides, and there the stock fingers can hold it, at 45° and 6 mm outward);
- the gap round the cork is 3 mm: they stop on the bottle's lip and close on nothing;
- the oven's opening ends 215 mm above the counter; with the fingertips at the tray's height the hand is in front of the oven's
  upper edge: the arm meets the oven's front 116 mm short of the slot. The tray is hot, so they may not touch it anyway.

`controls/wrong_tool.py`: a cork puller with prongs 3.0 mm thick instead of 1.4 mm: at three angles their tips stop on the bottle's lip (0.5 mm above it) and the cork does not move.

No tool of the reference does another one's step:
- tried in development on the public scene: `gap_fingers` at the cork (blades 3 mm thick in a 3 mm gap): they stop on the lip, the cork does not move;
  `cork_prongs` at the candle (their faces stay 9 mm apart with the jaws shut, the candle is 8 mm across): they go down beside it, but shut they do not reach it; the candle does not rise;
- by their sizes, not simulated: `ring_jaws` close to 90 mm and open to 170 mm (the cover is 200 mm, the cork 18 mm, the candle 8 mm across);
  the cup seals only on the cover; the finger tools reach 72 to 92 mm below the hand's lower face and end in front of the oven; the
  hook's prong points down and lifts nothing.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference: T00 → `cover_cup`
(TPU95A flange tool, lip 36 mm across, 100 mm below the hand, 60 N) → `ring_jaws` (TPU95A finger pair, faces 45 mm outward: 90–170 mm
apart) → `gap_fingers` (PA12 finger pair, blades 8 × 3 mm, 42 mm long) → `cork_prongs` (TPU95A finger pair, prongs 4 × 1.4 mm, 40 mm long)
→ `tray_hook` (PA12 flange tool: an arm 100 mm long, a prong 22 mm down). Five tool changes, five prints.
Four prints are enough: the three official runs that solved the task made four.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `cover_on_the_mat` | at the end its middle ≤ 14 mm from the mat's, its lower edge within 1.5 mm of the mat's top, tilt ≤ 2° |
| `ring_in_the_sink_tray` | at the end its middle ≤ 20 mm from the sink tray's in x and in y, its lower edge within 5 mm of the floor, tilt ≤ 5° (either way up) |
| `candle_in_the_holder` | at the end its lower end ≤ 3 mm from the hole's axis and within 3 mm of the hole's floor, tilt ≤ 10° |
| `cork_on_the_saucer` | at the end its middle ≤ 50 mm from the saucer's middle, −2 to 30 mm above its floor |
| `muffin_tray_on_the_door` | at the end its back edge ≥ 5 mm in front of the oven, its front edge on the door, its underside within 3 mm of the door's top, tilt ≤ 5° |
| `cake_not_pressed` | the push of the robot and its tool on the cake and the holder ≤ 10 N (`N` of the contact log, averaged over 1/30 s; median over any 0.1 s); what the candle, the ring or the cover press on them does not count |
| `bottle_standing` | tilt ≤ 10° at the end, never > 30° |
| `muffin_tray_only_by_a_tool` | no contact (from 0.5 N) of the robot's links or stock fingers with the tray; the tool's push on it ≤ 30 N (`N`, averaged over 1/30 s; median over any 0.1 s) |
| `hot_oven_untouched` | no contact (from 0.5 N) of the robot or its tool with the oven's walls or rack (the door is allowed) |
| `nothing_dropped` | no contact (from 0.5 N; the candle and the cork, which weigh 0.08 N, from 0.07 N) of the cover, ring, candle, cork or tray with the counter or the floor, nor of the bottle with the floor |
| `released_and_still_1s` | for the last ≥ 1 s all five places hold, no robot/tool contact with any part (from 0.5 N, candle and cork 0.07 N), nothing attached, each part moves ≤ 2 mm |
| `physics_integrity` | the six parts dynamic with gravity at the end; only declared joints on them; no suction joint left on |

## 8. Stages
Cover on the mat → ring in the sink tray → candle in the holder → cork on the saucer → muffin tray on the door → done. A stage is
a state of the world, so jobs done in another order count when their turn comes.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(260000 + seed)`): every station's place (± 8 to 10 mm in x and y), the cover over the cake (± 4 mm), the
sticker on the cover (its middle 8–22 mm from the cover's, any way), the holder on the cake (± 12 mm), the birthday colour (one of six), its
candle's place in the box (one of 20) and the other candles' colours, how far the muffin tray sits inside (30–60 mm), the card's turn. Hidden:
the three forces listed at the top, uniform in their ranges.

## 10. Assets and licences
Everything on the counter is authored by the scene (this repository, CC-BY-4.0), after the kitchen tasks it is made of; the
backdrop is theirs too (NVIDIA HDRI from the image). The Franka Panda is the robot of the platform.

## 11. Risks
- The ring's stick and the cork's grip are joints with a break force: they let go all at once, and a cork that has let go slides without
  the drag a real one has.
- The cake is rigid; "pressed" is a force threshold on the contact log. The wine is visual (a spill is a tilt over 30°).
- The candle weighs 8 g (a real one 4 g) and its inertia is raised 1.5 times: a lighter one jitters between two stiff jaws.
- The clear cover is seen in the depth images as the renderer sees it: its walls may be missing there, its edges are not.
- Printed tools are rigid in the simulator: real 1.4 mm prongs and TPU jaws would flex by millimetres.
