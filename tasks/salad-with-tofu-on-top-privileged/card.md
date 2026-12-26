# Tofu salad

| Field | Value |
|---|---|
| Setting / robot | Kitchen (BEHAVIOR-1K `Beechwood_0_int`, room `kitchen_0`), the kitchen island; Franka Panda, one arm, fixed base on a pedestal, facing −y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the bowl, the lid, the salad, the board, the tofu and the bump block are the task's own |
| DIY | ×2 (`long_paddle`, `long_tongs`); 3 tool changes, with a change back to the stock fingers |
| Hidden property | the tofu's wetness (friction 0.12–0.26) and crush strength (about 8.0–17.3 kPa, higher for a more slippery block); the bump: its delay after the tool first touches the salad (8–30 s), its direction (−x ± 20°) and its distance (40–70 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen island (top measured at build time: z 0.870; nominal 0.880). The deep salad bowl (the task's own: a 48-gon base
disc and 48 convex wall staves, inner radius 95 mm, 200 mm deep inside, inner floor 22 mm above its base, 6 mm wall;
5 kg, μ 1.0 combine `min`; a free body) holds 24 red tomato cubes (17 mm, 2.5 mm chamfers, 4.5 g) and 24 green cucumber
chunks (22 × 22 × 10 mm, 1.5 mm chamfers, 4 g), one convex hull each, μ 0.35, max depenetration velocity 0.3 m/s
(declared solver setting); they spawn on a 24 mm grid on their colour's side of a line through the bowl's axis and settle.
The lid (the task's own: a disc 224 × 6 mm, a knob 32 × 35 mm, a 24-sector lip ring 8 mm deep tapering from 186 to
170 mm; 450 g, μ 0.5) lies on the island at (−0.32, −7.04). The arm stands on a 0.24 × 0.24 m pedestal at (−0.78, −6.50),
base z = 0.86, facing −y; the tool station is at (−0.07, −6.45). A cutting board (the task's own, 280 × 180 × 18 mm,
1.0 kg, μ 0.6) on the island at (−1.16, −7.085) carries the tofu block (120 × 55 × 30 mm, 200 g; 12 rigid 10 mm slices,
one convex box each, the block's friction, combine `min`, max depenetration 0.3 m/s, bonded by 11 declared fixed joints
under `/World/Cell/TofuBonds`), its axis at 90° ± 15°. Inspired by SwapBot (Zhang et al., 2026: stirring salad and
handling tofu with swapped-in tools); here the agent designs its own tools.

Declared tofu model (state in every trace row under `tofu`; event `tofu_crushed`): per trace row (30 Hz), from the last
physics step's contacts of the robot/tools with the slices, the contacts of one tool body on one side of the block
(dominant normal axis, the side of the block's centre) are summed over the slices; pressure = normal force / the area of
that side of the slices it touches (10 × 30 mm per slice on a long side, 10 × 55 mm on the top or the underside, 55 × 30 mm on an end); above the
crush strength for 6 rows (0.2 s) the touched piece crumbles (bonds disabled); a slice falling faster than 0.55 m/s
crumbles too. (The same model as oil-pan-and-cut-tofu, without its cutting and oil.)

Declared disturbance: a padded block (0.12 × 0.08 × 0.07 m, 60 kg, gravity disabled) parked below the house. After the
robot (hand, fingers or tool) first touches the salad and a hidden delay, at the first trace row (30 Hz) at which the
TCP is out of the bowl (above the rim + 10 mm or more than r_in + 30 mm from its axis) and nothing of the robot touches the
bowl, the block appears 30 mm clear of the bowl's wall on its +x side (the board lies on the −x side) and is driven by velocity
toward −x ± 20° (hidden) (5 cm/s, re-set every row,
angular velocity zero) until it has advanced 30 mm + the hidden distance, then withdraws and is parked. It acts only
through contact; it stops (event `bump_blocked`) as soon as the bowl touches the robot or its tool. Events
`tool_first_touches_salad`, `bump_start`, `bump_blocked`, `bump_end` (with the push in mm); each trace row carries the
phase.

## 2. Goal sentence
"Stir the salad in the deep bowl until the tomato and the cucumber are well mixed, without spilling any; then lay the block
of silken tofu from the cutting board on top of the salad, in one piece and without crushing it; finally cover the bowl
with its lid. The kitchen is busy: someone may bump the bowl while you work."

## 3. Design intent
Reach and stroke design: the salad lies at the bottom of a bowl deeper than the stock fingers can reach while the hand
stays above the rim; mixing a two-colour pile needs strokes that cut through it (circles only rotate the pile; the outer
ring of the floor must be swept too) without jamming pieces against the wall (that drags the bowl). A change back to the
stock fingers for the lid, and a disturbance the agent cannot plan for: the tofu and the lid must be placed by the sensed
bowl pose. The tofu stage couples two constraints: the tongs must reach ~170 mm below the hand (the hand cannot enter the
bowl) yet hold a wet, weak block whose grip window is only found by a slip test; long fingers are grip-derated (70 N ×
60 mm / tcp_z), so the pads must be large and the squeeze small.

## 4. Why the stock gripper fails (measured in the original setup)
The hand (~200 mm along the jaw axis) does not fit in the 190 mm opening at any yaw; the stock fingertips reach 46 mm
below the hand's lower face, so they stop ~150 mm above the floor and never touch the salad (M stays 0.01).
The stock pads crush the tofu before a grip lifts it, and a release from above the rim would drop it more than 15 mm.
`controls/stock_only.py`. A shorter paddle (`controls/wrong_tool.py`, 150 mm reach) brings the hand onto the rim before
the blade reaches the pile.

## 5. Tool structure
Open set. T00 → `long_paddle` (PA12 flange tool: 12 × 12 mm shaft, a 50 × 6 × 40 mm blade tapering to 34 mm, 248 mm
below the hand's lower face; TCP = the centre of the blade's lower edge) → `long_tongs` (TPU95A finger pair: 120 × 30 mm
pads at the stock gripping plane on 165 mm stems; TCP = the pad centre, 177 mm below the finger origin; grip ≤ 23.7 N per
jaw) → T00.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Mixed (final M ≥ 0.30 over all 48 pieces), tofu on the salad (every slice within 85 mm of the bowl's axis, underside ≥ 6 mm
above the inner floor, top ≥ 40 mm below the rim, tilt < 30°, either face up), tofu intact (never crushed, every bond intact), no spill (all pieces in the bowl at the end; none ever farther than the outer
wall + 10 mm from the axis), bowl in place (< 30 mm from its rest pose 1.5 s after the bump, or its last pose if the episode ends before that, tilt < 5° over the last 1 s),
covered (lid ≤ 4 mm off the axis, underside within 2 mm of the rim, tilt < 3°, touching the bowl), released (a touch counts from 0.5 N, on the pieces from 0.04 N, on a tofu slice from 0.16 N) and still
for the last ≥ 1 s (pieces < 2 cm/s, the tofu's slices, bowl and lid < 1 cm/s), physics integrity (bowl and lid dynamic with gravity; the
block dynamic with gravity disabled, declared).

## 8. Stages
Mixing under way (M ≥ 0.15) → mixed (M ≥ 0.30) → tofu on the salad → lid seated on the bowl → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(3100 + seed)`): the bowl's place (±30 mm, ±15 mm), the colour line's direction (any),
the bump (delay 8–30 s, distance 40–70 mm); the spawn grid (`default_rng(7 · seed + 3)`); `default_rng(3150 + seed)`: the
board's place (±15 mm, ±6 mm), the tofu's on it (±20 mm, ±15 mm, axis 90° ± 15°), the bump's direction (π ± 0.35 rad);
hidden: μ U(0.12, 0.26), crush strength 17000 − (μ − 0.12)/0.14 × 8700 ± U(300) Pa.

## 10. Assets and licences
The house `Beechwood_0_int` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The bowl, the lid, the salad pieces, the
board, the tofu, the block, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is
the robot of the platform.

## 11. Risks
Rigid pieces (no bruising); the mixing outcome of a stroke pattern varies with the seed (hence the closed loop). The
salad pieces are not parts: their centres are logged by the scene (every third trace row) and the per-row summaries
(fastest piece, pieces that left the bowl) are computed by the scene from the same poses.
