# Stir the salad

| Field | Value |
|---|---|
| Setting / robot | Kitchen (BEHAVIOR-1K `Beechwood_0_int`, room `kitchen_0`), the kitchen island; Franka Panda, one arm, fixed base on a pedestal, facing −y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the bowl, the lid, the salad and the block are the task's own |
| DIY | ×1 (`long_paddle`); 1 tool change |
| Hidden property | the bump of the declared disturbance: its delay after the tool first touches the salad (8–30 s), its side (±x, ±20°) and its distance (40–70 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen island (top measured at build time, z 0.870; nominal 0.880). The deep salad bowl (the task's own: a 48-gon base
disc and 48 convex wall staves, inner radius 95 mm, 200 mm deep inside, inner floor 22 mm above its base, 6 mm wall;
5 kg, μ 1.0 combine `min`; a free body) holds 24 red tomato cubes (17 mm, 2.5 mm chamfers, 4.5 g) and 24 green cucumber
chunks (22 × 22 × 10 mm, 1.5 mm chamfers, 4 g), one convex hull each, μ 0.35, max depenetration velocity 0.3 m/s
(declared solver setting); they spawn on a 24 mm grid on their colour's side of a line through the bowl's axis and settle.
The lid (the task's own: a disc 224 × 6 mm, a knob 32 × 35 mm, a 24-sector lip ring 8 mm deep tapering from 186 to
170 mm; 450 g, μ 0.5) lies on the island at (−0.32, −7.04). The arm stands on a 0.24 × 0.24 m pedestal at (−0.78, −6.50),
base z = 0.86, facing −y; the tool station is at (−0.07, −6.45). Inspired by SwapBot (Zhang et al., 2026: stirring
salad with a swapped-in tool); here the agent designs its own stirrer.

Declared disturbance: a padded block (0.12 × 0.08 × 0.07 m, 60 kg, gravity disabled) parked below the house. After the
robot (hand, fingers or tool) first touches the salad and a hidden delay, at the first trace row (30 Hz) at which the
TCP is out of the bowl (above the rim + 10 mm or more than r_in + 30 mm from its axis) and nothing of the robot touches the
bowl, the block appears 30 mm clear of the bowl's wall (hidden side) and is driven by velocity (5 cm/s, re-set every row,
angular velocity zero) until it has advanced 30 mm + the hidden distance, then withdraws and is parked. It acts only
through contact; it stops (event `bump_blocked`) as soon as the bowl touches the robot or its tool, and when the episode
ends (no bump starts in the 2 s hold after `finish`). Events
`tool_first_touches_salad`, `bump_start`, `bump_blocked`, `bump_end` (with the push in mm); each trace row carries the
phase.

## 2. Goal sentence
"Stir the salad in the deep bowl until the tomato and the cucumber are mixed, without spilling any. The kitchen is
busy: someone may bump the bowl while you work."

## 3. Design intent
Reach and stroke design: the salad lies at the bottom of a bowl deeper than the stock fingers can reach while the hand
stays above the rim; mixing a two-colour pile needs strokes that cut through it (circles only rotate the pile; the outer
ring of the floor must be swept too) without jamming pieces against the wall (that drags the bowl), and a disturbance
the agent cannot plan for: every stroke starts from the sensed bowl pose. The short version of `mix-and-cover-the-salad`
(no lid).

## 4. Why the stock gripper fails (measured in the original setup)
The hand (~200 mm along the jaw axis) does not fit in the 190 mm opening at any yaw; the stock fingertips reach 46 mm
below the hand's lower face, so they stop ~150 mm above the floor and never touch the salad (M stays 0.01).
`controls/stock_only.py`. A shorter paddle (`controls/wrong_tool.py`, 150 mm reach) brings the hand onto the rim before
the blade reaches the pile.

## 5. Tool structure
Open set. T00 → `long_paddle` (PA12 flange tool: 12 × 12 mm shaft, a 50 × 6 × 40 mm blade tapering to 34 mm, 248 mm
below the hand's lower face; TCP = the centre of the blade's lower edge).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Mixed (final M ≥ 0.30 over all 48 pieces, from their unrounded centres; two clean layers, one colour on the other, give
0.44, a random mix 0.5), no spill (all pieces in the bowl at the end; none ever farther than the outer
wall + 10 mm from the axis; a piece that went through the solid wall, never within 100 mm of the rim's height, does not count),
bowl in place (< 30 mm from its rest pose after the bump, or from where the push stopped if
the episode ends within 1.5 s of the bump's end; what moved it before the bump does not count; tilt < 5° over the last 1 s),
released (a touch counts from 0.5 N on the bowl and the lid, 0.03 N on the salad) and still for the last
≥ 1 s (pieces < 2 cm/s, bowl and lid < 1 cm/s), physics integrity (bowl and lid dynamic with gravity; the
block dynamic with gravity disabled, declared).

## 8. Stages
Mixing under way (M ≥ 0.15) → mixed (M ≥ 0.30) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2401 + seed)`): the bowl's place (±30 mm, ±15 mm), the colour line's direction (any),
the bump (delay 8–30 s, side ±x with ±20°, distance 40–70 mm); the spawn grid (`default_rng(7 · seed + 3)`).

## 10. Assets and licences
The house `Beechwood_0_int` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The bowl, the lid, the salad pieces, the
block, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is
the robot of the platform.

## 11. Risks
A single piece pinched between the tool's end and the bowl's wall gives way at about 20 N and can go through the wall (measured:
15 of 42 pinches), hence the exception in § 7. An exact contact (128 solver iterations instead of 32) stops this, but then the
strokes drag the bowl through the jammed pieces, up to 25 mm each: another, harder task. Rigid pieces (no bruising); the mixing outcome of a stroke pattern varies with the seed (hence the closed loop). The
salad pieces are not parts: their centres are logged by the scene (every third trace row) and the per-row summaries
(fastest piece, pieces that left the bowl) are computed by the scene from the same poses.
