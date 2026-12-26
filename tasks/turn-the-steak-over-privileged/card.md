# Turn the steak over

| Field | Value |
|---|---|
| Setting / robot | Restaurant kitchen (BEHAVIOR-1K `restaurant_brunch`, room `kitchen_0`), the cooking island; Franka Panda, one arm, fixed base on a pedestal, facing +y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the skillet and the steak are the task's own |
| DIY | ×1 (`flip_tongs`); 1 tool change |
| Hidden property | none beyond the scene (the skillet's and the steak's places) |
| Author | Yunbei Zhang |

## 1. Scenario
A skillet (the task's own: a 64-gon floor prism 280 mm across, 48 convex wall sectors flaring to 324 mm at 40 mm, a handle
toward +x; 1.8 kg, μ 0.35, combine `min`; a free body) on a burner of the cooking island (base z 0.8745). A thick round
steak (the task's own: one convex hull, 110 mm across, 25 mm thick, 4 mm chamfers; 260 g, μ 0.6), its seared face (its
local bottom face, brown) down. The arm stands on a 0.24 × 0.24 m pedestal at (−3.60, −13.04), base z = 0.86, facing +y;
the tool station is at (−2.90, −13.20). No declared mechanism: the turn is plain rigid-body physics. Inspired by SwapBot
(Zhang et al., 2026: turning food in a pan with a swapped-in tool); here the agent designs its own tool.

## 2. Goal sentence
"Turn the steak in the skillet over, so that its seared (brown) side faces up, and leave it lying flat in the skillet."

## 3. Design intent
A rotation the API cannot give directly (no roll): grip the steak's sides with the tool tilted one way, turn the tilt to
the other side about the jaw axis so the steak passes vertical, set its edge down and let gravity topple it. The tool must
span 110 mm and its pads must reach low in a walled skillet without their corners hitting the floor when tilted.

## 4. Why the stock gripper fails (measured in the original setup)
The 80 mm stock opening cannot straddle the 110 mm steak: the pinch lands on its top; pushed into the wall it only leans
25° against it. `controls/stock_only.py`. Narrower tongs (`controls/wrong_tool.py`: a 96 mm span) also land on its top.

## 5. Tool structure
Open set. T00 → `flip_tongs` (TPU95A finger pair: the gripping faces 22 mm outside the stock planes, a 12 mm stem to a
40 × 32 mm pad on the +x side of the TCP, ending at its height; TCP 190 mm below the finger origin: the grip is derated to
22 N per jaw).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Turned over (the raw face's normal > 155° from up), flat in the skillet (centre ≤ floor radius − 30 mm from the axis,
lowest point ≤ 6 mm above the floor), stayed in the skillet (touched only the skillet, the robot and its tools), skillet in
place (always < 30 mm from its first place, never > 5°), released and still for the last ≥ 1 s, physics integrity. A touch
counts from 0.5 N: the simulator also lists near pairs with 0 N, such as the steak and the stove through the 4 mm floor.

## 8. Stages
Steak lifted (its centre 30 mm above the floor) → past vertical → turned over and flat in the skillet → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2200 + 5 · seed)`): the skillet's place (±20 mm, ±15 mm), the steak's place in it (±25 mm).

## 10. Assets and licences
The house `restaurant_brunch` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The skillet, the steak, the pedestal and the
tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the robot of the platform.

## 11. Risks
The topple is sensitive to where the edge lands (the original's replays landed 11 mm apart); the steak is rigid.
