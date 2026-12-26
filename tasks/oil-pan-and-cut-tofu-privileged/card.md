# Pan-fried tofu

| Field | Value |
|---|---|
| Setting / robot | Restaurant kitchen (BEHAVIOR-1K `restaurant_asian`, room `kitchen_0`), the aisle between the gas range and the prep table; Franka Panda, one arm, fixed base on a pedestal, facing +x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the pan, the board and the tofu are the task's own |
| DIY | ×3 (`oil_pad`, `soft_tongs`, `thin_knife`); 3 tool changes |
| Hidden property | the tofu's wetness (friction 0.11–0.24) and crush strength (about 7.0–15.0 kPa, higher for a more slippery block): the grip is found by contact |
| Author | Yunbei Zhang |

## 1. Scenario
The task's own frying pan (a 64-gon floor prism 220 mm across, 48 convex wall sectors flaring to 270 mm at 45 mm, a
handle toward −x; 1.4 kg, μ 0.35 combine `min`; a free body) on the front-middle burner's grate (its base at z 0.9041).
The task's own cutting board (320 × 220 × 18 mm, 1.2 kg, μ 0.6) on the prep table (top z 0.8715). The tofu block (120 × 55 ×
30 mm, 200 g) = 12 rigid slices of 10 mm (one convex box each, origin at its centre, the block's friction, combine `min`,
max depenetration 0.3 m/s) bonded by 11 declared fixed joints (`/World/Cell/TofuBonds`). The arm stands on a 0.24 × 0.24 m
pedestal at (3.61, 16.66), base z = 0.86, facing +x; the tool station is 0.71 m ahead of it at (4.32, 16.64) (box top at
1.08). Inspired by SwapBot (Zhang et al., 2026: pan-fried tofu with a brush, tongs and a knife handed to the robot);
here the agent designs and prints its own tools.

Declared models (state in every trace row under `tofu`; events `tofu_crushed`, `tofu_cut`):
- Oil: the station oils printed TPU95A surfaces. Contact points of such a tool with the pan (touching is enough), within
  3 mm of the cooking floor and 103 mm of the axis (pan frame) mark the hull of the points of each collision piece of the
  tool (+3 mm) oiled on a 4 mm grid
  (1947 cells within 100 mm); 12 mm sheen tiles (234, children of the pan) become visible where ≥ half of their cells are
  oiled.
- Crush: per trace row (30 Hz), from the last physics step's contacts of the robot/tools with the slices: the contacts of
  one tool body on one side of the block (dominant normal axis, the side of the block's centre) are summed over the
  tool's collision pieces and the slices; pressure = normal force / the area of that side's faces of the touched slices
  (10 × 30 mm per slice on a long side, 10 × 55 mm on the top, 55 × 30 mm on an end); every slice under the pad counts,
  also one that carries no force at that moment.
  Above the crush strength for 6 rows (0.2 s) → the touched piece crumbles (its bonds are disabled, crumbled look). A slice
  falling faster than 0.55 m/s (row to row) crumbles too.
- Cut: contacts of a printed tool (not T00; all its collision pieces together) on the top of a slice whose points span
  ≤ 3 mm along the block are an edge;
  per boundary (the slice side the points are on), ≥ 1 N summed and ≥ 40 mm across the block in any one physics step (240 Hz)
  → that bond is disabled and
  the tool's contacts with the two slices beside the cut are left out of the crush model until its TCP is 10 mm above the
  block's top.

## 2. Goal sentence
"Oil the frying pan on the stove, put the block of silken tofu from the cutting board into the pan without crushing it,
and cut it in the pan into three equal pieces."

## 3. Design intent
Long-horizon, multi-tool kitchen work with force-aware handling of a fragile, slippery object: a brush that actually
wipes the pan floor, tongs whose pads are large enough that the grip needed to lift a wet block stays below its crush
pressure, and a knife whose edge is thin enough to cut. The block's wetness and strength are unknown, so the grip is best
found through contact (slip test).

## 4. Why the stock gripper fails (measured in the original setup)
Oil: the stock fingers carry none. Tofu: the stock pads (18 mm wide at the tips) touch only two or three slices of the block's side: the squeeze that
lifts the block is close to its crush strength (by force balance 85 to 99 % of it on two slices, 57 to 66 % on three). Cutting: no edge. `controls/stock_only.py`.
A blunt knife (`controls/wrong_tool.py`: 8 mm thick) does not cut the block, it crushes it. Tongs with smaller pads than the
reference's (36 × 30 mm were tried) can do the job too.

## 5. Tool structure
Open set. T00 → `oil_pad` (TPU95A flange tool: a Ø 70 × 8 mm pad on a 146 mm stem; TCP = the pad's face centre) →
`soft_tongs` (TPU95A finger pair: 120 × 30 mm pads at the stock gripping plane; TCP = the pad centre, 132 mm below the
finger origin; grip ≤ 31.8 N per jaw) → `thin_knife` (PA12 flange tool: a 1.4 × 80 × 45 mm blade; TCP = the edge centre).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Oiled (≥ 80 %), tofu in the pan (every slice's centre within 100 mm of the axis, underside −2…+4 mm from the floor, tilt < 10°), not
crushed, three pieces (bonds after `tofu_3` and `tofu_7` cut, the others intact, both cuts made with every slice within the pan's rim), pan in place (at the end < 25 mm and < 5 mm
in z from its start, never ≥ 5°), released (a touch counts from 0.5 N) and still for the last ≥ 1 s (slices < 1 cm/s), physics integrity.

## 8. Stages
Pan oiled → tofu lifted (every slice 20 mm above its start) → tofu in the pan → cut in three in the pan → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2197 + seed)`): the pan's place (±15 mm, ±10 mm), the board's (±30 mm, ±12 mm), the tofu's
on the board (±30 mm, ±20 mm; it lies along y, turned 90° ± 15°). Hidden: friction μ U(0.11, 0.24); crush strength 15000 − (μ − 0.11)/0.13 × 8000
± U(300) Pa.

## 10. Assets and licences
The house `restaurant_asian` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The pan, the board, the tofu, the oil sheen,
the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the robot of
the platform.

## 11. Risks
The slices are rigid (the crush model stands in for soft tofu); the grip window depends on PhysX's friction with the
TPU pads; the cut releases bonds at runtime (USD joint enable), which the original setup also relied on.
