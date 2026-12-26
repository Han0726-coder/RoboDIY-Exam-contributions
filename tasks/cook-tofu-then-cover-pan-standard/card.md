# Tofu dinner

| Field | Value |
|---|---|
| Setting / robot | Restaurant kitchen (BEHAVIOR-1K `restaurant_asian`, room `kitchen_0`), the aisle between the gas range and the prep table; Franka Panda, one arm, fixed base on a pedestal, facing +x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is a BEHAVIOR-1K asset, the pan, the board, the tofu, the lid and the bump block are the task's own |
| DIY | ×3 (`oil_pad`, `soft_tongs`, `thin_knife`); 4 tool changes, with a change back to the stock fingers |
| Hidden property | the tofu's wetness (friction 0.12–0.26) and crush strength (about 8.3–17.0 kPa, lower for a wetter block): the grip is found by contact; the bump (delay 2–8 s after the tofu rests in the pan, −x ± 25°, 30–50 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The task's own frying pan (a 64-gon floor prism 220 mm across, 48 convex wall sectors flaring to 270 mm at 45 mm, a
handle toward −x; 1.4 kg, μ 0.35 combine `min`; a free body) on the front-middle burner's grate (its base at z 0.9041).
The task's own cutting board (320 × 220 × 18 mm, 1.2 kg, μ 0.6) on the prep table (top z 0.8715), and the pan's lid
(the task's own: a disc 290 × 5 mm, a knob 32 × 35 mm, a 24-sector lip ring 10 mm deep tapering from 256 to 240 mm;
0.70 kg, μ 0.5) on the table at (3.905, 15.975). The tofu block (120 × 55 ×
30 mm, 200 g) = 12 rigid slices of 10 mm (one convex box each, origin at its centre, the block's friction, combine `min`,
max depenetration 0.3 m/s) bonded by 11 declared fixed joints (`/World/Cell/TofuBonds`). The arm stands on a 0.24 × 0.24 m
pedestal at (3.61, 16.66), base z = 0.86, facing +x; the tool station is 0.71 m ahead of it at (4.32, 16.64) (box top at
1.08). Inspired by SwapBot (Zhang et al., 2026: pan-fried tofu with a brush, tongs and a knife handed to the robot);
here the agent designs and prints its own tools.

Declared disturbance (the cook): a padded block (0.12 × 0.08 × 0.07 m, 60 kg, gravity disabled, μ 0.6) is a part parked
below the house. 2–8 s (hidden) after the whole tofu first rests in the pan (every slice within 80 mm of the axis, its
underside −2…+4 mm from the floor) with nothing of the robot touching the pan or the tofu, at the first trace row at which
the TCP is more than 0.30 m to the side of the pan or 0.25 m above its rim and nothing of the robot touches the pan, the
block appears 30 mm clear of the rim on the pan's +x side (its underside 8 mm above the pan's base) and is driven by
velocity (5 cm/s toward −x ± 25°, re-set every row, angular velocity zero) until it has advanced 30 mm + the hidden
30–50 mm, then withdraws and is parked; it stops (`bump_blocked`) if the pan or the block meets the robot or its tool.
Events `tofu_rests_in_pan`, `bump_start`, `bump_blocked`, `bump_end`; each row carries the phase.

Declared models (state in every trace row under `tofu`; events `tofu_crushed`, `tofu_cut`):
- Oil: the station oils printed TPU95A surfaces. Contact points of such a tool with the pan, within
  3 mm of the cooking floor and 103 mm of the axis (pan frame) mark the hull of the points (+3 mm) oiled on a 4 mm grid
  (1947 cells within 100 mm); 12 mm sheen tiles (234, children of the pan, just above the floor) become visible where all of
  their cells are oiled.
- Crush: per trace row (30 Hz), from the last physics step's contacts of the robot/tools with the slices: the contacts of
  one tool body on one side of the block (dominant normal axis, the side of the block's centre) are summed over the
  slices; pressure = normal force / the faces of the slices touched on that side (a long side 10 × 30 mm per slice, the
  top 10 × 55 mm per slice, an end 55 × 30 mm). Above the crush strength for 6 rows (0.2 s) → the touched piece crumbles (its bonds are disabled, crumbled look). A slice
  falling faster than 0.55 m/s (row to row) crumbles too.
- Cut: contacts of a printed tool (not T00) on the top of a slice are an edge if all its points on that slice
  and its two neighbours together span ≤ 3 mm, measured square to an edge up to 2° from square across the block;
  per boundary (the slice side the points are on), ≥ 1 N summed and ≥ 40 mm across the block → that bond is disabled and
  the tool's contacts with the two slices beside the cut are left out of the crush model until its TCP is 10 mm above the
  block's top.

## 2. Goal sentence
"Oil the frying pan on the stove, put the block of silken tofu from the cutting board into the pan without crushing it,
cut it in the pan into three equal pieces, and finally cover the pan with its lid (it lies on the prep table next to the
board). The kitchen is busy: a cook may bump the pan."

## 3. Design intent
Long-horizon, multi-tool kitchen work with force-aware handling of a fragile, slippery object: a brush that actually
wipes the pan floor, tongs whose pads are large enough that the grip needed to lift a wet block stays below its crush
pressure, and a knife whose edge is thin enough to cut. The block's wetness and strength are unknown, so the grip must be
found through contact (slip test) instead of being planned. A fourth stage (the lid) needs a change back to the stock
fingers, and the bump moves the pan after the tofu is in it, so the knife and the lid must use the pan's current pose.

## 4. Why the stock gripper fails (measured in the original setup)
Oil: the stock fingers carry none. Tofu: the stock pads touch only two or three of the block's twelve slices: the
squeeze that holds a wet block comes close to its crush strength or goes above it. Cutting: no edge. `controls/stock_only.py`.
Small tongs (`controls/wrong_tool.py`: 16 × 30 mm pads on two or three slices) crush or drop the block; pads 36 mm wide can
still do it (76 % of the crush strength on the public seed, the reference's 39 %).

## 5. Tool structure
Open set. T00 → `oil_pad` (TPU95A flange tool: a Ø 70 × 8 mm pad 30 mm in front of a 146 mm stem; TCP = the pad's face centre) →
`soft_tongs` (TPU95A finger pair: 120 × 30 mm pads at the stock gripping plane; TCP = the pad centre, 132 mm below the
finger origin; grip ≤ 31.8 N per jaw) → `thin_knife` (PA12 flange tool: a 1.4 × 80 × 45 mm blade; TCP = the edge centre) → T00 (the lid by its knob).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Oiled (≥ 90 %), tofu in the pan (every slice within 80 mm of the axis, underside −2…+4 mm from the floor, tilt < 10°), not
crushed, three pieces (bonds after slices 3 and 7, counted from 0, cut, the others intact; each cut while every slice's centre is within 110 mm of the pan's axis and below its rim), lid on (≤ 10 mm off the axis, underside −2…+5 mm from the rim (it rests on the handle's root, 3–5 mm above the rim), < 3°, touching the pan), pan in place (< 25 mm from its
rest pose after the bump, < 5 mm in z, never ≥ 5°), nothing dropped (no slice and not the lid below z 0.80), released (no touch of 0.5 N or more) and
still for the last ≥ 1 s (slices and lid < 1 cm/s), physics integrity (the bump block: gravity disabled, declared).

## 8. Stages
Pan oiled → tofu lifted (every slice 20 mm above its start) → tofu in the pan → cut in three in the pan → pan covered →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2700 + seed)`): the pan's place (±15 mm, ±10 mm), the board's (±30 mm, ±12 mm), the tofu's
on the board (±30 mm, ±20 mm; it lies along y, turned 90° ± 15°), the lid's (±12 mm, ±8 mm). Hidden: friction μ U(0.12, 0.26); crush strength
17000 − (μ − 0.12)/0.14 × 8700 ± U(300) Pa; the bump's delay U(2, 8) s, angle π ± U(0.44) rad, distance U(30, 50) mm.

## 10. Assets and licences
The house `restaurant_asian` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The pan, the board, the tofu, the lid, the bump block, the oil sheen,
the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the robot of
the platform.

## 11. Risks
The slices are rigid (the crush model stands in for soft tofu); the grip window depends on PhysX's friction with the
TPU pads; the cut releases bonds at runtime (USD joint enable), which the original setup also relied on.
