# Serve the pizza under a warming dome

| Field | Value |
|---|---|
| Setting / robot | Home kitchen (BEHAVIOR-1K `Beechwood_0_int`, the kitchen only); Franka Panda, one arm, fixed base on a cart, facing −x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house and the pizza are BEHAVIOR-1K assets, the rest is the task's own |
| DIY | ×2 (pizza `tongs`, `knob_fork`); 2 tool changes |
| Hidden property | the dome's mass (a light 0.35 kg dome in about a quarter of the scenes, else a heavy cast one, 2.4–3.6 kg); the baking sheet's friction on the pizza (0.15 / 0.30 / 0.55 / 0.80) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of the BEHAVIOR-1K house `Beechwood_0_int` (OmniGibson loads only the room instance `kitchen_0`; island top
z = 0.87 m). The arm stands on a grey cart (base at (0.40, −7.42, 0.78), turned 180° to face −x) at the east end of the
island. On the island: a rimmed baking sheet (380 × 420 mm, 2 mm floor and walls, 16 mm rim flared 4 mm outward, 0.6 kg,
one rigid body of convex pieces) holding the BEHAVIOR-1K pepperoni pizza `pizza/vyfhkm` (scale 0.56–0.64: 264–302 mm
across, 0.75 kg, rigid; its collider is a faceted disc), and north of it a round wooden pizza board (Ø 380 × 25 mm,
1.6 kg, μ 0.5). On a fixed side table south of the robot (360 × 360 mm top at z = 0.75): a steel warming dome (24 wall
panels, outer Ø 340 mm, 3 mm wall, 75 mm tall inside, a 3 mm top plate, μ 0.5) with a polished knob (Ø 24 × 40 mm,
μ 0.1 with friction combine "min", so 0.1 against anything) that has a ring groove 4 mm tall and 2.5 mm deep, 20 mm
above the top plate. The tool station (assumed tool-change and print service) is a cabinet north of the cart with a
400 × 220 mm opening. No declared mechanism.

## 2. Goal sentence
"Move the pizza from the baking sheet onto the pizza board, then cover it with the warming dome."

## 3. Design intent
Two tool problems in one serving task, in a real house. The pizza: a wide, thin, rigid disc lying inside a low rim, with
no handle and no gap under it; a person uses tongs or a peel. The dome: a heavy cover whose only handle is a small,
slippery knob; whether a pinch holds depends on the dome's weight, which is not reported: it is found by a test lift
(or avoided by a tool that hooks the knob's groove, form closure). The sheet's grip on the pizza is hidden too, so a
tool that drags or scoops the pizza meets a friction it must find.

## 4. Why the stock gripper fails (measured)
The stock fingers open to 80 mm; the pizza is 264–302 mm across and 18 mm thick, inside a 16 mm rim, so it cannot be
grasped across, and a pinch at its edge closes on nothing (the crust is a rigid convex disc). `controls/stock_only.py`
pinches the rim at four places with a test lift each: the pizza never rises (the public scene: see the gate record), so
it never leaves the sheet. A stock pinch on the knob holds at most 2 × 70 N × 0.1 = 14 N, less than a heavy dome's
weight (23.5–35.3 N): `controls/wrong_tool.py` (the reference with that pinch in place of the knob fork) leaves the
heavy dome of the public scene (3.07 kg) on the side table.

## 5. Tool structure
Open set. T00 → `tongs` (TPU95A finger pair: two outriggers, each with a pad carrier and two contact bumps; the bumps
stand 240 mm apart closed and 320 mm open, 1–12 mm above the sheet's floor at the grip height) → `knob_fork` (PA12
finger pair: a 2 × 12 mm plate at each fingertip that enters the knob's groove). No change-back. Recovery: a failed
rim grip is set down, slid to the middle of the sheet and tried again at another jaw angle (up to 8 tries); a dome that
does not rise level on the fork is set down and gripped again at another jaw angle (up to 4 grips).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
A touch counts from 0.5 N. Pizza on the board (it touches only the board; centre within 40 mm of the board's centre;
underside −3…+12 mm from the board's top; tilt < 10°). Covered (the dome touches only the board; rim −2…+4 mm from the
board's top; tilt < 5°; dome–pizza horizontal distance + the pizza's radius ≤ 170 mm; the dome's inner radius is 167
mm). Released and still for the last ≥ 1 s (both of the above, no robot or tool contact with the pizza or the dome,
both slower than 1 cm/s by pose differences). Clean (the pizza touches nothing but the sheet, the board, the dome, the
robot and its tools during the whole episode). Sheet stays (never lifted > 5 mm or tipped > 5°). Board stays (never
moved > 30 mm or tipped > 5°). Dome never dropped (never touches the floor). Physics integrity (parts dynamic with
gravity, no undeclared joint).

## 8. Stages
Pizza lifted (its underside ≥ 10 mm above where it started, clear of the sheet) → pizza on the board → dome lifted (its
rim ≥ 10 mm above the side table) → dome over the pizza (covering it, rim within the band above the board's top) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(1100 + seed)`): the sheet's centre (±20 mm in x, ±15 mm in y), the pizza's scale
(0.56–0.64) and place in the sheet (±20 mm, within the room the rim leaves) and its rotation (any); the board (±10 mm,
±6 mm); the dome's rotation (0–15°). Hidden: the dome's mass (0.35 kg with probability 0.25, else U(2.4, 3.6) kg) and
the sheet's friction (one of 0.15 / 0.30 / 0.55 / 0.80, combine "average").

## 10. Assets and licences
The house `Beechwood_0_int` and the pizza `pizza/vyfhkm` are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence:
downloaded by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The sheet, the
board, the dome, the side table, the cart and the tool station are authored by the scene (this repository, CC-BY-4.0).
The Franka Panda is the robot of the platform.

## 11. Risks
The BEHAVIOR pizza's collider is a faceted disc: the rim grip meets a corner or a facet, so the reference tries
several jaw angles. OmniGibson keeps the poses of moving bodies in Fabric, not USD: the platform reads them from the
physics tensors (`og_backend.world_matrix`). An episode builds the house in about 2 minutes and steps at about half
real time on Ada-2 under load.
