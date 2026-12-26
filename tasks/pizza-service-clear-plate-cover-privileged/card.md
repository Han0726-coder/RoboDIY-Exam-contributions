# Pizza service: clear the board, plate the pizza, cover it

| Field | Value |
|---|---|
| Setting / robot | Home kitchen (BEHAVIOR-1K `Beechwood_0_int`, the kitchen only); Franka Panda, one arm, fixed base on a cart, facing −x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house and the pizza are BEHAVIOR-1K assets, the rest is the task's own |
| DIY | ×2 (`knob_fork`, pizza `tongs`); 3 tool changes (the fork is used twice) |
| Hidden property | the dome's mass (a light 0.35 kg dome in about a quarter of the scenes, else a heavy cast one, 2.1–2.6 kg); the baking sheet's friction on the pizza (0.15 / 0.30 / 0.55 / 0.80) |
| Author | Yunbei Zhang |

## 1. Scenario
The kitchen of `serve-pizza-under-warming-dome` (BEHAVIOR-1K `Beechwood_0_int`, only `kitchen_0`; island top z = 0.87 m;
the arm on a cart at (0.40, −7.42, 0.78) facing −x), with the same parts: a rimmed baking sheet (380 × 420 mm, 16 mm
rim) holding the BEHAVIOR-1K pepperoni pizza `pizza/vyfhkm` (264–302 mm, 0.75 kg), a round wooden pizza board (Ø 380 ×
25 mm, 1.6 kg) north of it, and the steel warming dome (outer Ø 340 mm, 75 mm tall, polished Ø 24 × 40 mm knob with a
4 × 2.5 mm ring groove 20 mm above the top plate, μ 0.1 combine "min"). Here the dome starts on the board, centred,
turned 0–30°; the fixed side table south of the cart (360 × 360 mm top at z = 0.75) is empty. The tool station is a
cabinet north of the cart with a 400 × 220 mm opening. No declared mechanism.

## 2. Goal sentence
"The warming dome is standing on the pizza board. Clear the board, move the pizza from the baking sheet onto the board,
then cover the pizza with the warming dome."

## 3. Design intent
The pizza-and-dome service as a three-stage chain with an occupied target: the board must be cleared first, so the
dome's hidden weight is met at the very start (a test lift on the knob), and the same tool is used twice with another
tool between. The heavy domes here (2.1–2.6 kg) stay above what a stock pinch on the polished knob holds (14 N), and
below the weight at which a heavy dome tilts out of a knob-fork grip taken on the board.

## 4. Why the stock gripper fails (measured)
As in `serve-pizza-under-warming-dome`: the 80 mm stock fingers cannot grasp a 264–302 mm pizza lying inside the
sheet's 16 mm rim (`controls/stock_only.py`: four rim pinches with a test lift each; the pizza never rises), and a stock
pinch on the knob holds at most 2 × 70 N × 0.1 = 14 N: `controls/wrong_tool.py` (the reference with that pinch in place
of the knob fork) leaves the heavy dome of the public scene (2.23 kg) on the board, so the board is never cleared.

## 5. Tool structure
Open set. T00 → `knob_fork` (PA12 finger pair: a 2 × 12 mm plate at each fingertip that enters the knob's groove) →
`tongs` (TPU95A finger pair: two outriggers with two contact bumps each, 240–320 mm apart) → `knob_fork` again (no new
print). Recovery: the fork grip is retried on the next facet of the 24-sided knob when the test lift does not raise the
dome level; a failed rim grip of the pizza is set down, slid to the middle of the sheet and retried at another angle.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
A touch counts from 0.5 N; the island does not count while the pizza lies within the sheet's outline (its floor is 2 mm thin).
Pizza on the board (touching the board only; centre within 40 mm of the board's centre; underside −3…+12 mm from the
board's top; tilt < 10°). Covered (the dome touches only the board; rim −2…+4 mm from the board's top; tilt < 5°;
dome–pizza horizontal distance + the pizza's radius ≤ 167 mm). Released and still for the last ≥ 1 s. Clean (the pizza
touches nothing but the sheet, the board, the dome, the robot and its tools). Sheet stays (< 5 mm, < 5°). Board stays
(< 30 mm, < 5°). Dome kept (it touches nothing but the board, the side table, the pizza, the robot and its tools).
Board cleared (before the pizza first touches the board: the dome carried ≥ 0.5 s touching only the robot or its tools,
and off the board at that moment). Dome parked (before that: the dome still on the side table, touching only it, for
≥ 1 s). Physics integrity.

## 8. Stages
Dome off the board (carried, its rim ≥ 10 mm above the board's top) → dome parked (on the side table, touching only it,
still) → pizza on the board → dome over the pizza → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(3300 + seed)`): the sheet's centre (±20 mm in x, ±15 mm in y), the pizza's scale
(0.56–0.64), place in the sheet and rotation; the board (±10 mm, ±6 mm) with the dome on it; the dome's rotation
(0–30°). Hidden: the dome's mass (0.35 kg with probability 0.25, else U(2.1, 2.6) kg) and the sheet's friction (one of
0.15 / 0.30 / 0.55 / 0.80).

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
