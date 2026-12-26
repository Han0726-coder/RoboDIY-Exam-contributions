# Breakfast tray: toast, tea, egg and juice

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a kitchen counter; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×6 (suction cup `suction_cup`, hook `tea_hook`, tongs `toast_tongs`, narrow tongs `gap_tongs`, cap claw `crown_claw`, tweezers `long_tweezers`); 7 tool changes, one of them back to the cup; `max_prints = 6` |
| Hidden property | how hard the steam holds the teapot's lid (2.5–4.5 N), the wet leaves the infuser (1.5–3.5 N), the guard wires the slice (0.8–2.0 N), the crimp the cap (40–60 N); the squeeze that cracks the egg (19–28 N) |
| Author | Yunbei Zhang |

## 1. Scenario
One kitchen counter (top z = 0.80; the robot on a 12 mm riser), six stations spread over the arm's reach (0.36–0.72 m
from its base). All positions are nominal; section 9 gives the ranges.
- **Tray** (static, 300 × 440 mm, floor 12 mm up, rim 24 mm) at (0.48, −0.19): a plate (floor 190 mm across, rim 218 mm), an
  egg cup (a seat Ø18 in a socket Ø52 outside that stays 1 mm outside an egg's lower part), the cup place (a cork disc,
  visual, flush).
- **Teapot** (static) at (0.48, 0.40): a body 150 mm across and 130 mm tall, a shoulder narrowing to a neck 70 mm across
  inside, its rim at z = 0.975. On it the **lid** (rigid, 110 g, 92 mm across, flat underside, a rim 2.5 mm thick rising at
  20° to a flat patch 44 mm across). In it, within 6 mm of the axis in x and in y, the **infuser** (rigid, 50 g: a basket Ø44 × 35 mm, on a
  2 mm stem an upright loop of 2 mm wire, 14 mm across inside, its top 115 mm below the rim). A cork rest (Ø110 × 10 mm) at
  (0.275, 0.235), a drip bowl (floor Ø104) at (0.63, 0.245).
- **Toaster** (static, 280 × 170 × 190 mm) at (0.03, 0.60): slots 130 × 26 mm along x, 150 mm deep. In the slot nearer the
  robot the **slice** (rigid, 110 × 12 × 100 mm, 25 g, μ 0.6), its top 50 mm below the toaster's top.
- **Egg box** (static, 118 × 170 × 35 mm) at (0.47, 0.165): six cups at a 52 mm pitch, posts 40 mm tall between them; five
  static eggs and the **brown egg** (rigid, 50 g, 43.6 mm across flats, 57 mm tall, μ 0.15 combined as the minimum).
- **Bottle** (static, in a holder) at (0.715, −0.10): its mouth 230 mm up; the **cap** (rigid, 12 g, μ 0.15): a disc 32 mm
  across, a skirt, a flare 32.6 mm across 6.5 mm below its top; 6 mm under the flare a glass collar 40 mm across. Under the
  cap the mouth has a bead 27 mm across (the neck is 25 mm): lips closed on the neck lift the cap but stop under the bead.
  A bin (110 × 110 mm, walls 60 mm) at (0.69, 0.105).
- **Carafe** (one free rigid body, 2 kg with the water) at (0.24, 0.43): a body Ø110 × 150 mm, a neck 40 mm across inside
  from 200 mm up, its mouth 250 mm up. In it the **spoon** (rigid, 140 mm, 25 g, μ 0.3), leaning toward a random azimuth.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`), all world → part, none changed at run time:
`LidSteam`, `Leaves`, `GuardWires`: fixed joints that break at the hidden force (the force alone decides; the pull that
frees a part is this force plus its weight); `Crimp`: a D6
joint (rotations locked, transZ limited to [−10, 0] mm so that only a pull up loads it, x and y free) that breaks at the
hidden pull. After a joint has let go the part is free; the lid put back lies loose on the rim.

## 2. Goal sentence
"Make the breakfast tray ready: take the infuser out of the teapot and put the lid back on, put the toast on the plate, the
brown egg in the egg cup and the teaspoon on the tray, and open the juice bottle, its cap in the bin."

## 3. Design intent
A long chore made of small ones, each of which asks for its own tool for a reason one can see: no edge to grip, a deep
opening, a narrow deep gap, a fragile part in a tight array, a lip in a slot, a narrow neck. The agent has to plan six
prints and their order in one episode without resets, keep what is done untouched (an open teapot, a full carafe, a tray
that fills up), and use one tool twice: the lid closes the teapot over the infuser and has to go back on.

## 4. Why the stock gripper fails
Measured by `controls/stock_only.py` (public scene; every number is how far the fingertips stay from where they would hold):
- the lid is 92 mm across, the fingers open 80 mm; across its middle or across a chord they stop on it and close on nothing
  (pressed hard, it slid 7 mm on the rim). Under it the infuser cannot be reached; without it the fingers would end 70 mm above the loop;
- the gaps beside the slice are 7 mm, a fingertip is 15 mm thick: the fingers stop on the toaster's top, 50 mm above it;
- the gaps between the eggs are 8 mm: the fingers stop about 30 mm above the brown egg's middle and close on nothing;
- pinched at 70 N per jaw the glossy cap holds about 20 N against the 40–60 N the crimp takes: the fingers slide off;
- the closed fingers stop about 12 mm down the carafe's neck, more than 100 mm above the spoon.

`controls/wrong_tool.py`: a suction cup 60 mm across is wider than the lid's flat patch and does not seal; the lid stays on.

No tool of the reference does another one's step (each pair below was tried in development on the public scene):
- `gap_tongs` in the toaster: 42 mm of thin blade under a stem wider than the slot end 8 mm above the slice;
- `toast_tongs` at the egg: their 40 mm wide blades stop on the posts; in the teapot they end 13 mm above the loop;
- `long_tweezers` in the toaster and at the egg: their blades (9.7 mm with the bump) are thicker than the gaps (7 and 8 mm);
  at the infuser: their bumps stay 6 mm apart with the jaws shut, the loop's wire is 2 mm thick; at the cap: their tips run
  onto the glass collar before the bumps are under the flare;
- by their sizes: the claw's legs are 35 mm apart (the lid is 92 mm, an egg 43.6 mm across) and it ends 102 mm below the hand;
  the cup seals only on the lid; the hook has one lip on one side.

## 5. Tool structure
Open set: stock fingers T00 plus at most 6 printed designs per episode (`max_prints = 6`, 60 s each). Reference: T00 →
`suction_cup` (TPU95A flange tool, lip 36 mm across, 100 mm below the hand, 60 N) → `tea_hook` (PA12 flange tool: a rod 6 × 6
mm, a bar 4 × 3.5 mm out to x 14 at z 166, its tip turned up 5 mm) → `suction_cup` → `toast_tongs` (PA12 finger pair, blades 40
× 2.5 mm, 90 mm long) → `gap_tongs` (PA12 finger pair, blades 16 × 2 mm, 42 mm long) → `crown_claw` (PA12 flange tool: a
bridge over the cap, two legs, two tines 2.5 mm thick reaching in to 13.8 mm from the axis) → `long_tweezers` (PA12 finger
pair, blades 6 × 8.5 mm to z 204, a 3 mm bump on each at z 196). Seven tool changes, six prints.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `infuser_in_the_drip_bowl` | at the end out of the teapot, its middle ≤ 35 mm from the bowl's centre, its lowest point ≤ 5 mm above the floor, tilt ≤ 15° |
| `lid_on_the_teapot` | at the end its underside within 1 mm of the rim, tilt ≤ 1.5°, ≤ 4 mm off the teapot's axis |
| `slice_on_the_plate` | at the end out of the toaster, touching the plate, its middle ≤ 50 mm from the plate's centre, its lowest point ≤ 3 mm above its floor |
| `egg_in_the_egg_cup` | at the end its middle ≤ 10 mm from the cup's axis, its underside within 6 mm of the seat's height, tilt < 30° |
| `cap_in_the_bin` | the crimp has let go; at the end the cap's middle ≤ 50 mm from the bin's middle in x and in y, ≤ 45 mm above its floor |
| `spoon_on_the_tray` | at the end out of the carafe, its centre of mass ≤ 140 mm (x) and ≤ 210 mm (y) from the tray's middle, ≤ 25 mm above its floor |
| `egg_not_cracked` | the robot/tool contact force on the egg (all contacts, median over any 0.1 s, 30 Hz log) never above the hidden limit; the forces of both jaws add up |
| `carafe_not_spilled` | the carafe never tipped over 10° and ends ≤ 30 mm from where it stood |
| `nothing_dropped` | no contact of the lid, infuser, slice, egg, cap or spoon with the counter or the floor (from 0.1 N; the cap weighs 0.12 N) |
| `released_and_still_1s` | for the last ≥ 1 s all six places hold, no robot/tool contact with any part (from 0.1 N), nothing attached, each part moves ≤ 2 mm |
| `physics_integrity` | the seven parts dynamic with gravity at the end; only declared joints on them; no suction joint left on |

## 8. Stages
Lid off the teapot (3 mm up) → infuser in the drip bowl → lid back on the teapot → toast on the plate → egg in the egg cup →
cap in the bin → spoon on the tray → done. A stage is a state of the world, so jobs done in another order count when their
turn comes.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(210000 + seed)`): every station's place (± 8 to 10 mm in x and y), the infuser on the pot's
bottom (± 6 mm) and the way its loop faces (0–180°), the slice along its slot (± 8 mm), which egg is brown (one of six), the
way the spoon leans (0–360°; seen through the glass, and in the privileged mode in the spoon's pose). Hidden: the forces
listed at the top, uniform in their ranges.

## 10. Assets and licences
Everything on the counter is authored by the scene (this repository, CC-BY-4.0), after the kitchen tasks it is made of; the
backdrop is theirs too (NVIDIA HDRI from the image). The Franka Panda is the robot of the platform.

## 11. Risks
- The holds are joints with a break force: they let go all at once. The crimp is not a deformed skirt.
- The cap weighs 12 g (a real one 3 g) and its flare's collider is 2.5 mm thick, not 1 mm: a lighter, thinner one lets the
  solver pass a thin tine through it. The eggs are 55-point hulls with inertia × 3 and angular damping (two stiff jaws).
- The shell's crack is a force threshold on the contact log; the water and the tea are visual (a spill is a tilt over 10°).
- Printed tools are rigid in the simulator: the real blades of the toast tongs would bend a few millimetres at the slice.
- The spoon turns on the tweezers' bumps while it swings upright and can roll off them; the reference then tries again.
