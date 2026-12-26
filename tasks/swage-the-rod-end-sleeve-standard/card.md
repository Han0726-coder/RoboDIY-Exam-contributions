# Swage the rod end sleeve

| Field | Value |
|---|---|
| Setting / robot | Rigging shop bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (split hexagonal forming die `hex_die`); 1 tool change, no change-back |
| Hidden property | the sleeve's bore radius (8.6–9.4 mm, so a wall moves 2.6–3.4 mm to reach the rod); how hard each of the six wall segments moves (breakaway 4.3–4.9 N, drawn per segment) |
| Author | Yuan Liu |

## 1. Scenario
A rigging bench with a rod end standing in a holder. The **rod** is aluminium (0.109 kg), stepped and set loosely 60 mm
into the holder (holder top 0.870): a Ø 15 mm foot to 0.880, a Ø 12 mm middle to 1.080, a Ø 15 mm stop to 1.088, and
the Ø 12 mm spigot the sleeve sits on, to 1.128. Two **anti-rotation lugs** stand on the stop at 0° and 180°
(r = 6.0 → 7.2 mm, 1.0 mm half-width, 3.5 mm tall); they engage a ±11.25° keyway cut through the sleeve's lower
bearing land and leave 1.66° of play, so the sleeve turns only with the rod; the rod itself can turn in its round
socket. The **proof ring** is a steel washer, Ø 71 × 12 mm with a 14 mm bore
(0.360 kg): its bore passes the Ø 12 mm middle and it rests on the 15/12 step, so the proof load the swage must carry
is the ring plus the rod, **4.6 N**. The tool station (assumed tool-change and print service) is a cabinet beside the
bench; a toolbox and a stool are visual props.

The **sleeve** is a hexagonal aluminium ferrule, 28 mm long, 3.0 mm wall, its bore radius hidden. It is built as a free
core ring carrying two 4 mm bearing lands (outer r 6.9 mm, 0.25 mm clearance on the spigot — the only colliders the
core has) plus six wall segments, one per flat of the hexagon, with a 5.0 mm gap left at each vertex so neighbours
never touch when they are driven in.

**Declared mechanism** (`DECLARED_JOINTS` = `/World/Cell/Mech/`; the video footer states it):
- Each wall segment (`/World/Cell/Mech/Seg0`–`Seg5`) is joined to the core by a radial prismatic joint, limits
  `[-travel, 0]`, travel 3.3–4.1 mm by seed, the last 0.7 mm of which is interference on the rod. Its spring drive
  has target 0 as delivered and a **force cap equal to that segment's hidden breakaway force**, so the segment holds
  its delivered position against disturbance but gives way to a tool that pushes harder.
- **The swage is declared, not simulated plastic flow.** Once a segment has been closed 60 % of its way to the rod *while
  all six are confined at once*, held for 4 consecutive 30 Hz samples (0.13 s), its drive target moves PAST the joint's lower limit and its stiffness rises to `seg_N / interfere` — once and irreversibly. The drive then
  saturates and the segment bears on the rod with its breakaway force. See `post_build` and `_set_swaged`.
- The parts are solved with 255 position iterations (`SOLVER_ITERS`), so the light walls are as hard as metal: pads stop
  on walls that are seated on the rod, and the collar carries a push of over 100 N on the sleeve.
- Nothing is welded or attached at any point: the grip on the rod is **contact friction** (μ 0.35, aluminium on
  aluminium) between the six bearing segments and the spigot, and the lift is judged from the ring's height.

## 2. Goal sentence
"Swage the aluminium sleeve onto the rod end, then lift the assembly by the sleeve: the proof weight must come up with
it."

## 3. Design intent
A split forming die: the only way two parallel jaws can load six faces at once is for the two halves to meet as a
**closed cavity**. The printer's `finger_pair` mirrors the left finger to the right, which is exactly the constraint a
two-part die is designed around, so the mirror stops being a limitation and becomes the mechanism.

Success is decided by a **count of loaded faces**, not by force: the confinement rule needs all six at once. A
flat pad reaches one flat of the hexagon, or the two beside a corner, so a pair of pads reaches two or four of the six,
and a stronger squeeze does not change that; the hand's own palm can push in a fifth. Six walls that have taken their set
grip the rod with at least 9 N, against the 4.6 N proof load.

**Nearest neighbours and the separator.** `press-bearing-into-covered-housing` and `ball-bearing-press-fit` also press
a part home against a declared spring mechanism, but their tools transfer load 1:1 through a single face, and their
verdict is a depth. `uncap-the-crimped-vial` also defeats a crimped ferrule, but the stock gripper fails there by
friction (a smooth cap at μ 0.15 gives 21 N of grip) and succeeds the moment a tool with teeth is printed.
`assemble-keyed-control-box` also keys a part's clocking, but there the key is what the agent must align. The
measurable separator here: **the verdict is whether all six faces carry load at the same instant, which two flat pads
cannot reach with any force.** Measured: stock fingers closed with their full force at six yaw angles and three heights
press 2 to 4 of 6 walls, 5 with the palm, and latch none (section 4).

## 4. Why the stock gripper fails (measured)
The stock fingers are flat pads. Closed on a hexagon they reach the two flats that face the closing axis, or, turned
towards a corner, the two flats beside it on each side: four at most, and a set needs all six at once.

`controls/stock_only.py` (bare fingers, no print) closes the jaws to 0, their full force, at yaw 0°, 10°, 20°, 30°, 45°
and 90° at the sleeve's middle and at three of these yaws 6 mm lower and higher. On seeds 3, 11 and 12 the jaws stall at
16.5–18.4 mm on the seated walls, 2 to 4 walls are in, the others stay out, and **no segment latches**. The assembly comes
up with the hand only while the jaws squeeze it. Reward 0.0, stages 0.0. `controls/stock_palm.py` adds the palm: hand
tilted 75°, jaws on two corners, its lower face pushing on the wall between them. The loose rod leans away by about 1.15°,
then the holder stops it and the fifth wall goes in; the sixth, on the far side, stays out.

`controls/wrong_tool.py` does the same with printed **flat pads** (TPU95A, μ 1.00, the most grip the printer offers) at
yaw 0°, 30°, 60° and 90°. Measured pressed depth per segment on the public seed at yaw 0:
`0.00, 3.54, 0.00, 0.02, 3.62, 0.03` mm, at yaw 30: `3.81, 2.58, -0.01, 3.40, 1.98, 0.16` mm. Again 2 to 4 walls, none
latched. Reward 0.0, stages 0.0. `controls/nop.py` also scores 0.0 / 0.0.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode. Reference sequence: **T00 → D:hex_die** — one
print, one tool change, no change-back.

Recovery is a property of the declared mechanism: a segment that does not latch is pushed straight back out by its own
drive the moment the jaws open, so a failed squeeze leaves the sleeve as delivered, perhaps turned with the rod, and
costs only time. The reference opens the jaws after each squeeze and counts the walls that stay in; on a miss it turns
the die to the sleeve's present flats and squeezes again, up to ten times. On seeds 3, 11, 12, 33, 36 and 44 the first
squeeze set all six walls. A lift does not test the swage: closed jaws carry a loose sleeve, and the rod with it.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `swaged` | at least **5** of the 6 wall segments have latched (declared swage; they latch all six together), and stay latched at the end |
| `proof_load_up` | the proof ring's underside is **≥ 60 mm** above where it hangs, the rod has slipped **≤ 2.0 mm** through the sleeve (measured along the rod), and the rod's tilt is **< 15°** |
| `still` | at the end, the ring's speed is < 0.01 m/s (it may turn on the rod) |
| `proof_hold_1s` | the load is up and still for a continuous **1.0 s**, with creep ≤ 1.0 mm |
| `hangs_from_sleeve` | in that second, as the median over any 0.1 s: the rod and the ring push on nothing that stands somewhere (holder, bench) with **0.5 N** or more, the robot and its tools do not touch the ring (0.5 N), and press on the rod with less than **2 N**, all contacts added up (to carry the 4.6 N they would need more) |
| `physics_integrity` | no part made kinematic, no gravity disabled, every rigid body still a rigid body |

## 8. Stages
1. **first segment swaged** — one wall segment has latched, with the sleeve in its place on the rod's end.
2. **five segments swaged** — at least five are latched: the ferrule now grips.
3. **proof weight up** — the ring is 60 mm above where it rests, hanging from the sleeve alone.
4. **done** — the load has been held up, still, for 1 s.

## 9. What varies between seeds
Drawn from `np.random.default_rng(72000 + seed)`, in this order: the rod's xy (±15 mm, ±25 mm about 0.46, 0.02);
**the sleeve's bore radius, 8.6–9.4 mm, hidden**; **the six breakaway forces, 4.3–4.9 N each, hidden, drawn one by
one**; three draws without effect (a tray that is no longer in the scene); the lighting colour temperature
(5200–5800 K). Everything else — the rod's steps, the lugs, the ring, the holder — is the same in every scene.

## 10. Assets and licences
No new assets. The scene is built from primitives by `robodiy_sim.author`, lit by the platform's indoor HDRI
(`ZetoCG_com_WarehouseInterior2b.hdr`), with two SimReady props (`toolbox_a01`, `stool_a01`) and the platform's Franka
Panda — all from the pinned Isaac Sim 5.1 asset set, under their existing licences. Task files: CC-BY-4.0.

## 11. Risks
- **The swage is declared, not simulated.** Plastic flow is not modelled; what is modelled is a drive whose target
  moves past its limit, once and irreversibly, under a stated condition. The grip that follows is ordinary contact
  friction and the proof test measures it, but a reviewer should read the latch itself as a declaration.
- **The count separates the tools by one wall.** All 6 are needed; flat pads reach 4, with the palm 5.
- **A split die can miss.** The rod stands loose, so a closing die may push the sleeve to one side or turn it by half a flat
  into the gap between its halves. Plain split hexagons set the walls in some squeezes and not in others, by their depth.
  A miss is visible (the walls spring back out when the jaws open) and can be repeated.
- **The wrist is not a usable "is it holding" sensor here, and that is a real difficulty.** A die grips by squeezing,
  so the wrist reads the residual of six opposing clamp normals (8–13 N each): measured 0.8–2.3 N while carrying the
  full 4.6 N load, inside its own 0.3 N/axis noise. An agent that tests its grip by force will conclude it has
  nothing. The honest signals are visible: whether the walls stay in when the jaws open, and whether the ring stays up.
- **Clocking is a visible requirement, not a hidden one.** A cavity tolerates about ±12° of error, and the flats can be
  seen. The lugs keep the sleeve from turning on the rod, but rod and sleeve can turn together in the holder: after a
  squeeze the flats may face another way, and the instruction says so.
- **Lower bound on the die's force.** The cavity's force comes from its overtravel, not from its stroke; a design that
  bottoms its cavity on itself rather than on the work delivers almost nothing. This is a real design trap and the
  reference's own first two designs fell into it.
