# Swage the rod end sleeve

| Field | Value |
|---|---|
| Setting / robot | Rigging shop bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (split hexagonal forming die `hex_die`); 1 tool change, no change-back |
| Hidden property | the sleeve's bore radius (8.6–9.4 mm, so the forming stroke is 3.4–4.1 mm); how hard each of the six wall segments moves (breakaway 4.3–4.9 N, drawn per segment) |
| Author | Yuan Liu |

## 1. Scenario
A rigging bench with a rod end standing in a holder. The **rod** is aluminium (0.109 kg), stepped and clamped 60 mm
into the holder (holder top 0.870): a Ø 15 mm foot to 0.880, a Ø 12 mm middle to 1.080, a Ø 15 mm stop to 1.088, and
the Ø 12 mm spigot the sleeve sits on, to 1.128. Two **anti-rotation lugs** stand on the stop at 0° and 180°
(r = 6.0 → 7.2 mm, 1.0 mm half-width, 3.5 mm tall); they engage a ±11.25° keyway cut through the sleeve's lower
bearing land and leave 1.66° of clocking play. The **proof ring** is a steel washer, Ø 71 × 12 mm with a 14 mm bore
(0.360 kg): its bore passes the Ø 12 mm middle and it rests on the 15/12 step, so the proof load the swage must carry
is the ring plus the rod, **4.6 N**. The tool station (assumed tool-change and print service) is a cabinet beside the
bench; a toolbox and a stool are visual props.

The **sleeve** is a hexagonal aluminium ferrule, 28 mm long, 3.0 mm wall, its bore radius hidden. It is built as a free
core ring carrying two 4 mm bearing lands (outer r 6.9 mm, 0.25 mm clearance on the spigot — the only colliders the
core has) plus six wall segments, one per flat of the hexagon, with a 5.0 mm gap left at each vertex so neighbours
never touch when they are driven in.

**Declared mechanism** (`DECLARED_JOINTS` = `/World/Cell/Mech/`; the video footer states it):
- Each wall segment (`/World/Cell/Mech/Seg0`–`Seg5`) is joined to the core by a radial prismatic joint, limits
  `[-travel, 0]`, travel 3.4–4.1 mm by seed, the last 0.7 mm of which is interference on the rod. Its spring drive
  has target 0 as delivered and a **force cap equal to that segment's hidden breakaway force**, so the segment holds
  its delivered position against disturbance but gives way to a tool that pushes harder.
- **The swage is declared, not simulated plastic flow.** Once a segment has been closed 60 % of its stroke *while at
  least five of the six are confined at once*, held for 4 consecutive 30 Hz samples, its drive target moves PAST the
  joint's lower limit and its stiffness rises to `seg_N / interfere` — once and irreversibly. The drive then
  saturates and the segment bears on the rod with its breakaway force. See `post_build` and `_set_swaged`.
- Nothing is welded or attached at any point: the grip on the rod is **contact friction** (μ 0.35, aluminium on
  aluminium) between the six bearing segments and the spigot, and the lift is judged from the ring's height.

## 2. Goal sentence
"Swage the aluminium sleeve onto the rod end, then lift the assembly by the sleeve: the proof weight must come up with
it."

## 3. Design intent
A split forming die: the only way two parallel jaws can load six faces at once is for the two halves to meet as a
**closed cavity**. The printer's `finger_pair` mirrors the left finger to the right, which is exactly the constraint a
two-part die is designed around, so the mirror stops being a limitation and becomes the mechanism.

Success is decided by a **count of loaded faces**, not by force: the confinement rule needs five of six at once. The
arithmetic, checked over 21 seeds, is that six driven flats grip the rod with 7.5–7.9 N and two driven flats with
3.3–3.4 N, either side of the 4.6 N proof load. That gap does not close with a stronger squeeze, because a flat pad
cannot reach the other four faces at any force.

**Nearest neighbours and the separator.** `press-bearing-into-covered-housing` and `ball-bearing-press-fit` also press
a part home against a declared spring mechanism, but their tools transfer load 1:1 through a single face, and their
verdict is a depth. `uncap-the-crimped-vial` also defeats a crimped ferrule, but the stock gripper fails there by
friction (a smooth cap at μ 0.15 gives 21 N of grip) and succeeds the moment a tool with teeth is printed.
`assemble-keyed-control-box` also keys a part's clocking, but the key is what the agent must align, not what holds the
work still while a tool forms it. The measurable separator here: **the verdict is how many of six faces carry load at
the same instant (≥5), which a two-point grip cannot reach with any force.** Measured: flat pads driven at four
different yaw angles press exactly 2 of 6 to full depth and latch none.

## 4. Why the stock gripper fails (measured)
The stock fingers are flat pads. Closed on a hexagon they load the two flats that face the closing axis and nothing
else — and the anti-rotation lugs fix the sleeve's clocking, so turning the hand does not bring different faces under
the pads.

`controls/wrong_tool.py` runs the reference program with printed **flat pads** (TPU95A, μ 1.00, the most grip the
printer offers) and retries at yaw 0°, 30°, 60° and 90°. Measured pressed depth per segment at yaw 0:
`0.18, 3.33, 0.04, 0.74, 3.52, 0.53` mm — the two flats on the closing axis go home, the other four stay within
0.8 mm. Every yaw gives the same 2-of-6. The confinement rule needs five at once, so **no segment latches at all**,
and under the proof load the rod slides 7.82 mm through the sleeve. Reward 0.0, stages 0.0.

`controls/stock_only.py` (bare fingers, no print) cannot even hold the sleeve square: 0 of 6 segments move and the
assembly is pushed over (rod tilt 94.7°). Reward 0.0, stages 0.0. `controls/nop.py` also scores 0.0 / 0.0.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode. Reference sequence: **T00 → D:hex_die** — one
print, one tool change, no change-back.

Recovery is a property of the declared mechanism: a segment that does not latch is pushed straight back out by its own
drive the moment the jaws open, so a failed squeeze leaves the sleeve exactly as delivered and costs only time. The
reference allows four attempts, each with a small recentring nudge, and tests each squeeze by lifting; on the public
seed and on all 20 sweep seeds the first attempt was enough.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `swaged` | at least **5** of the 6 wall segments have latched (declared swage), and stay latched at the end |
| `proof_load_up` | the proof ring's underside is **≥ 60 mm** above where it hangs, the rod has slipped **≤ 2.0 mm** through the sleeve, and the rod's tilt is **≤ 15°** |
| `still` | at the end, linear speed ≤ 0.01 m/s and angular speed ≈ 0 |
| `proof_hold_1s` | the load is up and still for a continuous **1.0 s**, with creep ≤ 1.0 mm |
| `physics_integrity` | no part made kinematic, no gravity disabled, every rigid body still a rigid body |

## 8. Stages
1. **first segment swaged** — one wall segment has latched onto the rod.
2. **five segments swaged** — five are latched at once: the ferrule now grips.
3. **proof weight up** — the ring is 60 mm clear of where it hangs, carried by the swage.
4. **done** — the load has been held up, still, for 1 s.

## 9. What varies between seeds
Drawn from `np.random.default_rng(72000 + seed)`, in this order: the rod's xy (±15 mm, ±25 mm about 0.46, 0.02);
**the sleeve's bore radius, 8.6–9.4 mm, hidden**; **the six breakaway forces, 4.3–4.9 N each, hidden, drawn one by
one**; the tray's xy (±20 mm) and yaw (±8°); the lighting colour temperature (5200–5800 K). Everything else — the
rod's steps, the lugs, the ring, the holder — is the same in every scene.

## 10. Assets and licences
No new assets. The scene is built from primitives by `robodiy_sim.author`, lit by the platform's indoor HDRI
(`ZetoCG_com_WarehouseInterior2b.hdr`), with two SimReady props (`toolbox_a01`, `stool_a01`) and the platform's Franka
Panda — all from the pinned Isaac Sim 5.1 asset set, under their existing licences. Task files: CC-BY-4.0.

## 11. Risks
- **The swage is declared, not simulated.** Plastic flow is not modelled; what is modelled is a drive whose target
  moves past its limit, once and irreversibly, under a stated condition. The grip that follows is ordinary contact
  friction and the proof test measures it, but a reviewer should read the latch itself as a declaration.
- **The margin is thin on purpose.** Across the 20-seed sweep the typical outcome is 5 of 6 segments latched, 6 of 6
  on a minority — the threshold sits on the typical value, not below it. That is what makes a weaker tool fail, and it
  also means a scene change that costs a few tenths of a millimetre of stroke can cost a seed.
- **The wrist is not a usable "is it holding" sensor here, and that is a real difficulty.** A die grips by squeezing,
  so the wrist reads the residual of six opposing clamp normals (8–13 N each): measured 0.8–2.3 N while carrying the
  full 4.6 N load, inside its own 0.3 N/axis noise. An agent that tests its grip by force will conclude it has
  nothing. The honest signal is visible — the ring either rises with the hand or it does not — and the overview and
  wrist cameras both show it.
- **Clocking is a visible requirement, not a hidden one.** The lugs and the keyway are plain geometry; the cavity
  tolerates about ±12.2° of clocking error and the key leaves 1.66° of play, so an agent that aligns its die to the
  sleeve at all will clear it. Without the lugs the die itself spun the sleeve half a pitch into a vertex jam
  (measured 30° at up to 10 rad/s), which is why they are there.
- **Lower bound on the die's force.** The cavity's force comes from its overtravel, not from its stroke; a design that
  bottoms its cavity on itself rather than on the work delivers almost nothing. This is a real design trap and the
  reference's own first two designs fell into it.
