# Plug-in module off its unbolted base

| Field | Value |
|---|---|
| Setting / robot | Industrial (switchgear assembly bench) / Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×2 (a gauge rung, then the rung it selects); 2 tool changes |
| Hidden property | the rib underside 74–114 mm above the lug cap |
| Author | Yuan Liu |

## 1. Scenario
A workshop cell: a Franka Panda on a riser on a steel assembly bench (top z = 0.860 m), a carpentry-shop HDRI, and
the platform's tool station with its printer. On the bench stands a **socket base**, 70 × 56 mm and 0.50 kg, which is
**a free rigid body** — it rests on the bench and is jointed only to its own two sprung dog links, never to the world.
Its seat plane sits 44 mm above the bench and is **published**. Its only exposed up-facing surfaces are two brass
**brass-capped lugs**, 15 × 16 mm, capped 25 mm above the bench and standing outboard of the module at |y| 34–50 mm; no
other part of the base rises above the seat plane.

A **plug-in module**, 120 mm tall and 0.30 kg, is latched onto that seat and covers it entirely. Two **side ribs**,
40 mm tall and 6 mm along x, stand proud of its walls in the same |y| 34–50 mm band as the lugs — directly above
them. How far the ribs' undersides sit below the module's top face varies per scene; expressed as height above the
lug cap it is **74–114 mm**, and it is not reported.

Declared mechanism: **two spring-loaded dogs** in pockets in the base's seat (`DECLARED_JOINTS`), prismatic links
with 25° flanks, noses 7.5 mm above the seat into a slot in the module's underside, 3.0 mm of stroke and
k = 1000 N/m, each resting on its own inboard joint limit at zero load. Preload is 8–14 N per dog and is hidden, so
retention is 14.3–25.0 N against the base's own 5 N. Release is **geometric**: 1.5 mm of lip rise ends the flank
overlap and the coupling is exactly zero. **No force threshold is read anywhere in this task.**

A **staging riser** (90 × 44 × 55 mm, rubber-capped) stands on the bench. Its top is narrower in y than the module's
footprint, deliberately, so that setting the module down squarely is a real condition and not a formality.

## 2. Goal sentence
"Lift the plug-in module off its socket base and stand it on the staging riser, without lifting the base off the
bench."

## 3. Design intent
**Where does the reaction go.** Every other way of getting a stuck part out ends with the force running out through
the arm into the floor. Here there is no floor to reach: the fixture the part is held to is itself loose, lighter
than the retention holding the part, and the only up-facing surface it offers is 74–114 mm below the only feature
on the part worth lifting. A tool that supplies one force cannot work however strong it is. A tool that supplies
**both halves of the pair, and closes the loop inside its own body**, works with the wrist carrying only their
difference.

The second half is **measure then select, not design to fit**. The vertical offset between the two bearing points is
the hidden scalar, it is not reported, and no published length carries it. It has to be read off the scene at run
time before anything is printed, and the print budget (3 mounts) is far smaller than the range, so trying a family
of tools blind does not get there — `controls/blind_ladder.py` is that control.

Nearest tasks in this repository and what separates them: `pull-bushing-with-two-arms`, `hold-bolt-and-tighten-nut`,
`gpu-out-of-the-slot` and `lens-off-the-camera-body` all need a reaction that one hand cannot provide, and all four
answer it with **a second arm** — `pull-bushing-with-two-arms` §3 states it as the task's definition, "two needs
that one arm cannot meet at once". This task is one-armed, and the reaction never leaves the tool. That is the
whole of the difference, and it is why this one's premise lives in a trajectory predicate (`base_undisturbed`)
rather than in the end state.

## 4. Why the stock gripper fails (measured)
Honestly stated, because the usual argument does not apply here: **the stock gripper can move the module**. Grip
force at the stock TCP is 70 × 60/103.4 = 40.6 N per jaw and the module's μ is 0.40, so about 32 N of friction is
available against about 23 N of retention. Nor is reach the problem: the two side ribs are 84 mm apart centre to
centre and the jaws open to 80 mm, so a stock pair centred on the module sits at |y| = 40 mm, inside the 34–50 mm
rib band on both sides, and necessarily engages both rib undersides or neither.

What the stock gripper cannot do is **react**. Nothing of it bears on a lug cap, so the reaction to pulling the
module runs through the arm to the floor rather than into the base, and the base comes up with the module.
`controls/stock_only.py` (the stock fingers' best attempt, graded 0), measured in this task's gate:

| quantity | measured | tolerance |
|---|---|---|
| base rise, max | **119.084 mm** | 2.0 |
| base shift, max | 157.589 mm | 5.0 |
| base tilt, max | 1.59° | 2.0 |
| stages reached | 1 of 4 | — |

It failed `module_off_base`, `module_on_mat`, `module_upright`, `base_undisturbed`, `never_dropped` and
`held_released_and_still`. Read the first two rows with the last: the stock fingers do free the latch — stage 1 is
reached — and they do lift. What comes up is the whole assembly. The base leaves the bench by 119 mm and travels
157.6 mm across it while staying nearly level (1.59°, inside its own tilt budget); it is the **module** that ends
93.73° over, resting on the bench. The grip was never the problem and the lift was never the problem.

The same control on the ForgeRSI build of this task measured a 116.877 mm base rise. Two simulator builds, two
different hidden instances, 1.9 % apart: the failure is the mechanism's, not one platform's.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s charged on the first mount of each).
The reference prints two finger pairs and makes two tool changes: a gauge rung, mounted only to read how far the rib
sits above the lug cap, and then the rung that reading selects. Where the rib sits lowest (a measured v under 74.5 mm)
the reading selects the gauge rung itself and the reference prints one; it is two on the public scene and on all but the
bottom 1.1% of the range. The jaw drive pushes with up to its force limit in either direction, closing or opening, and a
printed `finger_pair` mounts on the finger carriage with its own y = 0 on the gripping plane. No change-back is
required; the episode ends with the module standing on the riser.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Ten, all of which must hold; the same numbers as instruction.md.
- `module_off_base` — the module's footprint clear of the base's footprint by ≥ 40.0 mm, and no module/base contact
- `module_on_mat` — the module's bearing face within ±1.5 mm of the riser's top, its bottom-face centre within
  10.0 mm of the riser's axis in both x and y
- `module_upright` — tilt ≤ 10.0°
- `base_undisturbed` — **a trajectory predicate over the whole episode**: the base never rose more than 2.0 mm off
  the bench, never shifted more than 5.0 mm, never tilted more than 2.0°. This is the premise's own metric
- `latch_worked` — positive evidence that the module's **lip** rose ≥ 1.5 mm, the published flank overlap, **while a
  dog's nose was still touching it and the base was still seated**, with both dogs' travel inside 0 to 3.0 mm. The
  lift is read at the lip (module x 9–17 mm), not at the bearing lands, because the module pitches as it is pried
  and a length on a body with rotational freedom is meaningless without its landmark
- `released` — no robot or tool contact on the module or the base
- `still` — module and base both under 0.01 m/s and 0.10 rad/s, from pose finite differences of the 30 Hz log,
  never from PhysX velocity
- `held_released_and_still` — off the base, on the riser, released and still for the last ≥ 1.0 s
- `never_dropped` — no module contact with the bench or the floor, and never more than 25.0 mm below the riser's top
- `physics_integrity` — the module dynamic with gravity, no undeclared joint referencing it, no pose writes after
  reset. The base is a declared scene mechanism: dynamic, gravity on, jointed only to its own two dog links

## 8. Stages
1. **latch released** — the lip has risen ≥ 1.5 mm while the base was still within its rise and shift budget
2. **module off the base** — the footprints are clear by ≥ 40.0 mm with no module/base contact
3. **module on the riser** — seated within ±1.5 mm, centred within 10.0 mm, upright within 10.0°
4. **done** — every predicate holds

## 9. What varies between seeds
- The rib underside's height above the lug cap, **74–114 mm** (hidden), drawn continuously and never snapped to a
  millimetre grid, so the residual gap a measure-then-select step leaves is spread across its window rather than
  landing on one point of it
- The dogs' preload, **8–14 N each**, giving 14.3–25.0 N of retention. It is **not** a hidden property and is not
  claimed as one: it changes how wrong approaches fail, not what a solution has to do, since release is geometric and
  no force threshold is read anywhere in this task. It is listed here as a parameter that varies, which is what it is.
  Nothing published is a function of it all the same, and `scene.py` keeps it in its leak test for that
- The base's position (**±20 mm**) and yaw (**±6°**), and the riser's position (**±20 mm**). The turn stops at 6°
  rather than going further because the module already overhangs the riser by 6 mm in y on a 44 mm top: rotating it
  there by much more walks a bearing land off the edge, so a bigger turn needs the carry to square the module to the
  riser before setting it down

## 10. Assets and licences
Own geometry (bench, socket base, dogs, module, ribs, lugs, riser, walls, floor) authored in `scene.py`. From the
platform image: the Franka (Apache-2.0); NVIDIA Skies `carpentry_shop_01_4k.hdr` (NVIDIA Isaac Sim additional
software and materials terms).

## 11. Risks
- The base is a **floating-base articulation**, which is the least common scene construction in this repository: a
  free rigid body carrying its own joints and never jointed to the world. `controls/nop.py` exists partly to check
  that this is stable at rest with no tool and no agent action.
- **The reference's own margin on `base_rise_mm` is thin: 1.725 mm of the 2.0 mm budget on the worst of 20
  robustness seeds, a 1.16× margin** (tilt 1.516° of 2.0°, a 1.32×; shift is not close at 2.816 of 5.0). All 20
  seeds pass. The cause is not the widened placement — the correlation between |base yaw| and base rise across
  those seeds is −0.03 — but the mechanism: reacting the pull through a lug cap pivots the base about a foot, and
  rise tracks tilt at 1.13–1.14 mm per degree on every seed. Some rise is therefore inherent to any solution that
  reacts into the base rather than into the world. `base_rise_mm = 2.0` was set before the placement widened and
  has not been re-derived since; if a hidden seed exceeds it, that calibration is the thing to look at first, not
  the reference.
- `base_undisturbed` carries the whole necessity claim — not one support among several, the only one. If a future
  edit bolted the base down, or added any raised structure outboard of the lugs, the task would collapse into an
  ordinary reach problem. The scene module states this as a load-bearing invariant at the top of the file.
- The release criterion is a **position**, 1.5 mm of lip rise, not a force. The dogs' preload is hidden and the
  retention it produces is never read by the verifier; preload only changes how hard the wrong approaches fail.
- The module has ±4 mm of x play and 3.5 mm of y play in the latch pocket, so it can shed part of the dogs' camming
  by shifting instead of lifting. `latch_worked` therefore reads the lip's rise, not the dogs' cam travel, and keeps
  the cam as a diagnostic only.
- The four controls fail at **four different points of the same sequence**, which is what makes the premise hard to
  escape rather than merely unmet. Ordered by how far each one gets:
  `wrong_puller` — the reference tool with its leg and foot deleted, nothing else changed — never starts: the lip
  rises 0.135 mm against the 1.5 mm `latch_worked` needs, and `base_undisturbed` passes at 0.596 mm because no
  force is built at all. (The author predicted a shared rise for it before the run and was wrong; the measured
  failure is earlier than predicted.)
  `blind_ladder` (three spaced rungs, no measurement) frees the latch — 2.783 mm of lip rise — and then stops: the
  module gains 5.027 mm of lift in the whole episode and never leaves the base's footprint. It leaves the base
  inside budget (shift 4.755 of 5.0, tilt 1.83° of 2.0).
  `wrong_v` (one rung guessed at mid-range, no measurement) frees the latch and does carry — 202.5 mm of lift —
  but fails `released`: it never gets the module down onto the riser and lets go.
  `stock_only` frees the latch and lifts, and the base comes with it (rise 119.084 mm, shift 157.589 mm).
  Latch, extraction, placement, reaction: one control stops at each.
- `module_on_mat` reads the standoff at the lowest corner of the contact rectangle, not at the bottom-face centre.
  Read at the centre it would be a tilt limit in disguise — asin(1.5/22) = 3.91° in roll — tighter than the 10.0°
  that `module_upright` declares.
