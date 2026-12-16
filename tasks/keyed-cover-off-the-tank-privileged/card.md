# Keyed cover off the tank

| Field | Value |
|---|---|
| Setting / robot | Industrial maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 finger pair `cover_key`); 1 tool change |
| Hidden property | which opposed pair of the four cast pockets is the keyway pair; the undercut depth inside it (3.0–4.5 mm) |
| Author | Yuan Liu |

## 1. Scenario
A benchtop parts-washer tank (static) stands on a steel fitter's bench, top z = 0.780 m. Its machined top plate is
420 × 340 × 24 mm at z = 0.900 m, with a 241.4 mm square rebate 18 mm deep whose floor carries the cover. The cover is
a cast-aluminium plate 240 × 240 × 18 mm, 1.810–1.813 kg (17.76–17.78 N), seated flush with the plate's top face with
0.7 mm of clearance per side. Its top face carries 2.5 mm cast anti-slip ribs at 12 mm pitch and four pockets on an
80 mm radius, mouths 44 (tangential) × 13 (radial) mm, necking at 6.5 mm and bottoming at 12.5 mm below the top face;
one opposed pair is undercut under the outboard edge of its neck. A 350 mm square grey mat lies on the bench. The cover
is the only dynamic part; every fixture is a static collider of exact PhysX boxes, so no cavity passes through a convex
decomposition, and the cover itself is one rigid body of 75 exact boxes. Declared mechanisms: none — no joint, no
spring, no modelled vacuum. Declared simplification: the tank and cover are flooded with degreasing solvent, so every
wetted surface is mu_s 0.05 / mu_d 0.045 with PhysX friction combine mode "min".

## 2. Goal sentence
"Take the square access cover off the parts-washer tank and lay it flat on the grey bench mat."

## 3. Design intent
A part with nothing to grip and no friction to grip it by. The 0.7 mm clearance leaves no edge; the pockets are
narrower than the closed fingertips; and the solvent film caps any friction-borne lift at 2 × 0.05 × 70 N = 7.0 N
against a 17.8 N cover, so interference and high-friction grips are closed off by arithmetic rather than by judgement.
What is left is the positive geometric undercut in two of the four pockets, and the tool that reaches it has to use the
jaw drive backwards: bosses that enter two opposed pockets closed and hook under their lips when the jaws OPEN. Two
opposed points, not one, because one point cannot react the moment of a 240 mm casting hanging off it.

Two tasks here already lift a flush, handle-less lid off a vessel and set it down: `lid-off-the-coolant-tank` and
`lift-the-dewar-lid`. Both are T-key tasks — one slot, a key through it, a quarter turn to lock, so the tool's second
degree of freedom is the wrist's yaw and the release is a turn back. This task's second degree of freedom is the jaw
stroke run backwards, and closing the jaws releases. The two are not variants of one idea: `lift-the-dewar-lid` puts
exactly this motion in a control (`controls/stock_only.py`: a fingertip in the slot, the jaws opened against its side)
and the lid stays in its collar, because a 4 mm plate edge has nothing to hook under. Here the same motion is the only
one that works, because the pockets have an undercut lip.

## 4. Why the stock gripper fails (measured)
Measured from the Franka finger's **collision** mesh (20.974 × 26.5 × 53.849 mm, watertight), which is 1.96× the
visible finger's volume, so the visible blade is not what PhysX blocks on.
- **Stroke.** An opposed pocket pair is 160.0 mm apart. At jaws = 80 mm one finger's collision mesh spans hand-y
  [39.867, 66.403], so the pair's widest outer span is **132.806 mm — 27.2 mm short**. A diagonal pair (113.14 mm)
  would need a negative opening.
- **Aperture.** Against a 13.000 mm neck the collision mesh admits one stock finger **0.675 mm** pad-width or
  **0.112 mm** edge-on — and in scene it does not get even that far. Measured from this gate's own record
  (`controls/stock_only.py`, `api_calls.jsonl.gz`): commanded 0, 0.2, 0.5, 1, 2 and 4 mm below the mouth plane, all
  six guarded stops land within **0.02 mm** of the stop taken on the cover's cast rib tops, i.e. **2.48 mm above the
  mouth plane**, with a spread of 0.06 mm across the six. No part of the finger enters the pocket at any commanded
  depth. The 0.112 mm figure is an upper bound from the neck alone; the ribs stand 2.5 mm proud of the mouth and the
  finger bottoms out on them first. Which of the two stops it is not separable from a z reading, and does not need
  to be: the pocket is not entered either way.
- **Friction.** With the cover wetted at mu 0.05 and the jaw drive limited to 70 N per finger, no grip of any shape
  lifts more than 7.0 N. The cover weighs 17.8 N.
- **Vacuum.** Ruled out by the casting, not by the API: the 2.5 mm ribs at 12 mm pitch leave no flat patch wider than
  9.5 mm, below the printer's 10 mm minimum lip, and the surface carries a solvent film. `SEALABLE = {"cover": False}`.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cover_key`
(PA12 finger pair, a boss on each finger that enters a 13 mm neck closed and engages the undercut lip when the jaws
open). One tool change, one print. Wrong designs: anything that grips only from outside; anything that seals; anything
that engages one pocket only — it reaches the mat but fails `cover_carried_level`.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Twelve, all of which must hold; the same numbers as instruction.md.
- `cover_off_tank` — cover centre clear of the rebate footprint by ≥ 60.0 mm
- `cover_on_mat` — every plate corner inside the mat rectangle by ≥ 5.0 mm
- `cover_resting` — lowest cover point −0.5 to +2.0 mm about the mat's top face
- `cover_flat` — tilt ≤ 5.0°
- `released` — no robot/tool contact above 0.5 N, no vacuum, no attachment, TCP ≥ 25.0 mm clear of the cover's box
- `still` — < 1.0 mm/s and < 2.0°/s, from pose finite differences of the 30 Hz log, never from PhysX velocity
- `hold_1s_final` — all six of the above for the last ≥ 1 s
- `cover_carried_level` — total tilt from horizontal ≤ 12.0° over the carry window: every sample, **from the one in
  which the cover left its rebate onward**, in which a tool bears on the cover above 0.5 N. The window is an *event*,
  not a height — latched at the stage-1 condition (`out_of_rebate_mm` = 18.0 mm of top-face rise, the rebate's depth,
  at which the cover's underside reaches the plate) and open for the rest of the episode, because once out the cover
  does not go back in. Any height threshold can be walked under: the mat is 118 mm *below* the plate, so a carry can
  break the cover out, sink below the plate and cross down there. That is why the window reuses `out_of_rebate_mm`
  rather than taking a constant of its own — "out of the rebate" is one event with one number — and why
  `off_tank_margin_mm`, a horizontal clearance, must never again be read as a height.
  **The cap is a property of the cover, not of the reference's tool.** The casting leaves the tank solvent-flooded
  and its top face holds that solvent in the anti-slip ribbing (2.5 mm relief at 12 mm pitch → 9.5 mm channels) and
  in the four cast pockets (44 × 13 mm mouths, full to the neck at 6.5 mm). A brim-full channel of depth h and width
  w sheds at atan(2h/w): the ribbing at 27.8°, a pocket across its 44 mm axis at **16.5°**, which is the binding
  feature — so the cover starts losing solvent at about 16.5° of tilt in any direction, and the cap sits 1.37× below
  it. On the other side, a legitimate two-point design is bounded at about √(4.29² + 7.33²) = 8.5° of total tilt
  (pitch at the unbuildable zero-thickness limit, atan(12.0/160) = 4.29°; roll about the keyway line is a mode the
  pockets cannot constrain and the reference measures 6.73–7.33°), so the cap clears it by 1.41×. Measured: two
  opposed points 7.3° worst, a one-point hook 38.17–43.75°. The pitch/roll decomposition is kept as a diagnostic.
  Passes vacuously only if the cover was never held clear of its rebate, in which case stage 1 and `cover_off_tank`
  have already failed.
- `cover_not_driven_into_fixtures` — ≤ 150 N against tank plate, tank, mat, bench or floor, as the median of 3
  consecutive 30 Hz samples (a 0.1 s window), never an instantaneous reading
- `tank_plate_undamaged` — ≤ 60 N of tool/robot load on the machined sealing face, same 0.1 s median
- `cover_not_dropped` — no floor contact above 0.5 N, and never more than 5 mm below the mat's top face
- `physics_integrity` — the cover dynamic with gravity, no undeclared joint referencing it

The tool-on-cover pair force is reported but is deliberately **not** a predicate: a tool that engages by opening its
jaws necessarily applies the drive's full symmetric squeeze, hard-limited to 2 × 70 N and self-cancelling across
240 mm of casting, so a cap there would penalise the sanctioned mechanism instead of measuring damage.

## 8. Stages
`cover out of the rebate` (the cover's underside up to the tank's top face: an 18.0 mm top-face rise, the full depth of
the rebate) → `cover clear of the tank` (`cover_off_tank`) → `cover on the mat` (`cover_on_mat`, `cover_resting`,
`cover_flat`) → `done` (success).

## 9. What varies between seeds
- **Tank centre** ±20 mm in x and y about (0.420, 0.120), and **tank yaw ±20°**: the plate, the rebate, the ribbing and
  the seated cover all turn with it, so neither the approach direction nor the keyway line can be assumed. The
  verifier measures the cover's clearance in the tank's own frame for the same reason.
- **Mat centre** ±20 mm about (0.400, −0.360). The mat sits 60 mm further out than before: at 20° the plate's corner
  reaches 231.6 mm from the tank centre in −y against 170 mm square-on, and the old centre left the two overlapping.
  Its **size follows the tank's yaw** and is derived in `scene.py` (`MAT_SIDE`), not chosen: nothing re-squares the
  cover between the rebate and the mat, so the mat has to hold a 240 mm square turned up to 20.15°, whose
  axis-aligned half-extent is 120 × (cos θ + sin θ) = 154.0 mm — 28% more than square-on — plus the verifier's 5 mm
  corner margin. 350 mm square clears that by 6.0 mm and leaves 60 mm between the mat and the turned tank plate.
- **Cover yaw within the rebate** ±0.15° — the 0.7 mm perimeter clearance permits no more. This is on top of the
  tank's yaw.
- **The undercut depth**, uniform on 3.0–4.5 mm. It is **not** a hidden property and is not claimed as one: nothing a
  solution does depends on the value, since a boss that engages a 3.0 mm undercut engages a 4.5 mm one, and the
  reference never reads it. It is listed here as a parameter that varies, which is what it is.

The one hidden quantity is **which opposed pair of pockets is the keyway pair** (x or y, 50/50). Nothing the agent can
observe is a function of it, nor of the undercut depth: the published cover mass is a range over the whole undercut
interval, not the instance value, and `scene.py` asserts this at scene-build time by perturbing the hidden fields and
re-reading the published surface.

## 10. Assets and licences
Own geometry (bench, tank, top plate, rebate, cover, mat, walls, floor, walkway lines) authored in `scene.py`. From the
platform image: ambientCG Metal029 (CC0, bench top); the Franka (Apache-2.0); NVIDIA Skies `carpentry_shop_01_4k.hdr`
and SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim additional
software and materials terms).

## 11. Risks
- A wedge driven into a pocket amplifies the jaw force by 1/(2 sin θ) — 19.1× at 1.5°, so on paper 9.3 N of arm push
  would lift a 17.8 N cover by friction. Measured, the amplification never gets a chance to happen: over 140 s of
  episode budget and 87 calls across six stock-finger approaches, `controls/stock_only.py` reaches a peak
  tool-on-cover load of **64.3 N**, a peak vertical friction share of **0.15 N** against the cover's 17.8 N weight,
  and raises the cover **0.001 mm** — it never leaves its rebate (centre 120.33 mm inside it), so the carry window
  never opens and four geometric predicates fail. The geometry is why — a 1.5° wedge must enter a 13.000 mm neck
  already ≥ 11.75 mm thick, leaving 0.209 mm of clearance per side, and the aperture measurement in §4 shows the
  finger does not reach the neck at all.
- A one-point hook **does** get the cover out of the rebate — measured, not argued: `controls/wrong_tool_hook.py`
  raises it **72.689 mm** above the tank and clears the first stage at t = 46.57 s. What it cannot do is finish the
  carry. The cover hangs at **31.17° median / 38.46° peak** of total tilt over a 118-sample (3.9 s) carry window, and
  the run ends with **942.11 N** against the fixtures (cap 150 N, raw peak 1140.08 N) and the cover centre still
  **106.16 mm short of clear** — only the first stage is ever reached. So the run fails six predicates, not one.
  The collision figure is the soft one: repeat runs of this control have differed by about 10 % on the 0.1 s median
  and no better, because it is set by where the arm gives up. The **attitude** is the reproducible part — the two
  Oracle runs of this gate agree to 0.001° on theirs — and the attitude is what the predicate is built on.
  `cover_carried_level` still earns its place: it catches the fault from t = 46.57 s, while the cover is up and
  hanging, and it names the mechanism, where the end-state predicates only record much later that the cover is not
  on the mat.
- **A low carry cannot slip past the window, and this took two tries.** `wrong_tool_hook` carries at the Oracle's
  transit height, so it says nothing about a hook that stays low — and the mat's top is **118 mm below** the tank's
  top plate on the public seed, so no carry ever has to rise. The first fix for that only lowered the threshold,
  from "more than 60 mm above the plate" to 20 mm, and the gate showed why that is not enough: a route can clear the
  rebate for a few samples, sink *below* the plate and cross down there tilted, and a window bounded by a rise sees
  **0 samples** of the part that matters. `checks/check_carry_window.py` case **F** is exactly that route — 109
  samples judged by the latched window, 0 by a >20 mm window and 0 by a >60 mm one. The window is now the *event*
  "the cover left its rebate", which a route out of the tank cannot avoid and, being latched, cannot leave.
  `controls/low_carry_hook.py` is the same one-point hook asked to take the cover low all the way to the mat. Judged
  across **127 samples** from t = 44.4 s, it hangs at **19.85° median / 53.07° peak** and fails, along with five
  other predicates (942 N's worse cousin, **1585.87 N** into the fixtures, and a centre still 30.96 mm inside the
  rebate footprint). It also answers the question it was built to ask: **a one-point hook cannot be taken low.**
  `cover_above_tank_mm` is the TOP-FACE rise, and a 240 mm plate hanging at θ puts its high corner 120·sin θ above
  its centre — 96 mm at 53° — so the control was asked to stay under 40 mm of rise and peaked at **99.605 mm**
  without ever getting clear of the tank. The hang angle is itself a lift. That is why the window had to stop being
  a height at all rather than merely a lower one.
- The cast ribs do two jobs at once: they rule the vacuum out and they set the depth a hook can engage. Changing the
  rib height changes both.
- The cover rests on 75 box colliders, so the scene uses the platform's `FAST_CONTACTS` path and a contact pair force
  is the total over shape pairs, not the largest single pair.
- A reader of §1 alone would file this with `lid-off-the-coolant-tank` and `lift-the-dewar-lid`, and that reading is
  fair as far as it goes: three flush lids, three vessels, one printed tool and one tool change each. What separates
  them is in §3 and §5 — their actuator is the wrist's yaw, this one's is the jaw stroke — and it has a measurable
  consequence. A T-key's crossbar is 24 mm (`lift-the-dewar-lid`) or 34 mm (`lid-off-the-coolant-tank`) across, where
  these two pockets are 160 mm apart. That is why this is the one of the three that can judge the carried lid's
  attitude at all: over 160 mm a single engagement point pitches **38.46°** (`wrong_tool_hook`, this gate), while
  two points hold the carried tilt to **0.635–7.666° across 21 seeds** — the public seed and the 20 robustness
  seeds, every one inside the 12° cap, worst margin 1.57× — and what is left is roll about the lift axis, not
  pitch across it. Over a 24–34 mm crossbar the moment arm is too short for the distinction to exist. Neither of
  those tasks judges attitude, and neither should.
- `cover_not_driven_into_fixtures` matches fixture names by substring and its list holds both `tank` and `tank_plate`,
  so the tank term also sums the tank-plate pairs. The effect is conservative (it can only raise the measured load
  against a 150 N cap), but a reader comparing the two force predicates should know they overlap.
