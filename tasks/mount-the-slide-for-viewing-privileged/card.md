# Microscope preparation: vial, coverslip, slide and stage

| Field | Value |
|---|---|
| Setting / robot | Microscopy lab bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (40 mm suction cup `lidcup`, slide tongs `tongs`, cap puller `puller`, 12 mm suction lip `microcup`, L-shaped 22 mm suction cup `slide_cup`); 6 tool changes; `max_prints = 5` |
| Hidden property | how hard the lid sticks (27-30 N); how hard the vial's cap holds (30-45 N); how hard the stage clips press (contact stiffness 2000-5000 N/m) |
| Author | Yunbei Zhang |

## 1. Scenario
One bench. An enamel staining dish (94 x 84 x 36 mm, clamped) with a lid (100 x 90 mm, 100 g, 10 mm skirt with 2 mm of play
round the dish); in it five slides (75 x 25 x 1 mm, 20 g) on their long edges in a slotted rack, 8 mm apart; the marked one in
one of the three inner slots. A mat, a mounting jig with a 77.5 x 27.5 x 0.6 mm recess, a capped vial in a block (the geometry
of `uncap-the-crimped-vial`), a cap tray, a magazine with four coverslips (18 x 18 x 0.5 mm) 12 mm down a 20 mm square well,
and a microscope (the geometry of `slide-under-the-stage-clips`) with a stop of two pins added. The lid, slides, coverslips
and cap are free rigid bodies; all else is static.

Declared and simplified:
- `/World/Cell/Mech/LidSeal`: the stuck lid, a breakable D6 joint world -> lid that resists only lifting; it breaks above the
  hidden pull and does not come back when the lid is put on again.
- `/World/Cell/Mech/CapSnap`: the vial's cap, the same kind of joint with its rotations locked.
- The clips' springs are the compliant contact of their static tips.
- The coverslips weigh 2 g and have a raised inertia (2e-7 kg m2) for solver stability. Nothing holds a coverslip on the slide
  but friction (coefficient 0.75, a damp glass).
- The slides are drawn opaque, so that the cameras show the marks. The oil itself is not simulated.
- The tool station's opening is 250 x 200 mm (150 mm in most tasks), so that an L-shaped tool passes it.

## 2. Goal sentence
"Prepare the marked slide for viewing: take it out of the staining dish, lay a coverslip on it, put it under the microscope's
stage clips, open the oil vial, and close the dish again."

## 3. Design intent
A long chain of small, different handling problems on one bench, each with its own reason for a tool: reach between, reach
under, reach down, hold without an edge, hold gently. The lid must be off before a slide can be taken, the slide must lie flat
before a coverslip can lie on it, and the coverslip must survive the carry, the set-down and the push under the clips. The
slide comes out of the rack standing and must be laid down on the right face. The vial can be opened at any time: that step
does not depend on the others.

## 4. Why the stock gripper fails (measured)
The lid is 90 mm across its narrow side and the jaws open to 80: the open fingers stop on its top. The cap's skin is smooth
(friction 0.15): squeezed at 70 N per jaw it holds at most about 21 N, less than the cap's 30 N; two pulls left it in
place. Knocked or pushed sideways it moves by its 3 mm of play and stays on the vial. The closed fingertips stop on the magazine's rim, 21 mm above the coverslips (their working point). By geometry (not
tried, since the dish stays closed): a fingertip is 15 mm thick, the gaps between the slides 7 mm; and the hand has no room
over the slide on the stage. `controls/stock_only.py` made these measurements.

Between the printed tools, by geometry and holding force (only the small cup below was run): a 22 mm cup, near the most a 25 mm wide slide takes, holds about 23 N, less than the lid needs, and
is wider than a coverslip; the 40 mm cup is wider than a slide; the tongs hold the cap by friction only; the puller's jaws are
too thick for the gaps; the 12 mm lip's straight stem puts the hand into the microscope's head. `controls/wrong_tool.py`
(a 20 mm cup, about 19 N) loses its seal at every pull and the lid stays. The same cup does lift the lid when the lid's hold
is set to 9 or 14 N, and the 40 mm cup still lifts it at 45 N (measured).
One L-shaped tool with a 14 mm cup can take both the coverslip and the slide and would save a print.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference: T00 -> lidcup -> tongs -> puller
-> microcup -> slide_cup -> lidcup. Recovery: a seal that does not close or lets go is tried again (up to four times).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `slide_at_the_stop` | on the stage within 0.5 mm, sample up, tilt < 2°; back edge within 1 mm of both stop pins; lengthwise within 3 mm of the axis; each clip > 0.2 N |
| `coverslip_in_the_frame` | exactly one coverslip on the slide, underside within 0.3 mm, tilt < 1.5°, all corners inside the 22 mm frame |
| `spare_coverslips` | the other three in the magazine's well, within 3 mm of its middle (wherever the fourth is) |
| `cap_in_the_tray` | its middle over the tray, its lowest point below the rim |
| `lid_on_the_dish` | height within 1 mm of its seat, middle within 3 mm, tilt < 1.5° |
| `neighbours_in_the_rack` | each moved <= 3 mm and turned <= 8° |
| `slide_was_in_the_jig` | at some time flat in the recess, sample up (within 0.5 mm of its floor, tilt < 1.5°) |
| `coverslips_whole` | load on every coverslip <= 4 N (median over any 0.1 s): the push `N` of the robot and its tool, or of any one other body, whichever is largest; with a finger tool the robot's part is `F`, both jaws added up |
| `objective_untouched` | no touch of the objective |
| `nothing_dropped` | no part touches the floor |
| `released_and_still_1s` | for the last 1 s: the state predicates hold, the robot touches no part, no vacuum, every part < 1 cm/s and < 0.1 rad/s (finite differences of the poses) |
| `physics_integrity` | parts dynamic with gravity; every joint on a part declared |

A touch counts from 0.5 N, or from the own weight of a lighter part in it.

## 8. Stages
1. `lid off the dish`. 2. `slide in the jig`. 3. `cap in the tray`. 4. `coverslip on the slide` (inside the frame).
5. `slide on the stage`. 6. `slide under the clips at the stop`. 7. `lid back on the dish`. 8. `done`: every predicate holds.
They count in this order: a cap in the tray is not counted as long as the slide has not lain in the jig.

## 9. What varies between seeds
From rng 131000 + seed: the places of the dish (±8 mm, ±4°), mat (±6 mm), jig (±8 mm, ±5°), vial (±10 mm), tray (±10 mm),
magazine (±10 mm, ±12°) and microscope (±12 mm); the marked slide's slot (one of the inner three); every slide's facing and label
end; the stack's height (4-10 mm); the hidden lid pull, cap pull and clip stiffness.

## 10. Assets and licences
Own geometry, authored in `scene.py`. From the platform image: the Franka model, the NVIDIA sky `surgery_4k.hdr` and the SimReady
props `stool_a01` and `trashcan_a02` (visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The modeled vacuum is a rigid joint: a cup that presses on a stiffly supported part while it seals, or moves on down afterwards,
  breaks its seal at once, and `vacuum_holding` shows it only after 4 mm (the instruction says so). Measured with a 10 mm cup on
  the slide in the jig: a push of 1.4 N was enough. With the vacuum switched on after a guarded stop (which backs off 0.5 mm), or
  with the hand at rest 0.7 mm above the part, it held every time.
- The arm does not follow steps below about 0.2 mm and then jumps: pressed onto the slide in such steps the coverslip took up to
  4 N. Let go a few tenths of a millimetre above the slide, it takes almost none.
- Carried in many short moves the coverslip creeps on the slide (about 3 mm with an earlier, lower friction); in one smooth move
  it moved by about 0.4 mm at most (one test on the public seed).
- Seated under the clips the slide is tilted by 0.6-1.1° (limit 2°).
- The reference needs about 620 s of the 1800 s of simulated time.
