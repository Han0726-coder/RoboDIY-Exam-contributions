# Slide under the stage clips

| Field | Value |
|---|---|
| Setting / robot | Lab: molecular-biology lab bench; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A suction cup on a long side arm, `slide_cup`); 1 tool change |
| Hidden property | how hard the stage clips press (their springy tips' stiffness, 2–5 N/mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The lab of the cryo-box task (bench top z = 0.80, the robot on a riser plate at the origin, its tool station at (−0.02,
−0.60)). A slide tray (static, 60 × 110 × 6.5 mm, a recess of 34 × 78 mm, 1 mm deep) at (0.38, −0.22) ± 10 mm; in it a
glass slide (a rigid body, 75 × 25 × 1 mm, 20 g, μ 0.3, sealable), its length along y, turned up to ± 5°, its frosted
label (the last 20 mm of its x) toward +y or −y (by seed); a cover glass 22 mm square and a stained sample in its
middle (visual). An upright microscope (static colliders: base, pillar, stage, stage arm, condenser, head, nosepiece,
objective; eyepieces and knobs visual) with its optical axis at (0.52, 0.00) ± 12 / 15 mm: the stage 140 × 140 × 10 mm,
its top 115 mm above the bench (one box, no hole: the aperture is visual); the objective (radius 13 mm) from 16 to 65
mm above the stage; the nosepiece (radius 40 mm, 10 mm behind the axis) from 65 to 85 mm; the head from 45 mm in front
of the axis to 105 mm behind it, 35 mm to either side, 85 to 140 mm above the stage; the pillar 85–125 mm behind it.
Two stage clips (static, 6 mm wide, 1 mm thick, steel) at 28 mm on either side of the axis: a curled front from 4 mm in
front of the axis (its underside 2.5 mm above the stage) to 4 mm behind it, a flat part to 30 mm behind it with its
underside 0.5 mm above the stage, rising to a post 36 mm behind it. Their material's contact is compliant: a slide 1 mm
thick goes 0.5 mm into a clip, which pushes back with the hidden stiffness (2–5 N/mm at each contact point: a clip's
measured push on the slide is about 8–20 N, and it presses the slide about 0.2 mm into the stage). No declared
mechanisms.

## 2. Goal sentence
"Put the slide on the microscope's stage under its two clips, its sample under the objective."

## 3. Design intent
Every microscopy session starts with it: a slide is thin, glass and flat, so it is lifted by suction, not pinched; the
stage's middle lies under the nosepiece and the head, where no hand fits, so the cup reaches in on a low arm from the
side; and the slide goes in under the spring clips by being pushed along the stage, felt against their springs, and
must end with its sample on the optical axis without touching the objective.

## 4. Why the stock gripper fails
The slide is 1 mm thick and lies in a recess 1 mm deep: its top is level with the rim, and the gap round it (less than
8 mm at its long sides, less than 3 mm at its ends) is too narrow for a fingertip 18 × 15 mm. The stock fingertips rest on the
rim and find no edge to pinch, nor to push. `controls/stock_only.py` (a gentle pinch across the slide's middle, one
across its end with the hand tilted by 55°, then the closed tips push toward the microscope): the slide stays in its
tray, 110 mm below the stage. A cup on a straight stem (`controls/wrong_tool.py`, `straight_cup`) lifts the slide, but
over the stage the hand right above it meets the head (and its stem the nosepiece): the slide does not get under the
clips.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `slide_cup`
(TPU95A flange tool: a 12 mm stem, 40 mm to the −x side of the hand's axis, down to 150 mm below the hand, a horizontal
arm 110 mm along the tool's −y, 12 mm wide and 6 mm thick, and at its end a suction cup whose 22 mm lip faces down 160
mm below the hand; TCP (−40, −110, 160) = the lip's centre; the vacuum holds about 23 N). The arm lies along y because
the station lets a tool reach only 72 mm along x; the hand, 200 mm long that way, then passes above the head. One tool
change, one print. The same cup's side pushes the slide in under the clips. Wrong designs: a straight stem (the hand
meets the head), a lip wider than the slide (no seal), an arm too low (it rides on the clips), or a stem too short for
the hand to stay above the head.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `sample_under_objective` | the slide's middle within 2 mm of the optical axis (x and y), its underside within 0.5 mm of the stage, tilt < 2° from lying flat with the cover glass up, in the last row |
| `under_both_clips` | each clip pushes on the slide with more than 0.2 N, in the last row |
| `objective_untouched` | no contact with the objective of 0.5 N or more, ever |
| `released_and_still_1s` | both for the last ≥ 1 s, no robot/tool contact with the slide of 0.15 N or more, the slide still (< 1 cm/s, < 0.1 rad/s, from its poses 1/30 s apart) |
| `nothing_dropped` | no slide–bench or slide–floor contact of 0.15 N or more (the slide weighs 0.2 N) |
| `physics_integrity` | the slide dynamic with gravity at the end; no joint on it; no suction joint left on |

## 8. Stages
slide lifted (10 mm above its tray) → slide on the stage → slide under the clips (both pressing) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(89000 + seed)`): the optical axis (± 12 mm in x, ± 15 mm in y; the microscope with
it), the tray's place (± 10 mm), which end of the slide bears the label (half and half) and its turn (± 5°); hidden:
the clips' stiffness, U(2000, 5000) N/m.

## 10. Assets and licences
The microscope, the clips, the tray and the slide are authored by the scene (this repository, CC-BY-4.0); the lab is
that of the cryo-box task (SimReady stool and bin from the image; the indoor HDRI of the platform's sky set). The
Franka Panda arm is the robot of the platform.

## 11. Risks
The clips' springs are compliant contacts, not hinged parts: they do not rise visibly; the slide goes 0.5 mm into their
tips. The arm passes 10 mm above the slide and 5 mm beside the objective; the cup's body stays below the objective's
tip. The cup lets go before the push; its side pushes the slide's 1 mm front edge in the middle, so that it goes in
straight. While pushing, the hand's lower face is 20 mm above the head. The clips press on the slide's back edge and
tilt it by 0.4 to 1.1° in a correct place (limit 2°; a slide lying on top of a clip is at about 3.4°). The vacuum goes on
after the cup touches the slide: on during the descent, it took the slide in mid-step and the seal let go at once on
some seeds (the program retries up to 3 times). The clips press the slide about 0.2 mm into the stage, inside the 0.5
mm tolerance.
