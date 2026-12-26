# Seat the cuvette in the spectrometer

| Field | Value |
|---|---|
| Setting / robot | Lab: an epoxy bench in a molecular-biology lab; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 inside-grip finger pair `expander`); 1 tool change |
| Hidden property | how deep the spectrometer's holder is (the seated cuvette's top 4–10 mm below the face) |
| Author | Yunbei Zhang |

## 1. Scenario
A molecular-biology lab (visual: vinyl floor, pale blue walls, wall cabinets, a reagent shelf, a centrifuge and a
pipette stand). The robot stands on a 12 mm riser plate on an epoxy bench (top z = 0.80; x −0.34…0.80, y −0.48…0.78). A
white cuvette rack (100 × 30 × 20 mm, static; four square wells 13.6 mm across, 15 mm deep, 24 mm apart) stands at
(0.42, −0.20) ± 20 / 30 mm, turned ± 10°. A quartz cuvette (12.5 × 12.5 × 45 mm, walls 1.25 mm, mouth 10 × 10 mm; mass
raised from about 6 g to 30 g and inertia to 1e-5 kg m² for solver stability; μ 0.3) stands in one of its wells (drawn
per seed), turned by a multiple of 90° ± 3° in it; its clear faces look along its local x, the frosted ones along its
local y. The clear faces are drawn as their edges only, so that one sees the blue sample through them (the renderer
draws see-through surfaces over nearer opaque ones); their colliders are whole walls. A UV-Vis spectrometer (300 × 240 ×
100 mm, static) stands at (0.53, 0.16) ± 20 / 30 mm, turned ± 10°; its beam runs along its local x. Its sample holder is
a square well 14.0 mm across (0.75 mm clear of the cuvette on each side) 75 mm from its middle toward the robot, in a
black sample port with orange beam arrows; the well's floor lies 4–10 mm deeper than a seated cuvette is tall (hidden: a
black visual floor 12 mm below the face, without a collider, lets the cameras see a seated cuvette's rim but not the
depth). The colliders round the well have a 0.3 mm contact offset, the cuvette's 0.2 mm, so no contact is generated
across the 0.75 mm gap. Tool station at (−0.02, −0.60). No declared mechanism.

## 2. Goal sentence
"Set the cuvette into the spectrometer's sample holder, all the way down, with its clear faces toward the beam."

## 3. Design intent
A part that has to go deeper than anything holding its outside can follow, without being dropped, and whose resting
depth is unknown: it must be held from inside, turned so its windows face the beam, and lowered in small guarded steps
until it stands on the floor, found by touch.

## 4. Why the stock gripper fails
The stock fingers can hold the cuvette only by its outside: their tips (18 × 15 mm, wider than the 14 mm well)
stop on the spectrometer's face with the cuvette's top still above it, more than 4 mm higher than where it ends seated,
and let go there it falls the rest of the way (`controls/stock_only.py`). Prongs 7 mm thick (`controls/wrong_tool.py`,
`expander_thick`) make a 14 mm bar when closed and stop on the cuvette's 10 mm mouth.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `expander` (PA12
finger pair: on each finger a 16 × 8 mm stem, a neck and a 6 × 3 mm prong 37 mm long, its tip chamfered; closed, the
prongs make a 6 × 6 mm bar, 2 mm clear of the mouth's walls all round (with 4 mm prongs, 1 mm clear, their tips were
kicked sideways rising out past the cuvette's rim and turned it 7°); TCP 52 mm below the carriage, 7 mm above the
tips; opened inside the cuvette they press two opposite inner walls, with about 20 N per jaw when opened to 10 mm).
One tool change, one print. Wrong designs: anything that cannot enter a 10 mm mouth closed, anything that holds the
cuvette only from outside.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `in_holder` | its centre within 2 mm of the holder's axis, its underside within 1 mm of the floor (and not 0.5 mm below it), tilt < 3° |
| `facing_the_beam` | its local x (the clear faces' normal) within 10° of the spectrometer's x, mod 180° |
| `never_let_fall` | inside the holder (underside below the face, centre within 7 mm of the axis) its descent between two 30 Hz rows never faster than 5 cm/s (the mean over 1/30 s) |
| `released` | no robot/tool contact with it (> 0.25 N; it weighs 0.29 N) in the last row |
| `still` | speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | released, still and in the holder for the last ≥ 1 s |
| `nothing_dropped` | no cuvette–floor contact > 0.25 N |
| `physics_integrity` | the cuvette dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Cuvette out of the rack (20 mm up) → cuvette in the holder → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(34000 + seed)`): the spectrometer's place (± 20 / 30 mm) and yaw (± 10°), the rack's
place (± 20 / 30 mm) and yaw (± 10°), the rack well that holds the cuvette (one of four), its turn in it (a multiple of
90° ± 3°). Hidden: how deep the holder is (the seated cuvette's top U(4, 10) mm below the face).

## 10. Assets and licences
The bench, the rack, the spectrometer and the cuvette are authored by the scene (this repository, CC-BY-4.0); the lab
backdrop is that of coverslip-off-the-slide (SimReady stool and bin from the image; Poly Haven HDRI, CC0). The Franka
Panda is the robot of the platform.

## 11. Risks
The cuvette is light and stands in tight wells; its mass and inertia are raised. The arm drifts about 0.5 mm sideways
on vertical moves: the cuvette may rub a wall of the holder on the way down (the reference re-centres on a stop).
