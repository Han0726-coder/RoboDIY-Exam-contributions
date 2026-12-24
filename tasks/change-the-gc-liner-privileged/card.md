# Gas chromatograph inlet: septum, ring nut and glass liner

| Field | Value |
|---|---|
| Setting / robot | Lab: a bench in an analysis laboratory with a gas chromatograph let into it; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (thin spanner plates, septum claws, two-lug spanner, liner tongs, press foot); 8 tool changes, three of them change-backs; `max_prints = 5` |
| Hidden property | the break torque of the septum nut (0.30–0.42 N·m) and of the ring nut (0.70–1.10 N·m); how hard the old septum sticks (3–8 N); how hard the seal ring grips the old liner (4–10 N) and the new one (4–8 N); how deep the bottom seal lies (a liner that is home ends 3–5 mm below the bore's mouth) |
| Author | Yunbei Zhang |

## 1. Scenario
An analysis laboratory (visual: vinyl floor, pale walls, cabinets, a reagent shelf). The robot stands on a 12 mm riser plate on an
epoxy bench (top z = 0.80). The instrument is let into the bench: its deck plate (200 × 200 mm) stands 10 mm above the bench top.
Heights below are in mm from the deck's face, downwards:
- the well: Ø 41 mm down to a step at 29, below it the ring nut's nest, Ø 35.2 mm (mouth chamfered 1.2 mm), floor at 40;
- the septum nut (45 g, polished steel, μ 0.15): a hexagon 25 mm across flats (28.9 across corners), 8 mm tall, on a round flange
  Ø 32 × 2 mm; its top at 20;
- the old septum (Ø 12 × 3 mm, 5 g, rubber, a needle hole drawn in its middle) in a seat Ø 16 × 3.5 mm in the ring nut's collar;
- the ring nut (60 g, oily brass, μ 0.20): a round body Ø 34 × 10 mm with a threaded collar Ø 19 × 6 mm on top and a hollow Ø 10 mm
  underneath for the liner's end; in its top face two blind slots, 11.5–15 mm from the axis, 20° wide, 4 mm deep;
- the old liner (glass, Ø 6.5 × 75 mm, μ 0.80, 30 g: about six times a real one, for the solver), 7.5–8.5 mm of it standing out of a
  bore Ø 7.1 mm in the nest's floor (mouth chamfered 1.5 mm). The top 12 mm of a liner are a real tube (Ø 4 mm inside), below that it
  is solid in the collision model (drawn as a plug of quartz wool);
- the bottom seal, a static compliant contact (4·10⁴ N/m), 78–80 mm below the bore's mouth.
Beside the inlet: a rack with three liners in a row, 10.5 mm apart (4 mm between them), 40 mm of each standing out: the new one with the
blue band in the middle, a red and a yellow one beside it; a beaker (Ø 54 mm inside, 60 mm high) on a red coaster; a bin (80 × 70 mm,
30 mm high); a dish with the new septum on a 3 mm pedestal; a mat (180 × 110 mm). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Threads (`Thread_*`, `On_*`): for each nut a spindle without colliders, the link of a fixed-base articulation, on a revolute joint with
  a Coulomb friction torque (saturated velocity-0 drive: the hidden break torque up to 10°, 40 % of it after) and a stop at the
  seat. The nut is a free body, held to its spindle by a fixed joint while it is on the thread. The joint is switched off when the nut
  has turned 540° open; a new one is made when the nut, lifted at least 3 mm off in between, stands on its seat again (within 0.3 mm of
  its height and 0.9 mm of the axis, leaning less than 1.5°). The nuts do not rise on their threads.
- Septum (`SeptumStick`): a fixed joint world → old septum, switched off when the robot pulls it up with the hidden force (mean over
  1/30 s).
- Seal ring (`Seal_*`): Coulomb friction along the bore, made by a D6 joint world → liner with all axes free and a saturated velocity-0
  drive capped at the hidden force. It exists only while the lower end of that liner is within 15 mm of the bottom seal.

**Measured, not simulated:** the robot's load on the old and the new liner, from its contact impulses (normal and friction): the squeeze
(over all horizontal directions, the largest load that two opposite sides put against each other), the sum sideways, the sum
along the axis. The glass does not break in the simulator; the verifier judges the loads.

## 2. Goal sentence
"Change the septum and the glass liner of the gas chromatograph's inlet: take out the old ones, push the liner with the blue band home
on its seal, and close the inlet again with the new septum in it."

## 3. Design intent
A routine service job as a chain in which every part physically covers the next: the septum nut's flange covers the ring nut's slots and
its cap the septum; the ring nut covers the liner; the new liner must be home before the ring nut goes back. Five access problems in
one narrow well (6 mm of room round a hexagon, a 2 mm gap round a disc, two slots, a slim tube's end in a nest, a bore narrower than any
gripper) need five tools. The glass sets a scale for the forces: a grip strong enough for the seal ring and weak enough for the tube.

## 4. Why the stock gripper fails
Opened round the 25 mm hexagon, the 9 mm thick and 26 mm wide fingertips do not fit into the 41 mm well: in `controls/stock_only.py` they
stand on the deck, 19.4 mm above the nut, at three wrist angles. Closed, they go into the well but jam in it
4–5 mm above the nut; turned there they did not move it, and closed fingers could not grip it anyway. Everything else lies under that nut. Further down (from the sizes, not simulated): the tips are
thicker than the 2 mm gap round the septum and wider than the slots, and they do not go below the well's step, while the old liner's
end stays 2 mm or more below it. They can take the new liner from the rack across the row, just past its neighbours.
`controls/wrong_tool.py` uses spanner plates with an ordinary 9 mm wall: they stand on the deck.

The printed tools do not replace each other (seed 11): the liner tongs and the septum claws, opened round the septum nut, stop on the
deck; the lug spanner reaches the nut but slips on it (0° of 50°); the spanner plates slip on the ring nut's collar (0° of 50°) and, shut,
leave an 8 mm gap round the liner. The rest is geometry: the tongs' shut blades are 16 × 9 mm and do not follow the liner's end into its
Ø 7.1 mm bore; only the claws are thinner than the gap round the septum; only the lugs fit the slots.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference sequence: T00 → spanner plates → septum
claws → lug spanner → liner tongs → press foot → lug spanner → septum claws → spanner plates.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `new_liner_home` | lower end within 0.5 mm of the seal's height, 0.6 mm of the bore's axis, leaning at most 1° |
| `ring_nut_tight`, `septum_nut_tight` | was 540° open; its thread holds it again, at most 20° from its stop, within 0.5 mm of its seat |
| `new_septum_seated` | underside within 0.4 mm of the seat's floor, inside the seat, leaning at most 3° (either side up) |
| `old_septum_in_bin` | inside the bin's walls, below its rim |
| `old_liner_in_beaker` | its middle and its lower end inside the walls, its middle not above the rim |
| `old_liner_set_down` | at the robot's last contact its lowest point at most 15 mm above the beaker's floor |
| `glass_whole` | on the old and the new liner: squeeze at most 25 N, sideways at most 15 N, down at most 80 N, each a mean over any 0.1 s |
| `new_liner_never_fell` | never faster than 0.4 m/s |
| `other_liners_untouched` | the red and the yellow liner: no robot contact above 0.5 N, moved at most 2 mm |
| `released_and_still_1s` | for the last ≥ 1 s the placing conditions hold, no robot contact (> 5 mN) with a part, both nuts, the new septum and the new liner slower than 1 cm/s and 0.1 rad/s |
| `nothing_dropped` | no contact of a part with the floor above 0.5 N |
| `physics_integrity` | every part dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Septum nut off (out of the well) → old septum in the bin → ring nut off → old liner in the beaker → new liner in the bore (55 mm deep) → new
liner home → ring nut tight → new septum in its seat → septum nut tight → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(99000 + seed)`): the inlet (0.500, 0.020) ± 12 / 15 mm; the septum nut's angle (0–60°) and the ring nut's
(± 90°); the rack (0.410, 0.250) ± 12 mm, turned ± 20°; on which side the red liner stands; the beaker (0.560, 0.245) ± 12 mm; the bin
(0.325, −0.270), the dish (0.350, −0.130) and the mat (0.535, −0.225), each ± 10 mm; how far the old liner stands out (7.5–8.5 mm).
Hidden: the values in the table at the top. Public seed 11.

## 10. Assets and licences
The bench, the inlet and every part are authored by the scene (this repository, CC-BY-4.0). The room is that of the other
molecular-biology lab tasks (SimReady stool and bin, NVIDIA sky HDRI, from the platform image). The Franka Panda is the robot of the platform.

## 11. Risks
- Seal ring and threads are friction drives, not contact pressure or a helix.
- A nut clamped hard between two rigid plates on more than two of its faces was unstable in the solver (the jaws jumped off, or one half
  kept hold of the nut); clamped on two flats it is steady. A design with a closed hexagon turns the nut without clamping it.
- The arm goes on pushing while it settles after a step: a step of 0.5 mm against the bottom seal gave up to 47 N, 0.25 mm up to 26 N.
- Printed tools are rigid in the simulator; a real 1.3 mm claw or 3.5 mm plate would bend.
