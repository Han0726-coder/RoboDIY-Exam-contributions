# Punch the pin with two arms

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; two Franka Panda arms side by side (fixed bases at y = ∓0.32), each with its own tool station |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `pin_punch`, right arm); 1 tool change (the left arm keeps its stock fingers) |
| Hidden property | how far down the hole the pin sits (4–7 mm; standard mode only: the privileged mode reports the pin's length, which gives it); how hard the press fit holds it (push-out force 12–20 N; the block weighs 4.7 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). Two arms stand on 12 mm riser plates on a steel fitter's bench (top z = 0.80),
facing +x, their bases at (0, ∓0.32); each has its own tool station at (−0.05, ∓0.92). In front of the left arm a
ground steel block (70 × 36 × 24 mm, 0.47 kg, μ 0.35; free) lies at (0.46, 0.14) ± 15 / 10 mm, turned ± 15°. Through
its centre runs a reamed hole 6 mm across; a hardened dowel pin (6 mm; its collider a 16-sided prism 5.94 mm across;
13–16 mm long; 15 g, heavier than a real 3–4 g pin for solver stability; μ 0.3) is pressed into it, its top 4–7 mm down
the hole and its bottom 4 mm up from the block's underside. In front of the right arm an open steel bin (130 × 110 ×
35 mm, static) stands at (0.48, −0.07) ± 15 / 10 mm.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the press fit is a breakable D6 joint between the
block and the pin at its pressed-in pose (transZ along the hole's axis limited to [0, +0.5] mm: it resists the pin
being pushed down through the block, and upwards after 0.5 mm of play; the other axes free: the hole, a ring of convex sectors 0.03 mm clear of the pin,
holds it sideways); PhysX breaks it when the push exceeds the hidden force, and the free pin drops out of the hole.

## 2. Goal sentence
"Hold the steel block over the bin and drive the dowel pin out of it into the bin; then put the block back on the
bench."

## 3. Design intent
Hold and drive: the pin can leave the block only through its underside, which the bench closes, so the block must be
held up in the air, firmly enough not to let it turn or slip under the push, while the pin is driven out with a tool
thin enough for the hole and long enough for the deepest pin, found by touch.

## 4. Why the stock gripper fails
The pin's top is 4–7 mm down a 6 mm hole and its bottom 4 mm up from the block's underside: an 18 × 15 mm fingertip,
square on or tilted, reaches at most 3 mm into the hole and stands on the block (`controls/stock_only.py`: the left arm
holds the block over the bin as the reference does, the right arm's closed fingertips are pushed down on the hole). A
punch whose rod is 7 mm across (`controls/wrong_tool.py`, `pin_punch_fat`) stands on the block round the hole. One arm
alone cannot hold the block up in its jaws and drive the pin (it can lay the block across a corner of the bin's rim).

## 5. Tool structure
Open set per arm: stock fingers T00 plus printed designs (at most 3 prints for both arms; 60 s each). Reference: right
arm T00 → `pin_punch` (PA12 flange tool: a stem 10 × 10 mm and under it a round rod 4.5 mm across and 25 mm long; TCP
(0, 0, 105) = the rod's tip); the left arm keeps T00. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `driven_out_held_up` | when the pin has first moved more than 1 mm along the hole from its seat, the block's lower face is more than 10 mm above the bench (a pin pushed loose with the block on the bench, 4 mm of free space under it, does not count) |
| `out_of_block` | at some time the pin's centre more than half its length + 1 mm beyond either face of the block along the hole's axis, or more than 6 mm off it |
| `in_bin` | at the end its centre inside the bin's walls and below their tops |
| `block_on_bench` | at the end the block's lower face within 3 mm of the bench, tilted < 5°, either way up, outside the bin |
| `released` | no robot/tool contact with the pin (> 0.1 N; it weighs 0.15 N) or the block (> 0.5 N) in the last row |
| `still` | both: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | `in_bin`, `block_on_bench`, `released` and `still` for the last ≥ 1 s |
| `nothing_dropped` | no pin– or block–floor contact > 0.5 N |
| `physics_integrity` | the pin and the block dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Block held up → pin out of the block → pin in the bin → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(56000 + seed)`): the block's place (± 15 / 10 mm) and yaw (± 15°), the bin's place
(± 15 / 10 mm). Hidden: how far down the pin's top sits U(4, 7) mm, the push-out force U(12, 20) N.

## 10. Assets and licences
The bench, the block, the pin and the bin are authored by the scene (this repository, CC-BY-4.0); the bay backdrop is
that of the bushing task (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI (CC0). The two
Franka Panda arms are the platform's (robodiy_sim.bimanual).

## 11. Risks
The press fit is a breakable joint between two free bodies (PhysX measures its constraint force each step); the pin's
mass and inertia are raised. Once free, the pin drops out by gravity: a real press-fitted pin would have to be driven
all the way through. The left arm's stock grip (70 N per jaw, μ about 0.4) must carry the push without letting the
block turn in the jaws: the reference grips 16 mm from the hole.
