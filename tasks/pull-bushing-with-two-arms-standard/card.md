# Pull the bushing with two arms

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; two Franka Panda arms side by side (fixed bases at y = ∓0.32), each with its own tool station |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 inside-grip finger pair `expander`, right arm); 1 tool change (the left arm keeps its stock fingers) |
| Hidden property | how hard the press fit holds the bushing (pull-out force 30–45 N; the hub weighs 4.4 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). Two Franka arms facing +x stand on 12 mm riser plates on a steel fitter's bench
(top z = 0.80; x −0.34…0.80, y −0.78…0.78; a bench vice at the far corner, visual), bases (0, ∓0.32, 0.812); their
tool stations at (−0.05, ∓0.92), beyond the bench's ends. A turned aluminium hub (60 mm across, 56 mm tall, 0.45 kg, μ
0.4; a free body: a convex 24-gon base under the bore and two rings of 24 convex sectors around it, the inner one the
bore's wall with friction 0.05, min-combined) stands loose at (0.50, 0.00) ± 15 / 20 mm, its axis vertical. In the
middle of its top face is a blind bore 22.6 mm across; a bronze bushing (22 mm outside, 12 mm inside, 16–22 mm long,
8.8 g/cm³; inertia raised to 1e-5 kg m² for solver stability; μ 0.5) stands on the bore's floor, its top flush
with the face. A blue parts tray (140 × 100 × 25 mm, static) stands at (0.40, −0.26) ± 20 mm, turned ± 10°.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the press fit is a D6 joint (hub → bushing). Along
the hub's axis it is a stiff spring (0.02 mm per newton) toward the pressed-in place with a hard stop 1.5 mm above it; the
other axes are free: the bore, a ring of convex sectors 0.3 mm clear of the bushing and nearly frictionless (0.05,
min-combined), holds it sideways, and its floor carries it. The spring's stretch is the pull on the fit. The scene
switches the joint off once the pull has stayed above the hidden force, always more than the hub's weight, for 0.1 s with
the bushing's whole underside clear of the bore's floor. So a steady straight pull frees it, and a push, a jerk or
levering it askew does not. (Earlier versions let PhysX break the joint: any press or jerk with one arm could then knock
the bushing loose with the hub still on the bench.)

## 2. Goal sentence
"Pull the bronze bushing out of the loose aluminium hub and stand it upright in the parts tray; the hub stays on the bench."

## 3. Design intent
Two needs that one arm cannot meet at once. The flush bushing can be held only from inside its 12 mm hole (a tool thin
enough to enter it closed, gripping outward when the jaws open), and the loose hub must be held down while it is pulled:
the press fit holds harder than the hub weighs, so a pull on the bushing alone lifts the whole hub. One arm holds, the
other pulls, and the two hands share the space over a 60 mm part.

## 4. Why the stock gripper fails
The bushing's top is flush with the hub's face: open fingers lowered either side of it meet the face and close on nothing,
and closed, the stock fingertips (30 mm thick together, 18 mm wide) do not enter the 12 mm hole (`controls/stock_only.py`: the
left arm holds the hub as in the reference, the right arm's stock fingers pinch at the flush bushing). One arm with the
right tool is not enough either (`controls/wrong_tool.py`: the right arm alone with the reference's expander): the hub
comes up off the bench with the bushing (59 mm), which stays in it: `hub_on_bench` and `out_of_hub` fail.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode for both arms together (60 s each).
Reference: right arm T00 → `expander` (PA12 finger pair: on each finger a 16 × 8 mm stem, a neck and a 6 × 4 mm prong
37 mm long, its tip chamfered; closed, the prongs make an 8 × 6 mm bar; TCP 52 mm below the carriage, 7 mm above the
tips; opened inside the bushing they press its inner wall with 70 N per jaw). The left arm keeps T00: tilted 70°, its
jaws (open to 80 mm) take the hub's 60 mm body and squeeze it with 70 N each (hub μ 0.4, pads 0.5, the smaller counts: about 56 N of hold,
more than the pull minus the hub's weight). One tool change, one print. Wrong designs: anything that cannot enter a
12 mm hole closed, anything that grips only from outside; any plan that pulls without holding the hub.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `out_of_hub` | the bushing's underside at least 1 mm above the hub's top face (along the hub's axis) at some time |
| `in_tray` | either way up: its axis within 15° of vertical, its centre inside the tray's walls, its lower end within 3 mm of the tray's floor |
| `hub_on_bench` | the hub's underside never more than 3 mm above the bench top; at the end it is tilted less than 5° |
| `released` | no contact of either arm or tool with the bushing or the hub in the last row (a touch counts from 0.5 N, on the bushing from its own weight, 0.37–0.51 N, if that is less) |
| `still` | both parts: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | released, still and in the tray for the last ≥ 1 s |
| `nothing_dropped` | no bushing–floor or hub–floor contact > 0.5 N |
| `physics_integrity` | both parts dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Bushing out of the hub → bushing in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(33000 + seed)`): the hub's place (± 15 / 20 mm) and its turn about its axis (visual
only), the bushing's length U(16, 22) mm, the tray's place (± 20 mm) and yaw (± 10°). Hidden: the pull-out force
U(30, 45) N.

## 10. Assets and licences
The bench, the hub, the bushing and the tray are authored by the scene (this repository, CC-BY-4.0); the bay backdrop
is that of bushing-out-of-the-bore (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI (CC0).
The Franka Panda arms are the robots of the platform (robodiy_sim.bimanual).

## 11. Risks
The press fit is a spring joint between two free bodies, switched off by the scene; the bushing's inertia is raised. The
left grip holds the hub by friction only (about 56 N against a net pull of at most 41 N). In 509 random presses and jerks
with one arm (up to 12 mm too deep, off-centre and tilted; pull-out forces 30.0 to 44.7 N) the bushing never came loose.
