# Drill jig changeover: bushing, shim, clamp and pin

| Field | Value |
|---|---|
| Setting / robot | Industrial tool room, setup bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×6 (13 mm socket `csock`, inside-grip finger pair `expander`, punch `presshead`, shim pusher `blade`, thin finger pair `prongs`, setting gauge `gauge`); 7 tool changes, with a change-back; `max_prints = 6` |
| Hidden property | clamp bolt thread hand and friction torque 1.6–3.0 N·m; force that frees the worn bushing 12–20 N; press-in shoes 48–64 N each; counterbore depth 20–26 mm; slot width 2.9–3.2 mm; slot pad preload 14–20 N; pin shoe preload 12–18 N |
| Author | Yunbei Zhang |

## 1. Scenario
A tooling plate (400 × 420 × 30 mm, top z = 0.89) on a setup bench carries a drill jig, all static:
- a clamp boss (Ø 52 mm, rim 75 mm above the plate) at (0.60, −0.05) ± 8 / 6 mm with a Ø 28 mm pocket 55–65 mm deep; at
  its bottom the clamp bolt (13 mm hex, 5.5 mm head on a washer, μ 0.4), seen through a window in the boss wall; draw bars
  run to the locator block and to the bushing boss;
- a bushing boss (Ø 60 mm, 66 mm high) at (0.46, 0.20) ± 12 / 8 mm: a Ø 23.8 mm guide well 32–35 mm deep, a small tapered
  step, below it a Ø 23.1 mm bore with four spring shoes and a shoulder over a Ø 17 mm hole;
- a locator block at (0.47, −0.075) ± 12 / 10 mm with a 2.9–3.2 mm slot, 30 mm deep, and a spring pressure pad;
- a pin boss at (0.585, 0.105) ± 12 / 10 mm: a Ø 24 mm counterbore 20–26 mm deep over a Ø 8.2 mm bore with a spring shoe.

Parts (dynamic): the worn bushing (dark steel tube, OD 22.0, ID 18.8, 20–24 mm long, about 17 g) in its bore; the new
bushing (OD 22.6, same bore and length, about 21 g) in a blue ring; the ground shim (50 × 2.5 × 26 mm, 25.5 g) in a slotted
stand; the locating pin (Ø 8 × 50 mm, 19.7 g) in a stand, in a Ø 16 mm well 20 mm deep, its top level with the stand's
top. The bushings' inertia is raised to 1e-5 kg m² for solver stability. A red scrap bin (120 × 100 × 50 mm, static) stands
on the bench. The tool station (assumed tool-change and print service) is a cabinet beside the bench.

**Declared mechanisms** (listed in `DECLARED_JOINTS`):
- Clamp bolt thread (`/World/Cell/Mech/Clamp`): a revolute joint with a Coulomb friction torque and a one-sided stop at the
  seat; the thread hand is hidden; no axial travel. Loosened 360° or more the clamp is open; back within 30° of the seat it
  is closed. The switches are logged as events (`clamp_released`, `clamp_engaged`).
- Slot pad (`/World/Cell/Mech/Pad`): prismatic, spring preload 14–20 N, stiff around its stop. While the clamp is closed the
  same drive holds it stiffly (2 MN/m, 4 kN cap): at the start 1.5 mm past its free stop, so a shim lands on its flat top;
  after closing, where it is.
- Bushing shoes (`/World/Cell/Mech/BushShoe0`–`3`): radial prismatic joints with a spring drive (protrusion 0.4 mm, 15°
  lead-in, 20 kN/m, preload 48–64 N each, μ 0.3): the press fit of the new bushing. The worn one passes between them.
- Bushing hold (`/World/Cell/Mech/BushHold`), the only joints on a part: `press_fit`, a breakable D6 joint world → worn
  bushing that resists only lifting (the gummed-in fit; it breaks at the hidden 12–20 N), and `clamp_0`, `clamp_1`, …, the
  clamp's grip: a fixed joint world → the bushing in the bore, there only while the clamp is closed, made where the bushing
  is at that moment.
- Pin shoe (`/World/Cell/Mech/Plunger`): prismatic, preload 12–18 N, in the bore wall 7–19 mm below the bore's mouth.

## 2. Goal sentence
"Change over the drill jig: open the clamp bolt at the bottom of its pocket, pull the worn drill bushing out of its bore and
drop it into the scrap bin, press the new bushing down onto its shoulder, push the ground shim down to the floor of its slot,
tighten the clamp bolt back to its seat, and set the locating pin so that it stands 12 mm above the floor of its counterbore."

## 3. Design intent
A long dependent chain with one fastener in the middle of it: nothing under the clamp can be changed before its bolt has
been found to turn and opened, and it must be closed with both new parts in place. Every step has its own access problem
(a deep pocket, a hole to grip from inside, a thin rim at the bottom of a well, a 3 mm slot, a pin in a narrow well, a
height set by the tool), so one gripper shape does not do. The order bushing / shim is free; both lie between opening and
closing the clamp.

## 4. Why the stock gripper fails (measured)
Closed, the stock fingertips are 26 × 18 mm: they stop on the rim of the Ø 28 mm pocket (31.6 mm across their corners), on
the mouth of the Ø 23.8 mm well and on the counterbore; opened, there is no edge to grip on the worn bushing or on the pin
(its top is level with its stand). A shim pushed into the slot stops on the locked pad. `controls/stock_only.py` tries all
of this and changes nothing that counts (86 s simulated on the public scene, no stage done).
`controls/wrong_tool.py` opens the clamp as the reference does, then goes for the worn bushing with an expander whose
prongs are 10 mm thick: closed they are 20 mm across, pass the well and stop on the bushing's rim (its hole is 18.8 mm).

Why each printed tool: the socket (OD 24 mm) does not enter the well, and nothing else turns the hex; the pin prongs (30 mm
long) do not reach into the bushing at the bottom of the 32–35 mm well; the expander's grip (about 40 N of friction) is
below the press-in force of the shoes, and its 4 mm prongs do not fit between the pin and its 16 mm well; the gauge passes
through the bushing's hole instead of pressing it; only the blade is thinner than the slot. A designer may merge some of
them (a longer blade behind the expander, a press face on another tool).

## 5. Tool structure
Open set: stock fingers T00 plus at most 6 printed designs per episode (`max_prints = 6`, 60 s each). Reference sequence:
T00 (the shim into the mouth of its slot) → csock → expander → presshead → blade → csock → prongs → gauge: seven tool
changes, one change-back. Recovery: a slipped bushing or a tilted grip is gripped again, a press is repeated until the
bushing is down, a pin that jams on the bore's mouth is lifted and tried 0.2 mm aside.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `clamp_opened` | the clamp bolt loosened ≥ 360° (in its own direction) at some time |
| `worn_bushing_in_bin` | the worn bushing's centre inside the bin's walls and below its rim |
| `new_bushing_seated` | underside within ±0.3 mm of the shoulder, axis within 0.5 mm of the bore's axis, tilt < 1.5° |
| `shim_seated` | lowest point 0.6 mm above to 1.0 mm below the slot floor, all corners inside the slot, tilt < 3° |
| `clamp_closed` | at the end the bolt is within 30° of its seat, and the clamp last closed with the shim and the new bushing seated |
| `pin_set` | top face 12.0 ± 0.3 mm above the counterbore floor, axis within 0.3 mm, tilt < 2° |
| `clamp_pocket_undamaged` | robot/tool ↔ clamp boss contact force ≤ 300 N as the median over every 0.1 s window |
| `released` | no robot/tool contact with a part or the clamp bolt, no vacuum hold, in the last row |
| `still` | every part: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.5 N, none below the bench top − 50 mm |
| `physics_integrity` | all parts dynamic with gravity; every joint on a part declared |

## 8. Stages
1. `clamp bolt opened`: the bolt loosened ≥ 360°.
2. `worn bushing in the scrap bin`: the `worn_bushing_in_bin` condition.
3. `new bushing seated`: the `new_bushing_seated` condition.
4. `shim seated`: the `shim_seated` condition.
5. `clamp closed`: the `clamp_closed` condition.
6. `pin set to height`: the `pin_set` condition.
7. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` draws everything from rng(41000 + seed): the places of the locator block, the bosses, the stands and the bin
(± 6 to 15 mm), the shim's yaw (± 8°) and the bin's (± 8°), the bushing length 20–24 mm, the guide well depth 32–35 mm, the
clamp pocket depth 55–65 mm and the hex yaw; hidden: the thread hand (right or left), the friction torque 1.6–3.0 N·m, the
force that frees the worn bushing 12–20 N, the shoe preloads, the slot width 2.9–3.2 mm and the counterbore depth 20–26 mm.
Public seed 11 (a left-hand bolt); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (bench, plate, locator, bosses, clamp, draw bars, bolt, springs, stands, bin, parts, CNC machine, trolley, room)
authored in `scene.py`. From the platform image: ambientCG Metal009 (CC0); the platform's procedural `wall_paint.png`; the
RoboDojo Franka (Apache-2.0); NVIDIA Skies `ZetoCG_com_WarehouseInterior2b.hdr` and SimReady props
`industrialsteelshelving_a08`, `tote_b02`, `steeldrum_a03` (visual only; NVIDIA Isaac Sim additional software and materials
terms).

## 11. Risks
- The bushings are light (17–23 g): pressed hard against the shoulder they chatter, and a force-guarded press may stop
  early on a single contact step of several hundred newtons. Pressing again seats them; no predicate limits this force.
- PhysX cooks a convex hull down to 64 vertices, flattens shallow edges and thickens hulls under 1 mm, and a sliding part
  catches on the seams of stacked colliders (all measured here): the pin is two hulls of 60 vertices, the bushings 24
  sectors with flat outer faces, the shoes single hulls with a deep lead-in, the bore walls seamless strips.
- The spring forces are those of the drives, but the light parts sink 0.1–0.2 mm into the shoes before these give way.
- An expander opened far past the bushing's wall saturates both jaw drives; nothing then centres the bushing in the hand
  along the jaw axis (it drifted 5 mm, measured), and closing the prongs can tip it. The part is not lost by this.
