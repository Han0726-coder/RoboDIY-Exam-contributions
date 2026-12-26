# Pressure cooker lid: sieve cap, blocked vent and sealing ring

| Field | Value |
|---|---|
| Setting / robot | Kitchen counter; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (cap claw `claw`, vent pin `punch`, nut key `key`, ring lifter `lifter`, ring press `pressring`); 8 tool changes, with change-backs |
| Hidden property | cap pull-off force 40–60 N and click force 12–20 N; nut friction torque 0.6–1.1 N·m; worn ring's sticking 9–16 N; the new ring's springs, 5–8 N at each of six places; pea 13.5–16.5 mm down the vent, wedged with 8–15 N |
| Author | Yunbei Zhang |

## 1. Scenario
The lid of a pressure cooker lies upside down in a stand on the counter (top z = 0.80), fixed, its inside face at z = 0.885, with a rim
35 mm high (inner Ø 180 mm) all round. On it, in the lid's frame (origin on its axis): the vent (a 7 mm hole through a brass boss Ø 29 mm,
9.5 mm high, and the 16 mm thick lid) at x = +30 mm; the safety valve (a post Ø 14 × 25 mm); a stud Ø 6 mm at x = −42 mm; the groove
(r 65.6–75.4 mm, 6 mm deep, 1 mm chamfers) with two gaps in its outer wall at ±90° (19.7 mm wide, out to r 87 mm, 11 mm deep) and a
Ø 5 mm pin in its outer wall at 0°.
- Sieve cap: steel, Ø 36 × 8 mm, 60 g, μ 0.15; its lower edge 3 mm above the lid; it surrounds the vent's boss.
- Clamp plate: 60 × 32 × 4 mm, 150 g, with a collar (inner Ø 26, outer Ø 30, 14 mm high) round a captive 13 mm hex nut (7 mm high, 30 g).
  It reaches over the ring to the rim.
- Rings: 150 mm across, 9 mm wide, 4 mm thick, 50 g, μ 0.9, 41 convex segments, a notch 8.4 mm wide in the outside. Seated, the top is
  2 mm below the groove's edge. The new ring lies on a round holder (Ø 135 mm, 30 mm high) with a centring hub.
- Pea: a ball of Ø 6.8 mm (15 g, see the risks). Drip tray (Ø 110 mm) under the vent; bin (inner 210 × 210 mm, 45 mm walls); a mat with a
  cork (Ø 25 × 13 mm).
The rings are rigid bodies (their colliders are 0.2 mm smaller all round, with a rest offset of 0.2 mm: they touch where the visible ring is).

**Declared mechanisms** (`DECLARED_JOINTS`: everything under `/World/Cell/Mech/`):
- `Crimp`, `Crimp_<n>`: the sieve cap's clip, a breakable D6 joint world → cap that only resists a pull up. PhysX breaks it above the hidden
  force; a new one is made when the cap has been pressed onto its seat (event `cap_clicked`).
- `CapDetent_<n>`: made when the loose cap lies on the vent (within 5 mm, straight, cocked or already flat): a D6 joint with only a lower limit, which holds the cap 1.2 mm above its
  seat until it is pushed down with more than the hidden click force; then PhysX breaks it.
- `Stick`: the worn ring sticks in its groove: a breakable D6 joint that only resists a pull up.
- `Spring_<n>_<k>`: the new ring's springiness (its body is rigid). When it lies in the groove's mouth, six D6 joints world → ring, 60°
  apart, each with a linear spring along z, push it up to 1.6 mm above its seat; pressed down to the seat, each pushes back with its hidden
  force. They are switched off (event `ring_home`) when at one moment (any physics step) the ring is down to 0.5 mm or less at all six places and a tool is on
  its top in the sixth of the circle (± 30°) round each of them; either face of the ring may be up. This rule stands for a soft ring, which goes down only where it is pressed; a rigid body alone would
  let one or two points seat it. If the ring is taken away again, the springs are switched off, and made anew at the next approach.
- `PeaWedge`: a breakable D6 joint that only resists a push down on the pea.
- `PlateArt/NutTurn`: plate and nut are one free articulation; the nut turns on a revolute joint with a Coulomb friction torque (a saturated
  damping drive; hidden on the thread, 0.005 N·m off it) and, on the thread, a one-sided stop at its seat. The nut ignores contact with the stud.
- `PlateClamp_<n>`: while the nut is on the thread, a fixed joint world → plate. It is switched off when the nut has been loosened 360°,
  and a new one is made when the plate is down over the stud again (1 mm, 0.5 mm, 1° of tilt; any yaw) and the nut has been turned 20° clockwise (event
  `thread_caught`); its seat is then 340° further, however far the nut was turned while it was off the thread. The nut's travel along the thread is not modelled.

## 2. Goal sentence
"Change the sealing ring of the pressure cooker's lid and clear its vent: the worn ring into the bin, the pea out of the vent, the new
ring pressed into its groove, then the clamp plate, its nut and the sieve cap back in place."

## 3. Design intent
A long household repair whose order is physical (the cap covers the vent, the nut holds the plate, the plate covers the ring) and in
which every step has another geometry: a thin slot, a slim hole, a narrow collar, a wide sunken ring, a circular groove. The wide part is
the new difficulty: it has to be taken at two opposite places at once, kept level, turned until a notch meets a pin, and pressed evenly.

## 4. Why the stock gripper fails
- Sieve cap: pinched at its glossy side (μ 0.15, 70 N per jaw) it holds at most about 21 N against a clip of 40–60 N; the slot under its
  edge is 3 mm, the fingertips are 15 mm thick.
- Vent: a 7 mm hole. Nut: 6.5 mm of room round it in its collar, the fingertips are 18 mm wide and 15 mm thick: they do not fit round it.
- Worn ring: 150 mm across against 80 mm of opening, its top below the groove's edge; the gaps leave 12 mm free outside
  the ring, a fingertip is 15 mm thick.
- New ring: a fingertip (18 × 15 mm, the closed pair 18 × 30 mm) bridges the 9.8 mm groove, so it cannot follow the ring below the groove's edge; and one fingertip
  reaches at most two of the six sixths of the circle that have to be pressed at the same moment.
`controls/stock_only.py` tries the cap (its side and its slot), the nut and the ring's gap: the cap does not move, the rest is out of reach (the
vent stays under the cap); `controls/wrong_tool.py` runs the reference program with a claw whose tines are too thick for
the slot.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference sequence: T00 → D:claw → D:punch → D:key → T00
(plate off) → D:lifter (worn ring out, new ring in) → D:pressring → T00 (plate and cap on) → D:key: eight tool changes. No tool does another
one's step in the reference: the claw's tines are 30.4 mm apart and too short for the ring, the pin has no socket, the socket is wider than the
vent, the lifter spans 140 mm and more, and the press is a flat ring.
Pressing the new ring with the lifter's toes was tried in development: over the gaps they reach two of the six places, and the ring springs up again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `worn_ring_in_bin` | centre inside the bin's inner footprint, below its rim |
| `vent_clear` | the pea's centre inside the drip tray's outline, below its rim |
| `new_ring_in_groove` | axis ≤ 0.8 mm off, notch within 3° of the pin, in the groove's mouth or deeper |
| `new_ring_flat` | every point of its underside within 0.5 mm of the groove's floor |
| `plate_on` | ≤ 1 mm sideways, ≤ 0.5 mm in height, tilt < 1°, yaw ≤ 10° (the key, slipping over the nut, can kick the loose plate round by 5°) |
| `nut_seated` | on the thread, ≤ 30° from its seat, after ≥ 360° of loosening |
| `cap_clicked_on` | clicked after having been off, ≤ 2 mm sideways, ≤ 0.4 mm in height |
| `worn_ring_not_torn` | robot–worn ring contact, all contacts added up, ≤ 45 N (0.1 s median of the 30 Hz log) |
| `new_ring_not_crushed` | the smaller of robot–new ring contact and net force at the wrist ≤ 200 N (same) |
| `vent_not_hit` | the smaller of robot–vent contact and net force at the wrist ≤ 60 N (same) |
| `released`, `still`, `hold_1s_final` | no robot contact with a part or the nut; cap, plate and new ring < 1 cm/s and < 0.1 rad/s; all of the state above, for the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.5 N |
| `physics_integrity` | parts dynamic with gravity; every joint on a part is declared |

## 8. Stages
1. `sieve cap off`: it has been unclipped and is more than 25 mm from the vent.
2. `pea in the drip tray`: `vent_clear`.
3. `clamp plate off`: off the thread and more than 60 mm from the stud.
4. `worn ring in the bin`: `worn_ring_in_bin`.
5. `new ring laid in`: `new_ring_in_groove`.
6. `new ring pressed flat`: `new_ring_flat`.
7. `clamp plate on, nut at its seat`: `plate_on` and `nut_seated`.
8. `sieve cap clicked on`: `cap_clicked_on`.
9. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 73000 + seed): lid (0.50, 0.03) ± 12 mm, yaw ± 15°; holder (0.40, −0.29) ± 12 mm, the new ring's yaw ± 50°; bin
(0.42, 0.34) ± 12 / 10 mm; mat (0.68, −0.19) ± 8 / 12 mm; the nut's flats 0–60°; and the hidden values of the table above. Public seed 11;
the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (lid, stand, parts, holder, bin, mat, counter, kitchen) authored in `scene.py`. From the platform image: the RoboDojo Franka
(Apache-2.0); NVIDIA Skies `hospital_room_4k.hdr` (NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The rings are rigid: a real silicone ring sags between two toes and gives way under a finger. The pull and press limits stand for its
  softness.
- The pea weighs 15 g instead of 0.3 g: a rod sank into a 3 g pea instead of pushing it (measured).
- A pin with much play in the vent slides off the pea's round top to one side and rubs on the wall.
- The press limit: once the ring is home the press stands on the groove's floor, and a move that is not guarded by force goes on pushing
  (160 N measured with 2 mm of extra depth; the guarded press of the reference reached at most 87 N of contact, 65 N as judged, 0.1 s median, on four seeds).
