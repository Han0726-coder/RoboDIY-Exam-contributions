# Coolant pump overhaul: bearing, gasket and drain plug

| Field | Value |
|---|---|
| Setting / robot | Industrial pump repair shop, maintenance bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×6 (13 mm socket `dsock`, screwdriver bit `driver`, vacuum cup `cup`, gasket hook `hook`, expanding prongs `expander`, ring press head `presshead`); 10 tool changes, with change-backs; `max_prints = 6` |
| Hidden property | drain plug thread hand; each screw's thread hand; label spot (centre, east or west); worn bearing's pull-out force 20–35 N; press fit of the new bearing (shoe preload 48–64 N each, 60–76 N to press it in); shoulder depth 12.6–13.8 mm; groove depth 2.6–3.0 mm; friction torques (screws 0.35–0.60 N·m, drain plug 1.6–3.0 N·m) |
| Author | Yunbei Zhang |

## 1. Scenario
The body, cover, screws, gasket groove, tray pins, bin and deep plug pocket of `valve-service-with-vent-plug`, here a coolant pump:
a flush Ø 90 × 8 mm steel cover (0.4 kg, 0.3 mm side play) with a 14 × 40 mm paper label at one of three spots, two slotted
screws (heads Ø 10 mm, slot 2.0 × 2.5 mm), an old gasket in a groove with a removal notch, a new one on three pins, and a boss
115 mm from the axis with a Ø 28 mm pocket, 55–65 mm deep, with the drain plug (13 mm hex) at its bottom.
New, inside the gasket groove and in line with the cover: the shaft bore for a 6203 bearing (OD 40, bore 17, 12 wide, 65 g, one
rigid body). From the seat face down: a 1 mm mouth chamfer, a plain Ø 41.2 mm lead-in to 6 mm depth, a Ø 40.5 mm clearance bore with
the press fit's shoes, a shoulder 12.6–13.8 mm deep and a Ø 33 mm hole below it. The worn bearing stands on the shoulder, its top
0.6–1.8 mm below the seat face; the new one lies on a hollow stub (10 mm high, a 1.5 mm collar) in the tray. The tool station
(assumed tool-change and print service) is a cabinet beside the bench.

**Declared mechanisms** (`DECLARED_JOINTS`):
- Drain plug (`/World/Cell/Mech/Drain`) and screws (`/World/Cell/Mech/Screw0`, `Screw1`): a revolute joint each with a Coulomb friction
  torque and a one-sided stop at the seat; the thread hands are hidden; no axial travel.
- Press fit (`/World/Cell/Mech/Shoe0`–`Shoe3`): four spring shoes in the bore wall, a fixed-base articulation each with a radial
  prismatic joint and a spring drive (protrusion 0.4 mm, 10° lead taper, k = 20 kN/m, preload 48–64 N, 0.2 kg), like a tolerance ring.
  No joint references a bearing: pull-out and press-in are contact friction. The worn bearing's outer ring is oily; its friction
  coefficient is set per scene so that it comes out at the drawn 20–35 N (this solver delivers about half of μ × normal force at
  this contact, measured with force ramps on three scenes; the coefficient allows for it).
- Cover clamp (`/World/Cell/Mech/CoverClamp`), the housing's vacuum and the screws: released only while the drain plug is open (≥ 360°)
  and both screws are backed out (≥ 720°); re-created (as `CoverClamp_<n>`) when the cover is seated again and both screws are back within
  30° of their seat. Both switches are logged as events.
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it.

**Measured, not simulated:** the load on the new bearing's inner ring. Every robot/tool contact within 13.5 mm of its axis contributes the
z component of its normal and friction impulses to the trace (`inner_ring_axial_impulse_Ns`): the net force of the tool, step by step. A push through another part (the worn bearing laid on the new one) is not measured.

## 2. Goal sentence
"Overhaul the coolant pump: open the drain plug at the bottom of its pocket, take the cover off, replace the gasket and the shaft
bearing under it (the old ones into the scrap bin), put the cover back and screw it down, then close the drain plug again."

## 3. Design intent
A full overhaul as one dependent chain: each layer hides the next (plug, screws, cover, gasket and bearing), and everything has to be
closed again in the reverse order. Six different tools are needed, three fasteners must be probed for their turning direction, a part
that shows no outside has to be gripped from inside, and its replacement may only be pushed hard on its outer ring (r 13.5–20 mm). It measures whether
an agent keeps a long plan, six tools and the state of the world straight.

## 4. Why the stock gripper fails (measured)
The closed fingers (18 × 30 mm) cannot enter the 28 mm drain pocket: they stop on the boss rim. The fingers cannot straddle the flush cover, turn a 2 mm
slot, or reach the sunken gasket. The worn bearing lies below the seat face and its 17 mm bore is narrower than the closed fingers
(18 × 30 mm at the tips). An 18 × 15 mm fingertip does not fit on the outer ring's face (r 14–20 mm) inside the bore without lying on the inner ring too.
`controls/stock_only.py` tries the pocket, the cover, both screw heads and the cover's edge: nothing moves and the clamp stays on.
`controls/wrong_tool.py` runs the reference with a socket 45 mm long: its adapter cone jams on the pocket's rim with the mouth still
33 mm above the hex (measured), and the drain plug never turns. (Wedged there, the simulator reports absurd contact forces, so
`drain_pocket_undamaged` fails too.)
The new tools' limits, measured on one scene: the reference's inside grip slips at 74 N, twice the hardest pull-out (35 N); a flat
Ø 25 mm punch in place of the ring head puts 287 N on the inner ring (limit 40 N); one fast stroke of it (0.25 m/s) 51 to 96 N over 1/30 s (three scenes).

## 5. Tool structure
Open set: stock fingers T00 plus at most 6 printed designs per episode (`max_prints = 6`, 60 s each). Reference sequence: T00 (failed
attempts) → D:dsock → D:driver → D:cup → D:hook → D:expander → D:presshead → T00 → D:cup → D:driver → D:dsock: ten tool changes. Recovery: a
cup spot that does not seal is tried at the next spot; a gasket that slides off the hook is hooked again; a crooked bearing is gripped again;
a screw that makes no progress is turned the other way.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_gasket_in_bin`, `worn_bearing_in_bin` | centre inside the bin's inner footprint, below its rim |
| `new_bearing_seated` | lower face within 0.3 mm of the shoulder, axis ≤ 0.5 mm from the bore axis, tilt < 1° (either face down) |
| `inner_ring_not_overloaded` | net axial force of the robot's or tool's contacts at r < 13.5 mm from the new bearing's axis (normal + friction) ≤ 40 N as the mean over any 1/30 s |
| `new_gasket_seated` | axis ≤ 0.4 mm from the groove axis, bottom within 0.4 mm of the groove floor, tilt < 1.5° (either side up) |
| `cover_closed` | on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 6° of the pump's (mod 180°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released |
| `drain_opened`, `drain_closed` | loosened ≥ 360° at some time; at the end within 30° of its seat |
| `drain_pocket_undamaged` | robot/tool on the drain boss (rim, outside, slot, pocket wall and floor, washer) ≤ 150 N: per 1/30 s the smaller of the net contact force (the points of a pair added as vectors) and the net force at the wrist, as the median over every 0.1 s window; not while the tool is jammed on the plug (contact force there > 5000 N) |
| `released` | no robot/tool contact with a part or the drain plug, no vacuum hold, in the last row |
| `still` | cover, new gasket and new bearing: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.5 N |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part is declared; no suction joint left on |

## 8. Stages
1. `drain plug opened` (≥ 360°). 2. `screws loosened` (the clamp released). 3. `old gasket in the bin`. 4. `worn bearing in the bin`.
5. `new bearing seated`. 6. `new gasket seated`. 7. `cover closed`. 8. `screws tight`. 9. `drain plug closed`. 10. `done`: every predicate holds.

## 9. What varies between seeds
Pump (rng 41000 + seed): centre (0.50, 0.02) ± 12 mm, yaw ± 10°, groove depth, label spot, screw slot yaws ± 90°, screw torque, tray (0.36, −0.24)
± 10 mm, gasket yaw ± 30°, bin (0.34, 0.26) ± 10 mm; the screw hands from rng 41900 + seed. Drain plug (rng 42000 + seed): pocket depth 55–65 mm, hex yaw,
torque, thread hand. Bearings (rng 43000 + seed): shoulder depth, shoe preload, pull-out force, both bearings' yaw ± 30°. Public seed 11 (a right-hand
drain plug, one right-hand and one left-hand screw); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (pump body, drain boss and plug, bore, shoes, bearings, cover, screws, gaskets, tray, bin, bench, pipe rack, cart, room) authored in
`scene.py`. From the platform image: ambientCG Metal029 (CC0); the RoboDojo Franka (Apache-2.0); NVIDIA Skies `old_bus_depot_4k.hdr` and SimReady
props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The press needs care with the compliant arm: pushed far past a stop, the hand skates sideways (9–24 mm measured) and a plain ring slides
  onto the inner ring (up to 249 N, a failed episode). Short pushes over the bore axis and something that keeps the head centred avoid it.
- Convex colliders lose features below about 0.7 mm in cooking; the shoes are therefore authored 100 times larger and scaled down, and the
  bearings' colliders have no edge chamfers.
- The scene has many contact pairs: an episode of the reference takes up to about an hour of wall time.
- The socket, driver, cup and hook limits are those of `valve-service-with-vent-plug` (see its card).
