# Valve service: vent plug, gasket and cover

| Field | Value |
|---|---|
| Setting / robot | Industrial valve repair shop, maintenance bench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×4 (13 mm socket `vsock`, screwdriver bit `driver`, vacuum cup `cup`, gasket hook `hook`); 8 tool changes, with change-backs; `max_prints = 4` |
| Hidden property | vent plug thread hand; each screw's thread hand; label spot (centre, east or west; not reported, but visible); groove depth 2.6–3.0 mm (not reported; in the privileged mode it follows from the old gasket's height); friction torques (screws 0.35–0.60 N·m, vent plug 1.6–3.0 N·m) |
| Author | Yunbei Zhang |

## 1. Scenario
The valve of `replace-valve-cover-gasket` (a flush Ø 90 × 8 mm bonnet cover with a paper label at one of three spots,
two slotted screws, the old gasket in a 2.6–3.0 mm groove with a removal notch, the new gasket on three pins in a tray,
a scrap bin), plus a vent boss cast onto the valve body 115 mm from its axis (valve local +x): its rim 30 mm above the
valve top, a Ø 28 mm pocket 55–65 mm deep from the rim to the head top, and at its bottom the vent plug (13 mm hex,
5.5 mm head on a washer, μ 0.4), seen through a narrow inspection slot. The tool station (assumed tool-change and print
service) is a cabinet beside the bench. The reference uses about 650–670 s of simulated time and 240 s for its four prints, of the 1200 s (measured).

**Declared mechanisms** (`DECLARED_JOINTS`; the video footer states them):
- Vent plug (`/World/Cell/Mech/Vent`): a revolute joint with a Coulomb friction torque (1.6–3.0 N·m) and a one-sided
  stop at the seat; the thread hand is hidden; no axial travel.
- Screws (`/World/Cell/Mech/Screw0`, `Screw1`): as in `replace-valve-cover-gasket` (0.35–0.60 N·m, a seat stop, each
  thread hand hidden).
- Cover clamp (`/World/Cell/Mech/CoverClamp`), the valve's line vacuum and the screws: released only while the vent plug
  is open (≥ 360°) and both screws are backed out (≥ 720°); re-created (as `CoverClamp_<n>`) when the cover is seated
  again and both screws are back within 30° of their seat. Both switches are logged as events.
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it.

## 2. Goal sentence
"Service the valve: open the vent plug at the bottom of the vent pocket, replace the gasket under the valve cover (old
gasket into the scrap bin, new one into its groove), put the cover back and screw it down, then close the vent plug
again."

## 3. Design intent
The longest dependent chain of the set: eight tool changes, four printed tools, three fasteners whose turning
direction must be found by touch, a cup spot found by a failed seal, a sunken gasket hooked out at a notch, and the
whole sequence undone in reverse order at the end. It measures whether an agent can keep a long plan, its tools and
the state of the world straight over a full episode.

## 4. Why the stock gripper fails (measured)
The stock fingers stop on the vent boss's rim (the hand cannot enter the 28 mm pocket); they cannot straddle the flush
Ø 90 mm cover, turn a 2 mm slot, or reach the sunken gasket. `controls/stock_only.py` (the pocket with closed and
straddling fingers and a wrist turn, then the cover, both screw heads and the cover edge) moves nothing that
matters; the clamp stays on. `controls/wrong_tool.py` runs the reference program with a Ø 70 mm vacuum cup: at each
of the three spots it tries, the rim lands on the label, reaches into the screw slots or hangs over the cover's edge, so it
does not seal and the cover stays on.

## 5. Tool structure
Open set: stock fingers T00 plus at most 4 printed designs per episode (`max_prints = 4`, 60 s each). Reference
sequence: T00 (failed attempts) → D:vsock → D:driver → D:cup → D:hook → T00 → D:cup → D:driver → D:vsock: eight tool
changes. Recovery: a cup spot that does not seal is tried at the next spot; a gasket that slides off the hook is hooked
again; a screw that makes no progress in two strokes is turned the other way.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_gasket_in_bin` | centre inside the bin's inner footprint, below its rim |
| `new_gasket_seated` | axis ≤ 0.4 mm from the groove axis, bottom within 0.4 mm of the groove floor, tilt < 1.5° (either side up) |
| `cover_closed` | on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 5° of the valve's (mod 180°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released |
| `vent_closed` | at the end within 30° of its seat, after having been opened ≥ 360° |
| `vent_opened` | loosened ≥ 360° at some time |
| `vent_pocket_undamaged` | push of the robot/tool on the vent boss (rim, pocket wall, slot; not the floor or the washer) ≤ 150 N, averaged over 1/30 s, as the median over every 0.1 s |
| `released` | no robot/tool contact with a part or the vent plug (from 0.5 N, a gasket from 0.05 N), vacuum off, in the last row |
| `still` | cover and new gasket: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact from 0.5 N (a gasket: 0.05 N) |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part is declared |

## 8. Stages
1. `vent plug opened` (≥ 360°). 2. `screws loosened` (the clamp released). 3. `old gasket in the bin`.
4. `new gasket seated`. 5. `cover closed`. 6. `screws tight`. 7. `vent plug closed`. 8. `done`: every predicate holds.

## 9. What varies between seeds
The valve as in `replace-valve-cover-gasket` (rng 16000 + seed: valve place and yaw, groove depth, label spot, screw slot
yaws and torque, tray and bin places; the screw hands from rng 16900 + seed); the vent plug from rng 26000 + seed:
pocket depth 55–65 mm, hex yaw, friction torque 1.6–3.0 N·m, thread hand. Public seed 13 (a right-hand vent plug, one
right-hand and one left-hand screw); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (valve body, vent boss and plug, cover, screws, gaskets, tray, bin, bench, pipe rack, cart, room) authored
in `scene.py`. From the platform image: ambientCG Metal029 (CC0); the RoboDojo Franka (Apache-2.0); NVIDIA Skies
`old_bus_depot_4k.hdr` and SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only;
NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The vent test turn was raised to 25° after a 12° test moved a right-hand plug only +5° (the hex play is about ±4.4°,
  measured); a 25° test gives +19° on a right-hand plug.
- The socket, driver, cup and hook limits are those of `loosen-recessed-hex-bolt` and `replace-valve-cover-gasket`
  (see their cards). With eight tool changes the reference uses most of the simulated time.
