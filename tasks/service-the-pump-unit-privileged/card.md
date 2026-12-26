# Pump unit service: vent plug, gasket, circlip, pulley and key

| Field | Value |
|---|---|
| Setting / robot | Industrial: a maintenance bench in a pump room; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×8 (slim 13 mm socket, screwdriver bit, vacuum cup, gasket hook, circlip pliers, two-jaw puller, key tweezers, press head); 14 tool changes, six of them change-backs; `max_prints = 8` |
| Hidden property | the thread hands of the vent plug, of each cover screw and of the guard cap's nut; the label spot (centre, east or west); the groove depth (2.6–3.0 mm); friction torques (vent plug 1.6–3.0 N·m, screws 0.35–0.60 N·m, nut 0.15–0.35 N·m); the circlip's spring (18–30 N per lug at the release spread); the old pulley's pull-off force (50–75 N) and the new one's press-on force (50–80 N); the old key's hold (2–4 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A pump room (visual: concrete floor, block wall with a pipe rack, a cart, SimReady shelving and drums). On a steel bench (top
z = 0.80) a common base plate (172 × 540 × 5 mm, with a lug under the vent boss) carries both halves of a pump unit, 0.30 m
apart; an oil drip tray and a hose between them and a motor cable make them one machine (hose, cable and pipe stubs are visual).

**The valve** is that of `valve-service-with-vent-plug`, at its place there: a flush Ø 90 × 8 mm bonnet cover (0.40 kg, 0.3 mm
side play) with a paper label at one of three spots, two slotted screws, the old gasket in a 2.6–3.0 mm groove with a removal
notch, the new gasket on three pins in a tray, a scrap bin, and a vent boss 115 mm from the valve's axis: its rim 30 mm above the
valve top, a Ø 28 mm pocket 55–65 mm deep from the rim to the head top, at its bottom the vent plug (13 mm hex, 5.5 mm head on a
washer, μ 0.4), seen through a narrow inspection slot.

**The drive shaft** is that of `strip-the-pulley-shaft`. Heights above the seat, which is the floor of the stand's round socket,
30 mm above the bench:
- the shaft: a journal Ø 20 mm to 36.3 mm, an M8 stud Ø 8 mm to 50.8 mm (static);
- the socket: Ø 44 mm, its wall 6 mm thick and 7 mm high; in its floor, 16.5 mm from the axis, the key's pocket
  (8.7 × 4.6 × 8.5 mm);
- the key (4 × 8 × 13 mm, μ 0.45; 30 g, heavier than a real 3 g one for the solver), 4.5 mm proud;
- the pulley (0.42 kg, μ 0.20, combine "min"): rim Ø 64 mm from 17 to 30 mm, boss Ø 41 mm below it, bore Ø 21 mm, a key slot
  5.8 mm wide and 6 mm deep across the boss's underside; a 10 mm gap between the rim and the socket's wall;
- the circlip (1.2 mm thick, Ø 25.2 mm, two lugs with 2 mm square holes 6 mm apart, 90 g in all) on the pulley's top face, the
  journal's end 5 mm above it;
- the guard cap (Ø 48 × 47 mm, 0.20 kg) over it, a well Ø 24 × 36 mm in its top; at the well's bottom a captive hex nut (13 mm
  across flats, 6.5 mm tall).
Beside it: a brass rack with the new key, the new pulley standing on its boss, a blue parts tray (120 × 90 mm inside, 20 mm
high), a light grey mat (120 × 250 mm). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Vent plug (`Vent`): a revolute joint with a Coulomb friction torque (hidden) and a one-sided stop at the seat; the thread hand
  is hidden; no axial travel. Cover screws (`Screw0`, `Screw1`): the same.
- Cover clamp (`CoverClamp`), the valve's line vacuum and the screws: released only while the vent plug is open (≥ 360°) and both
  screws are backed out (≥ 720°); re-created (as `CoverClamp_<n>`) when the cover is seated again and both screws are back
  within 30° of their seat. Both switches are logged as events.
- Guard cap and nut (`CapNut`): a floating articulation, the nut on a revolute joint in the cap with a Coulomb friction torque
  (hidden) and one-way limits (the thread hand, hidden; three turns at most). The thread's hold is a fixed joint world → cap
  (`CapThread`), disabled when the nut has turned 720° the loosening way. The nut does not rise.
- Circlip (`Circlip`): a floating articulation, each lug on a prismatic slide with a spring drive (hidden stiffness, preloaded
  0.5 mm closed); the groove is a fixed joint world → band (`RingGroove`), which lets go once both lugs have been spread
  0.7 mm.
- Press fit (`PressFit_*`): Coulomb friction made by a D6 joint world → pulley with all axes free and saturated velocity-0
  drives: along the shaft (the hidden force), about it (1.5 N·m) and across it (0.3 N·m). It exists only while a pulley is within
  10 mm of its seat on the shaft: disabled when the old pulley leaves, created when a pulley enters (watched at every physics
  step, so a pulley let go above it is caught by the fit too).
- Old key's seat (`KeySeat`): a breakable D6 joint world → key that resists only lifting (hidden force).
- The paper label is a collider named `Label`: the platform's seal check fails when the cup's rim probes land on it.

**Measured, not simulated:** the load on the new pulley outside its hub. The vertical part of every robot contact impulse (normal
and friction) on its top face more than 18 mm from its axis is summed into the trace (`hub_out_impulse_Ns`). The load of robot and tool on the vent boss (in each 1/30 s
row the smaller of the contact force and the net force at the wrist, `wrist_N`; the median over 0.1 s) is printed by `verify.py`, not judged.

## 2. Goal sentence
"Service the pump unit; two jobs are due in one visit. On its valve: open the vent plug, replace the gasket under the cover (the
old gasket into the scrap bin), put the cover back, screw it down and close the vent plug. On its drive shaft: take off the guard
cap, the circlip, the worn pulley and the old key, then fit the new key and the new pulley, pressed down to its seat."

## 3. Design intent
The longest dependent chain of the set: two service jobs, each a chain in which every part physically blocks the next, that share
one arm, one bench, one tool station and a budget of eight prints. The budget is exactly the number of access problems, so an
agent has to plan its tools over the whole visit: the vent plug (a pocket 65 mm deep) and the captive nut (a well only 24 mm wide)
are both 13 mm hexes, and only a socket that is long and slim enough for both leaves a print for everything else. Four thread
hands must be found by touch, the cup's spot from the pictures or by a failed seal, and the first job has to be undone in reverse
order at its end.

## 4. Why the stock gripper fails (measured)
The closed fingertips are 18 × 30 mm and the hand is 200 × 63 mm. On the valve they do not go down the Ø 28 mm vent pocket (they stop
at its rim, 55–65 mm above the plug), cannot straddle the flush Ø 90 mm cover, turn a 2 mm slot, or reach the sunken gasket. On the
shaft they stop on the edge of the 24 mm well (28 mm above the nut), the cap, held by its thread, neither turns nor lifts, and the
46 mm fingers do not get past the 47 mm tall cap to the pulley's rim; further down the chain their 15 mm tips do not go into the 2 mm
lug holes, flat pads slip on the oiled rim, and fingers 18 × 15 mm do not go into the 12 mm ring where the key stands.
`controls/stock_only.py` tries the pocket (closed and straddling, with a wrist turn), the cover, both screw heads, the cover's edge,
the well at three wrist angles, twisting and pulling the cap, and the pulley's rim: the plug, the screws and the nut turn 0°, the cap
and the pulley lift 0.0 mm. `controls/wrong_tool.py` uses a 13 mm socket of ordinary proportions (45 mm long, 26 mm across corners): in
the vent pocket the hand stands on the rim with the socket's mouth 17 mm above the plug (public seed), over the shaft the socket
stands on the well's edge 28 mm above the nut; neither turns.

## 5. Tool structure
Open set: stock fingers T00 plus at most 8 printed designs per episode (`max_prints = 8`, 60 s each). Eight access problems need
eight tools: a hex 65 mm down a Ø 28 mm pocket and one at the bottom of a Ø 24 mm well; 2 mm screw slots; a flush cover with a
label; a gasket below a seat face; 2 mm lug holes; a 10 mm gap under an oiled rim; a 12 mm ring beside a shaft; a hub with a shaft
end standing out of it. Reference sequence: T00 (failed attempts) → socket → driver → cup → hook → T00 → cup → driver → socket →
T00 → circlip pliers → puller → tweezers → puller → press head: fourteen tool changes. The socket's last use on the valve is
followed by its use on the shaft without a change.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_gasket_in_bin` | centre inside the bin's inner footprint, below its rim |
| `new_gasket_seated` | axis ≤ 0.4 mm from the groove axis, bottom within 0.4 mm of the groove floor, tilt < 1.5° (either face up) |
| `cover_closed` | on its seat within 0.4 mm, axis ≤ 1 mm, tilt < 1°, yaw within 5° of the valve's (mod 180°; the screw heads in its slots stop it at 4.6°) |
| `screws_tight` | both within 30° of their seat, the clamp re-engaged after having been released |
| `vent_closed` | at the end within 30° of its seat, after having been opened ≥ 360° |
| `cap_on_mat`, `old_pulley_on_mat` | the part's middle over the mat, at most 60 mm above it |
| `circlip_in_tray`, `old_key_in_tray` | the part's middle inside the parts tray's walls, at most 15 mm above its floor |
| `new_key_in` | its foot within 1.5 mm of the pocket's floor and middle, leaning at most 10° (either end up) |
| `new_pulley_seated` | middle of the underside within 0.8 mm of the seat, axis within 1 mm, tilt at most 2° (pressed home and let go it leans by up to 1.4°; the bore's play allows 1.9°), slot within 15° of the key (pressed home it was measured up to 10.6° off, from the play of slot, key and bore; beside the key the pulley stands 4.5 mm proud) |
| `pressed_on_hub_only` | robot load on the new pulley's top face outside r = 18 mm at most 40 N, mean over any 0.1 s |
| `released_and_still_1s` | for the last ≥ 1 s all the end conditions above, no robot contact (> 5 mN) with a part or the vent plug, no vacuum, every part slower than 1 cm/s and 0.1 rad/s |
| `nothing_dropped` | no contact of a part with the floor above 0.5 N |
| `physics_integrity` | every part dynamic with gravity at the end; every joint on it declared |

## 8. Stages
1. `vent plug opened` (≥ 360°). 2. `screws loosened` (the clamp released). 3. `cover off` (clear of the valve). 4. `old gasket in
the bin`. 5. `new gasket seated`. 6. `cover closed`. 7. `screws tight`. 8. `vent plug closed`. 9. `guard cap off` (its nut undone,
clear of the shaft). 10. `circlip off the shaft`. 11. `old pulley off`. 12. `old key in the tray`. 13. `new key in`. 14. `new pulley
seated`. 15. `done`: every predicate holds. An agent that does the shaft first gets the shaft's stages when the valve's are done.

## 9. What varies between seeds
The valve (`valve_spec`: rng 16000 + seed, the screw hands 16900 + seed, the vent plug 26000 + seed): valve (0.50, 0.02) ± 12 mm,
turned ± 10°; groove depth, label spot, screw slot yaws and torque; the gasket tray (0.31, −0.22) and the bin (0.34, 0.26) ± 10 mm;
pocket depth 55–65 mm, the plug's hex yaw, torque and hand. The shaft (`shaft_spec`: rng 93000 + seed): the stand (0.50, −0.28)
± 15 / 20 mm; the key's place round the shaft ± 90°; the circlip's lug direction ± 90°; the nut's rest angle; the new pulley
(0.555, −0.455) ± 15 / 20 mm, turned ± 90°; the rack (0.29, −0.365) ± 12 / 15 mm, turned ± 30°; the parts tray (0.42, −0.445)
± 12 mm; the mat (0.655, −0.265) ± 10 mm. Hidden: the values in the table at the top. Public seed 11 (a left-hand vent plug, one
right-hand and one left-hand screw, a left-hand nut).

## 10. Assets and licences
Own geometry (valve, vent boss, shaft, stand and all parts, trays, bin, base plate, bench, pipe rack, cart, room) authored in
`scene.py` (CC-BY-4.0). From the platform image: the RoboDojo Franka (Apache-2.0); NVIDIA Skies `old_bus_depot_4k.hdr` and SimReady
props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim additional software and materials
terms).

## 11. Risks
- Long: the reference uses about 1600 s of the 2400 s of simulated time (1100 s of motion and 480 s for eight prints). Both halves'
  many small colliders are in contact all the time, so the simulation runs two to three times slower than real time.
- The new gasket can come to hang on the edge of its groove when it is let go; it has to be looked at and pushed in. Lying on the
  groove's floor it is at most about 0.35 mm off its axis (the play round the island), inside the 0.4 mm allowed.
- The vent plug: a socket turned on against its seat and not turned back all the way can wedge on the hex; lifted like that it levers against
  the pocket's wall, and the solver reads 500 to 3000 N there. That is why the load on the boss is not judged.
- The cover in its recess (0.3 mm play): now and then a contact there knocks it off the cup in the last or first millimetres (on the way in
  in about a third of the test runs, on the way out rarely). It then lies on its seat, or hangs tilted until its proud side is pressed down (a push in the middle does not free it).
- The captive nut: a socket turned on hard against the way that does not loosen wedges on the nut, and one lifted off without being
  turned back a little can take the freed cap with it.
- The press fit is a friction drive, not contact pressure; under the pulley's own weight it creeps by 0.04 mm/s.
- Each contact point on a pulley is bounded at 60 N and depenetration at 0.1 m/s: a tool's edge on a seam between two sector
  colliders otherwise gave fighting sideways contacts of thousands of newtons in the solver.
- A finger pair closed far past a wide part saturates both finger drives and the part drifts along the jaw axis; a command a few
  millimetres past the part keeps it centred.
