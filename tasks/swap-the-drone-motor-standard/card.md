# Drone motor swap: propeller, plug, screws and new motor

| Field | Value |
|---|---|
| Setting / robot | Electronics: ESD service bench in a warehouse bay; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (nut socket `nut_socket`, hub claw `hub_claw`, lid and plug pick `plug_pick`, long hex bit `hex_bit`, motor tongs `motor_tongs`); 9 tool changes, four of them change-backs; `max_prints = 5` |
| Hidden property | thread hand of the nut and of each screw (at most one screw is left-hand); friction torques (nut 0.60–0.90 N·m, screws 0.35–0.60 N·m); propeller's hold on its shaft 20–35 N; lid clip 5–10 N at its free edge; plug's grip 6–12 N (tab pressed) and push-in friction 4–8 N; magnets 12–25 N |
| Author | Yunbei Zhang |

## 1. Scenario
ESD worktop z = 0.78, the robot on a riser plate at the origin, its tool station at (−0.02, −0.60). One arm of a camera drone (static) lies in a
fixture, its top face at z = 0.846, the motor's axis at about (0.50, 0.02), the boom running away from the robot. The drone's body and the
bay round the bench are visual only. In the arm's frame (origin on the motor's axis at the arm's top, x along the boom):

- **Seat**: a round pocket Ø 37 mm, 12 mm deep; at its bottom a D-shaped register, 2 mm high, 0.25 mm wider than the motor's foot, its
  mouth chamfered, its flat toward +x (a white line on the arm).
- **Motors** (worn: red ring; new: green ring), one rigid body each (150 g, with about four times
  the inertia of a real one, for the solver): a foot Ø 29.6 mm with a flat, 4.6 mm high; the base ring Ø 32 mm
  over it (to 8 mm; it overhangs the foot by 1.2 mm); the bell Ø 31 mm (to 24 mm; μ 0.15); a shoulder Ø 10 mm (to 28 mm); a
  D-shaped shaft Ø 6 mm, its threaded end up to 47 mm. Each shaft's flat is turned at random against the base (a blue dot on the bell shows it).
- **Propeller** (40 g): hub Ø 24 × 9 mm, μ 0.10; a D-shaped bore with 0.25–0.3 mm of play; two blades 190 mm from tip to tip, 2 mm thick, 18 mm wide
  at the root. On the shoulder the gap under the hub is 4 mm.
- **Nut**: 10 mm across flats, 6 mm tall, the shaft's end 4 mm above it (30 g, heavier than a real one, for the solver).
- **Screw wells**: Ø 11 mm, 28.5 mm to either side of the motor's axis; the screw heads (Ø 10 mm, hex socket 6 mm across flats, 5 mm
  deep) lie 30 mm down.
- **Bay** in the boom, 30 × 29 × 18 mm, its middle 66 mm from the motor's axis, under a flush lid (31 × 34 × 2 mm, hinged on its far side, two slots
  2.5 × 9 mm near its free edge). In it a socket with the plug: nose 8 × 6 × 7 mm, head 10 × 10 × 6 mm (30 g), its top 4.5 mm
  below the arm's top, the tab on its +y side; three capacitors Ø 5 mm, 3.5 mm beside its other side.

On the bench: the parts dish (100 × 100 mm), the propeller mat (215 × 215 mm), a white plate with the new motor, a rest for the plug, the scrap bin
(120 × 90 × 40 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`), switched by the runtime hook from measured states only; every switch is in the audit,
the main ones are events:
- `Nut`: a fixed-base articulation whose collision-free thread link turns on a revolute joint with a Coulomb friction torque and a one-sided stop
  at the seat; the coupling `NutCouple` (a fixed joint) holds the nut, a free rigid body, to it. It is switched off once the nut is 540° loose. When
  the nut is set down on the hub of a seated propeller again (within 0.3 mm in height, 1.2 mm sideways, either face down), or lies there loose and is turned 30° the tightening way, a new one is made (it lets go again 45° further on). The nut does not rise on its thread.
- `PropFit`: a breakable D6 joint world → propeller that resists only lifting. It exists only at the start: put back, the propeller stands on the
  shoulder under its weight and the nut.
- `Lid`: a fixed-base articulation, the lid on a revolute joint (0–108°) with a friction drive: the clip's force × 31.4 mm while it is shut (up to 3°),
  0.010 N·m when loose, 0.10 N·m over the last 3° on the way shut; at 0.8° the clip is shut again.
- `PlugHold`: a D6 joint world → plug that resists only pull-out: break force 1e4 N, or the hidden grip while the robot or a tool presses the head's
  tab side with at least 3 N. `PlugFit`: a saturated velocity-0 drive along the way in (over the last 5 mm). Home (within 0.5 mm) with
  its tab free, the plug clicks: a new `PlugHold_<n>`.
- `Screw0`, `Screw1`: fixed-base articulations, a revolute joint with a Coulomb friction torque and a one-sided stop at the seat; no axial travel.
- `MotorClamp`: a fixed joint world → motor, switched off once both screws are ≥ 360° loose and the plug is out; made again when a motor is in the seat
  and both screws are within 30° of their seat.
- `Magnets`: a breakable D6 joint world → worn motor that resists only lifting; the new motor's magnets are not modelled.

**Measured, not simulated:** the normal contact impulses of the robot and its tools on a motor above its base ring (`bell_impulse_Ns`) and on the propeller
outside its hub (`blade_impulse_Ns`; from below also `blade_lift_N`, the largest physics step).

## 2. Goal sentence
"Swap the drone's worn motor for the new one: propeller nut and propeller off, the motor's plug out, both deep screws undone, the worn motor into the
scrap bin, the new motor into its seat, then close everything again."

## 3. Design intent
A repair as one dependent chain: the nut holds the propeller, the propeller is in the way of the motor, the plug and both screws hold the motor, and everything has to go back on: motor, propeller and nut
in this order, the plug before the lid. Five access problems of different kinds (a nut round a shaft's end, a 4 mm gap under a part that must not be touched further out, slots
of 2.5 mm, wells of 11 mm, a 2.5 mm gap round a part that may only be held at its foot), three unknown thread hands, two D-shaped fits. It measures whether
an agent designs tools from the geometry of the gaps and keeps a long plan straight.

## 4. Why the stock gripper fails
- **Nut**: gripped by its flats, 70 N per jaw resist at most 2 × 70 N × 2.9 mm = 0.40 N·m before the jaws are forced open; the nut needs 0.60 N·m or more.
  Measured (`controls/stock_only.py`, two scenes): four turns of 60° at two grips, both ways, moved it by 0.0°.
- **Hub**: 15 mm thick fingertips do not go into the 4 mm gap; squeezed from the sides the hub holds at most 2 × 70 N × 0.10 = 14 N, the shaft 20 N or
  more. Measured: 0.0 mm up. `controls/wrong_tool.py` (slim flat rubber jaws without lips) measures the same on two scenes: 10.5 mm of pull, the propeller 0.0 mm up.
- **Lid, wells, seat** (from the sizes): 15 × 18 mm fingertips go neither into the 2.5 mm slots nor the 11 mm wells nor the 2.5 mm gap round the motor. On the bell or
  the shaft (μ 0.15) the allowed 40 N hold at most 6 N, the magnets pull with 12 N or more.
- The five tools do not replace each other. Measured on two scenes: the motor tongs, closed on the hub, stand on the wide blade roots: they lift the propeller, but load the blades with 97 N (allowed: 5 N); the pick, squeezed
  on the hub at two heights, pulled 12 mm and the propeller stayed.
  The rest follows from the sizes and was not simulated: only the socket holds the nut's torque; the claw's 2.4 mm lips on 8 mm arms go into no slot, bay or seat; the bit is
  a plain rod; the tongs' prongs span 26 mm on each jaw and go into no slot, nor to the plug; the pick's shoulders reach in 2 mm over its blades and do not pass the bell.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (60 s each). Reference sequence: T00 (tries) → nut socket → hub claw → pick → hex bit → motor
tongs → hex bit → pick → hub claw → nut socket.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `worn_motor_in_bin` | its middle inside the bin's inner footprint, below its rim |
| `new_motor_seated` | underside within 0.3 mm of the seat, axis ≤ 0.5 mm off, tilt ≤ 1°, flat within 5° of the seat's (the register leaves up to 4.4° of play) |
| `screws_tight` | both within 30° of their seat, the clamp holding the new motor |
| `plug_clicked_in` | the latch closed again, the plug within 1 mm of home |
| `lid_shut` | the clip closed |
| `propeller_on` | the new motor seated, the hub within 0.5 mm of its shoulder, axis ≤ 1 mm off, tilt ≤ 1.5° |
| `nut_tight` | on its thread, within 30° of its seat |
| `bell_and_shaft_not_loaded` | robot load on the motors above their base ring ≤ 40 N, the smaller of mean and median over any 0.1 s |
| `blades_not_loaded` | robot load on the propeller outside its hub ≤ 5 N, the smaller of mean and median over any 0.1 s; until it has first come off its shaft, push under the blades ≤ 10 N in every physics step (a short tug there freed it within the 5 N) |
| `capacitors_undamaged`, `arm_undamaged` | push of the robot and its tools ≤ 5 N on the capacitors, ≤ 150 N on the arm (net force, averaged over 1/30 s, median over any 0.1 s) |
| `released_and_still_1s` | for the last ≥ 1 s all places hold, no robot contact (> 5 mN) with a part, the lid or a screw, every part slower than 1 cm/s and 0.1 rad/s |
| `nothing_dropped` | no contact of a part with the floor above 0.5 N |
| `physics_integrity` | every part dynamic with gravity; every joint on it declared |

## 8. Stages
Propeller nut off (its thread let go) → propeller off (60 mm aside or 30 mm up) → plug out (10 mm) → screws undone (the clamp open) → worn motor in the bin → new motor
seated → screws tight → plug clicked in → lid shut → propeller on → nut tight → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(97000 + seed)`): the arm (0.50, 0.02) ± 12 mm, turned ± 8°; the propeller's direction ± 55°; the nut's and the screws' angles; both shafts' flats; the
new motor's yaw against the arm's (25–125° or −85 to −25°); the dish (0.34, −0.30), the mat (0.44, 0.32), the new motor's plate (0.47, −0.26), the plug's rest (0.36, −0.13), turned ± 20°, and the
bin (0.61, −0.25), each ± 6–10 mm. Hidden: the values in the table at the top. Public seed 11.

## 10. Assets and licences
The drone's arm, every part and the bench are authored by the scene (this repository, CC-BY-4.0); the bay is that of the other electronics tasks (SimReady shelving, totes and
drums from the image); Poly Haven textures and warehouse HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
- The prongs of the reference's tongs have about 0.3 mm of room on each side in the gap round the motor, the plug's blades about 1 mm: the hand has to be centred by measurement.
- Turned too far against its seat (about 14° past the socket's play) a loaded nut slips in a printed socket in this solver; a short test turn is enough to find the hand.
- Parts held by thin jaws can wedge in the solver: 5 mm lips squeezed on the hub's lower edge pushed the propeller off, and a motor that slipped 0.3 mm down onto the tongs' toes
  was then held with several hundred newtons and hung askew. The motors' inertia is raised for this reason, and the collider of their base ring goes on up inside the bell: with a flat top,
  thin prongs pressed on the ring jammed it in 18 of 20 grips, now in 0 of 20.
