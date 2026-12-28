# Control panel service: fuse, battery, switches, plug and reset

| Field | Value |
|---|---|
| Setting / robot | Electronics service bench (ESD mat) in a warehouse bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×7 (driver bit, vacuum cup, fuse puller, cell pick, switch stylus, slim fingers, reset pin); 9 tool changes, with change-backs; `max_prints = 7` |
| Hidden property | each screw's thread hand and the friction torque (0.35–0.60 N·m); the blown fuse's pull-out force (15–35 N); the cell clip's force (8–14 N); the switch knobs' depth (2.0–3.0 mm) and detent (1.5–3.5 N); the side of the socket's key rib (concealed behind identical wall liners, found by depth and load); the working well and reset cap depth (28–36 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
A steel enclosure (260 × 320 × 66 mm, static) stands on an ESD bench. Its lid (249 × 309 × 4 mm, 0.75 kg) lies flush in
the rim on a ledge, 1.5 mm of play all round, held by two slotted cheese-head screws (Ø 10 mm, slot 2.0 × 2.5 mm) in open
14 mm notches at the middle of its short sides; a 70 × 34 mm paper label on it shows the address. Inside:
- a **fuse box**: 3 × 5 ATO blade fuses (heads 19.1 × 5.1 × 12 mm; 1.5 mm gaps between broad faces, 4.0 mm gaps between head
  ends) inside an 8 mm rim; one inner fuse is blown (scorched);
- a **circuit board** with a CR2032 holder (the geometry of `swap-the-coin-cell`: a wall with an inward lip round the back
  half, a 4.3 mm notch at the back, a clip pad pressing off to one side), a 22 mm tall coil 3.5 mm behind the holder's
  wall, the old cell in the holder, the new one (Ø 20 × 3.2 mm, 10 g, μ 0.1) on the board, and a tray past the board's edge;
- a **switch module**: four slide switches 6 mm apart in 3.0 × 10.4 mm windows (knob 2.4 × 1.6 × 2.5 mm, travel 4 mm);
- a **keyed socket** (cavity 24.8 × 12.8 × 10 mm) at the bottom of a 16 mm slot between two 52 mm tall blocks, its mouth
  38 mm below their tops;
- a **reset module**: three Ø 5.4 mm wells. The switch is 28–36 mm deep. Two spring test contacts sit 5 mm higher.

On the bench: a card with three loose spare fuses, a scrap bin, the terminal plug (24 × 12 × 22 mm, 15 g, a 4.4 × 1.9 mm key
groove) and a taped rest area for the lid. The tool station is the assumed tool-change and print service.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- `Screw0`, `Screw1`: links of fixed-base articulations; a revolute joint with a Coulomb friction torque (0.35–0.60 N·m)
  and a one-sided stop at the seat; each thread hand hidden; no axial travel. Cracking the boss reduces its thread drag to 0.06 N·m.
- `LidClamp`: a fixed joint lid ↔ world, released once both screws are backed out ≥ 360°; made again (`LidClamp_<n>`) when
  the lid is on its seat and both screws are within 30° of theirs. Both switches are logged as events.
- `FuseGrip`: a breakable joint that resists only the blown fuse's pull-out (15–35 N). An emptied socket has no grip.
- `PinDetent` guides the contact carrier axially over the last 3 mm. Between 15 and 25 N on the aligned carrier
  (0.1 s median) its end stop and spring target move to the seated position. Full withdrawal restores the stop.
  The wall backing, connector groove, carrier face and socket floor collide in PhysX.
- Brittle damage latches independently of the controller. On fracture one blade remains against the clip wall and collides there, while the extracted head carries the other blade. The replacement head shows a crack on overload. Pin damage is latched in the record. Later geometric stages still count.
- `ClipSpring`: the cell clip's pad on a vertical prismatic spring (8–14 N at a cell's height).
- `Slide1`–`Slide4`: each knob on a 4 mm slide with a spring toward the end it is latched at; pushed past the middle, the
  runtime hook moves that spring's target to the other end (it snaps over). Knob mass 10 g for solver stability.
- `ButtonSlide` guides the reset cap through 0.6 mm on a 5000 N/m spring. The other two caps sit on
  `TestLeaf<well>` slides with 1.6 mm travel and 1100 N/m springs. Static friction and body contacts are solved
  normally. The slide reaction models the spring force of a dome or leaf. Sustained overload leaves a permanent 0.8 mm set in a test leaf or 0.3 mm set in the dome.
  All three caps have identical geometry and neutral contact names in the observation.
- Controller logic: held ≥ 0.45 mm in for 3 s while the right spare, the new cell, the address and the connector are all in
  place, the button starts the controller (event `controller_started`, a lamp becomes visible); otherwise the event
  `reset_ignored`. The paper label is a collider named `Label`: the platform's seal check fails on it. The free fuses' mass
  (20 g) and inertia and the knobs' and button's are raised for solver stability.

## 2. Goal sentence
"Service the control unit: open its lid, replace the blown fuse and the dead coin cell, set the address switches to the
lid's label, plug the connector in, restart the controller with its reset button, then close the lid and screw it down
again."

## 3. Design intent
A long service job in which every station needs its own tool shape and most hide one thing that only touch can tell. The order
is physical: the screws hold the lid, the lid covers the stations, the controller starts only when all four repairs are
right, and the lid and its screws come last. It measures whether an agent can plan seven tools, keep the state of a long job
straight, and check each step before the next one hides it.

## 4. Why the stock gripper fails (measured)
- Lid: flush, 249 mm wide, no edge: the open fingers stand on it (tips at the rim's height) and close on nothing. A fingertip
  (18 × 15 mm) enters neither the 1.5 mm gap nor the 14 mm notches. The closed tips on a screw head turn it 0.0°.
- Fuse: the gaps at the ends of a head are 4 mm, a fingertip is 15 mm thick.
- Cell: the notch behind the cell is 4.3 mm wide; the lip and the clip hold the cell from above.
- Switches: the windows are 3.0 mm wide.
- Connector: the slot is 16 mm wide, a finger 18 mm; the seated plug's top is 26 mm below the blocks' tops.
- Reset: a Ø 5.4 mm hole, at least 28 mm deep.

`controls/stock_only.py` (seed 11) tries the lid at four places, both screws and the connector: the lid moves 0.00 mm, both
screws turn 0.0°, the connector ends on the closed lid, 48 mm above its socket. `controls/wrong_tool.py` prints a driver bit
with a 2.6 mm blade: it stands on the heads of both screws (slot 2.0 mm) and turns neither, so no stage is reached.

The recorded 45° near-screw stroke is replayed by `trial_seat_turn.py` with blade orientation corrected for its design. The previous service procedure is an additional control. Its full jaw closure on the spare loads both ends of the ceramic head.

No tool of the reference does another one's job, for the same kind of reason: the driver's 7 mm wide blade enters neither
the holder's notch nor the reset hole, nor a window beside a knob (at most 6.4 mm free); the puller's 18 mm stems stop on the blocks above the plug's top; the cell pick's 2.2 mm blade is thicker
than a screw slot, 3 mm wide in a 3.0 mm window, and only 25 mm long for the reset hole; the stylus' 12 mm shank stops on the
coil and, 14 mm down, on the reset hole's edge; the slim fingers' 6 × 8 mm tips enter no fuse gap; the 4.6 mm reset pin is
wider than the holder's notch and the switch windows.

## 5. Tool structure
Open set: stock fingers T00 plus at most 7 printed designs per episode (`max_prints = 7`, 60 s each). Reference sequence:
T00 → driver → cup → puller → cell pick → stylus → slim fingers → pin → cup → driver: nine tool changes. The four repairs may
be done in any order. Before permanent damage, an unsealed spot, a slipped fuse, a cell off its line, a plug on the
key rib or a reset that did not count can each be tried again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository. It uses
about 1118 s of the 2000 s simulation budget on the public scene, including the 420 s charge for seven prints.

## 7. Success predicates
| predicate | condition |
|---|---|
| `blown_fuse_in_bin` | centre inside the bin's inner footprint, below its rim, lowest point ≤ 6 mm above its floor |
| `new_fuse_seated` | the spare of the blown rating: ≤ 1.0 mm from the socket's axis, ≤ 0.8 mm from the deck, tilt < 3°, yaw < 5° |
| `old_cell_in_tray` | centre inside the tray's footprint, below the board's top |
| `new_cell_seated` | ≤ 1.0 mm from the holder's centre, tilt ≤ 5°, within 0.5 mm of the board, the clip's pad lifted ≥ 0.1 mm |
| `address_set` | the four switches as on the label, each knob ≤ 0.8 mm from its end |
| `connector_in` | lowest corner ≥ 8 mm below the mouth, ≤ 1.0 mm from the axis, tilt < 3°, detent passed |
| `connector_pins_intact` | wrong side or tilt/yaw error > 3° with downward socket reaction ≤ 12 N (0.1 s median) |
| `old_fuse_intact` | tilt ≤ 5° until both blades clear the clips |
| `new_fuse_intact` | matching spare head load ≤ 45 N (0.1 s median), both jaw loads added |
| `controller_started` | the button held ≥ 0.45 mm in for 3 s while fuse, cell, address and connector were in place |
| `lid_was_off` | the lid at some time ≥ 100 mm from its seat |
| `lid_closed` | height ≤ 0.5 mm, centre ≤ 2.5 mm, tilt < 1°, yaw ≤ 2° (mod 180°) |
| `screws_tight` | both ≤ 30° from their seat, the clamp on again after having been released |
| `cells_not_crushed`, `switches_not_broken`, `button_not_broken` | medians over every 0.1 s window: on a cell net contact-pair loads of robot and tool added up (both jaws of a squeeze) ≤ 30 N; the push on a knob ≤ 20 N, on the reset dome ≤ 5 N (vector sum, averaged over 1/30 s) |
| `thread_inserts_intact` | tightening moment ≤ 1.2 N·m in the last 1° at either seat, 0.1 s median |
| `test_contacts_intact` | net contact loads on each test cap ≤ 2.0 N, 0.1 s median |
| `released` | no robot/tool contact (above 0.08 N) with a part, a screw, a switch or any service plunger, the vacuum off, in the last row |
| `still` | every part: speed < 1 cm/s, angular speed < 0.1 rad/s over the last 1 s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.08 N (a cell weighs 0.1 N) |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part is declared; no suction joint left on |

## 8. Stages
1. `screws loosened` (the clamp released). 2. `lid off`. 3. `blown fuse in the bin`. 4. `new fuse seated`. 5. `old cell in the
tray`. 6. `new cell seated`. 7. `address set`. 8. `connector in`. 9. `controller started`. 10. `lid closed`. 11. `screws tight`.
12. `done`: every predicate holds. Stages 3–8 are lasting states, so another order of the repairs still counts. A stage counts
only after all stages before it: a skipped repair hides the later ones.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(72000 + seed)`): the enclosure's place (± 15 / 12 mm), each station's place in it (± 3 mm), the
fuse box's yaw (± 3°), the label's place (± 45 / 60 mm), the slot yaws, the address (never all ON or all OFF) and the start
positions (three or four switches wrong), the blown fuse's position and rating, all ratings, the spares' order, the places of
card, bin and connector (± 15 mm; connector yaw ± 25°) and of the new cell (± 3 mm). Hidden: see the table above. Public seed
11 (one right-hand and one left-hand screw); the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (enclosure, stations, parts, bench, bay) authored in `scene.py`. From the platform image: Poly Haven
`concrete_floor_worn_001` and `empty_warehouse_01` (CC0); the platform's generated wall texture; the RoboDojo Franka
(Apache-2.0); NVIDIA SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim
additional software and materials terms).

## 11. Risks
- The new cell can tip up against the clip's chamfer when only its near edge is pushed; it can be pushed in again.
- The screws have no axial travel and the emptied fuse socket no grip (simplifications).
- The insert limit uses signed torque about the screw centre. Axial pressure and torque while freely backing out are excluded.
- The spent cell stays in a tray inside the enclosure, not in the bench's scrap bin.
