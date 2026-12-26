# Phone battery change: back cover, connector and battery

| Field | Value |
|---|---|
| Setting / robot | Electronics repair bench (ESD mat) in a warehouse bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (driver bit, cover opener, vacuum cup, connector hook, press foot); 8 tool changes, with change-backs; `max_prints = 5` |
| Hidden property | each screw's thread hand and friction torque (0.30–0.50 N·m); the cover's snap clips: 3 or 4 pairs, where, how strong (24–32 N each to open, 5–9 N to close); the end each battery's label is nearer to (visible, not reported); the glue's force (6–10 N); the connector's snap (4–10 N off, 8–14 N on) |
| Author | Yunbei Zhang |

## 1. Scenario
A rugged phone (165 × 82 × 16 mm, static) lies face down in an orange cradle on an ESD bench (worktop z = 0.78). Its back
cover (160 × 77 × 2.5 mm, 50 g, μ 0.15 with friction combine `min`, a free rigid body) lies flush in a 1.9 mm side wall with a
0.6 mm seam, on a rim; its edge overhangs the rim by 3 mm over a 4 mm slot, reached through five pry windows (16 × 5.3 mm)
in each long side. Two opposite corners are cut out (15 mm) round two slotted screws (Ø 10 mm heads, slot 2.0 × 2.5 mm, 1 mm
below the top). The cover's middle (64 mm) is smooth; on both ends lie ribbed rubber pads where no cup seals. Under it:
- the **old battery** (90 × 54 × 7 mm, 70 g) in a pocket with 1.5 mm of play, a 26 mm wide paper label across its face
  10–13 mm off its middle;
- the **connector**: a press-stud plug (12 × 6 × 3 mm) on a socket on the circuit board, with a lug 2.5 mm out and 2.3 mm above the
  board on the side away from the battery, and a fuse chip (6 × 4.4 × 0.8 mm) on the middle of its top. Fragile parts, 4 mm tall,
  stand 8.2 mm from its centre at both ends (16.4 mm between them) and 6 mm past the lug.

On the bench: the new battery in a blue tray, turned by 90° either way or 180° (± 4°), a red bin (inside 130 × 100 mm, 30 mm deep),
a taped rest area for the cover. The tool station is the assumed tool-change and print service.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- `Screw0`, `Screw1`: links of fixed-base articulations; a revolute joint with a Coulomb friction torque and a one-sided stop at the
  seat; each thread hand hidden; no axial travel.
- `CoverClamp`: a fixed joint cover ↔ world, released while both screws are backed out ≥ 360°; made again (`CoverClamp_<n>`) when the
  cover is seated, every clip has clicked and both screws are within 30° of theirs, in either order.
- `Clip<k>`: each snap clip, a breakable D6 joint world → cover at a point on the rim that resists only pull-off. Once the cover has been
  off, an open clip pushes the cover's edge up over its last 1.2 mm (`ClipSpring<k>`, a spring that reaches 5–9 N at the seat);
  held within 0.25 mm there for 0.1 s it clicks (`Clip<k>_<n>`, the same kind of joint).
- `FlexOld`, `FlexNew`: the flex tails, D6 joints battery → plug with soft springs (± 1.5 mm sideways, 6 mm up, 1.5 mm down, the old
  one 2.5 mm down: more than the 1.8 mm at which it tears; ± 8° about the battery's long axis, the other rotations locked). A free plug floats about 3 mm above its seat.
- `PlugHold`: the old plug's snap, a breakable D6 joint that resists only pull-off.
- `Glue0`, `Glue1`: the glue strips, two stiff vertical springs (10 N/mm each) world → old battery; their force is the recorded pull; both let go
  when it reaches the hidden value.
- `StudSpring0/1`: the two press studs, springs that push the new plug's ends up over the last 1 mm; with both ends within 0.3 mm of
  home at once for 0.1 s it clicks (`PlugHoldNew_<n>`, like `PlugHold`).

All switches are made by the runtime hook from measured states and logged as events. The paper labels and the rubber pads are colliders
whose name contains `Label`: the platform's seal check fails on them. The plugs' mass (30 g) and inertia are raised for solver stability.

## 2. Goal sentence
"Replace the phone's worn battery: undo the two screws, take the back cover off, unplug and remove the old battery and put it into the
red bin, lay the new one in and plug it in, then press the cover on again and tighten the screws."

## 3. Design intent
A dependent chain at small scale: the screws and the clips hold the cover, the cover blocks the connector, the connector must be off before the
battery is pulled, and everything goes back in the reverse order. Every step needs its own tool shape, sized to a gap of a few
millimetres, and hides one thing that only touch can tell.

## 4. Why the stock gripper fails (measured)
- Screws: the closed fingertips (18 × 30 mm) stand on the phone; the slots are 2 mm wide.
- Cover: flush, no edge; the phone (82 mm) is wider than the jaws open (80 mm); the pry windows are 5.3 mm tall, a fingertip is 15 mm
  thick and 18 mm wide.
- Connector: a fingertip does not fit the 6 mm in front of the lug; from above, between the fragile parts (16.4 mm), it lands on the fuse chip.
- Battery: 0.75 mm of play on each side in its pocket, its top below the frame's.

`controls/stock_only.py` (seed 11) tries both screw heads with wrist turns, the cover at four places, a pry window and carrying the new
battery over: both screws turn 0.0°, the cover moves 0.00 mm, the fingertips stay on the phone's top, and the battery ends on the closed cover, 11 mm above
its pocket's floor. `controls/wrong_tool.py` prints a driver bit with a 2.6 mm blade: it
stands on both screw heads (slot 2.0 mm) and turns neither, so no stage is reached.

With one exception (the hook on the weakest studs, below) no tool of the reference does another one's job, for the same kind of reason. The opener's blade is 1.6 mm thick and 12 mm wide and stands on a
12 mm shaft with 16 mm of reach: too long for the 6 mm in front of the lug. The hook's toe is 2.3 mm long: it does not get
through the 1.9 mm wall and the 0.6 mm seam. The cup (Ø 36 mm) covers neither; at the cover it holds 60 N, all clips together 144 N or
more, and it seals only on the cover's middle (tried in development on the unscrewed cover, Ø 36 and 60 mm, seven spots: the seal lets go, no clip
opens). The driver's 7 mm blade and the hook's foot land on the fuse chip (the whole pressing force, 8–14 N, goes through it; the limit is 5 N); pressed on one end only, the plug tips and does
not click within the 40 N limit (tried with both tools, at both ends, on two scenes). Set on the lug, beside the chip, and pressed to 0.8 mm below home, the driver clicks
neither studs of 8 N nor of 14 N; the hook's foot clicks those of 8 N (9 N on the plug, none on the chip), not those of 14 N (tried on one scene). The foot (5.6 × 13 mm) enters no slot and no window. Two jobs do share a tool: the cup also presses the
cover onto its clips.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference sequence: T00 → driver → opener →
cup → hook → cup → foot → cup → driver: eight tool changes. Recovery is possible at every step: a clip that did not let go, an unsealed spot, a
battery off its pocket, a plug or a clip that did not click can each be tried again. A torn flex and a crushed part cannot be undone.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository. It uses about 770 s
of the 1600 s of simulated time, 300 s of them for the five prints (measured).

## 7. Success predicates
| predicate | condition |
|---|---|
| `old_battery_in_bin` | centre inside the bin's inner footprint, below its rim, lowest corner ≤ 15 mm above its floor |
| `new_battery_in_pocket` | centre ≤ 1.5 mm from the pocket's, height ≤ 0.5 mm, tilt < 1°, yaw ≤ 3° (full turn: the right way round) |
| `new_connector_in` | clicked, height ≤ 0.5 mm, ≤ 1.0 mm sideways |
| `cover_closed` | all corners ≤ 0.5 mm from their height, centre ≤ 1.3 mm, yaw ≤ 2°, every clip clicked |
| `screws_tight` | both ≤ 30° from their seat, holding the cover again after having been loosened |
| `cover_was_off` | the cover was ≥ 15 mm above or ≥ 10 mm beside its seat at some time |
| `flex_not_torn` | no corner of the old battery ever > 1.8 mm up while its connector was on, and the connector not pulled off by lifting the battery (battery > 0.2 mm up when it came off) |
| `battery_not_yanked` | pull on the glue never > 30 N |
| `fragile_parts_unharmed` | push of the robot and its tool on the fragile parts ≤ 5 N (`N` of the contact rows: the vector sum averaged over 1/30 s; the median over every 0.1 s window; like the next two) |
| `fuse_chip_unharmed` | push of the robot and its tool on a plug's fuse chip ≤ 5 N |
| `plugs_not_crushed` | push of the robot and its tool on the plugs ≤ 40 N |
| `released` | no robot/tool contact with a part, a screw or the phone, the vacuum off, in the last row |
| `still` | every part: speed < 1 cm/s, angular speed < 0.1 rad/s over the last 1 s (finite differences of the logged poses) |
| `hold_1s_final` | the state predicates, released and still in every row of the last ≥ 1 s |
| `nothing_dropped` | no part–floor contact above 0.5 N |
| `physics_integrity` | parts dynamic with gravity; every joint referencing a part is declared; no suction joint left on |

## 8. Stages
1. `screws loosened` (the clamp released). 2. `cover off`. 3. `old connector off`. 4. `old battery in the bin`. 5. `new battery in the pocket`.
6. `new connector clicked`. 7. `cover clipped on`. 8. `screws tight`. 9. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(187000 + seed)`): the phone's place (± 15 mm) and yaw (± 8°), the connector's place across the phone (± 7 mm), the
screws' slot yaws, the places of bin and tray (± 15 / 12 mm), the new battery's turn (± 90° or 180°, ± 4°). Hidden: see the table above; the clips sit
in 3 or 4 pairs over 110 mm of the phone's length (± 7 mm each). Public seed 11; the maintainers keep one hidden seed.

## 10. Assets and licences
Own geometry (phone, cradle, batteries, bin, tray, bench, bay) authored in `scene.py`. From the platform image: Poly Haven
`concrete_floor_worn_001` and `empty_warehouse_01` (CC0); the platform's generated wall texture; the RoboDojo Franka (Apache-2.0); NVIDIA SimReady props
`industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only; NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- The clips, the glue and the connector's snap are declared joints, not modelled hooks, adhesive and springs. The clips give a little before they
  break, so the first pry at a window may do nothing and the next one free a whole side.
- The screws have no axial travel.
- Everything is small (seam 0.6 mm, slot 4 mm, plug 6 mm) against the arm's compliance: it yields sideways by a millimetre under 20 N or more, and
  every new move first lets go of the load of the one before. One smooth guarded push works better than many small steps.
- The cup holds a smooth pull of more than 20 N, but the simulated seal also gave way at 9–10 N when the arm pulled in many 0.2 mm steps, each of which jerks
  it: one slow, smooth pull is the way (the glue lets go at 6–10 N; a lost seal can be made again).
- The plug's contact recovery speed is set to 0.1 m/s. At 0.05 m/s (an earlier version) a level foot sank into the plug against stiff studs and tipped it, so that
  a correct press often did not click; 0.08 to 0.2 m/s behaved alike.
- The plug's contacts are thin parts in a rigid-body solver: single 1/240 s steps read up to about twice the pressing force, hence the push
  averaged over 1/30 s and the 0.1 s medians.
