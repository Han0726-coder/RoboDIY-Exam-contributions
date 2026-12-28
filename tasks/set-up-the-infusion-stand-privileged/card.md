# Infusion set-up: bottle cap, spike, vent and clamp

| Field | Value |
|---|---|
| Setting / robot | Hospital: a steel trolley on a ward; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (cap claw `cap_claw`, sleeve puller `sleeve_puller`, wing holder `wing_holder`, vent pin `vent_pin`, roller pusher `roller_pusher`); 5 tool changes; `max_prints = 5` |
| Hidden property | the pull that frees the cap disc (30–45 N) and the sleeve (8–15 N), the rubber's grip on the spike (20–35 N), the spike's length (20–26 mm), the push that unlatches the vent's lever (3–7 N), the roller's friction (8–16 N) and the tube pinch point (4–20 mm before the red end) |
| Author | Yunbei Zhang |

## 1. Scenario
One trolley (top z = 0.80; the robot on a 12 mm riser), the stations 0.37–0.68 m from the robot's base. All positions are nominal;
section 9 gives the ranges.
- **Three infusion bottles** (static, Ø48 mm, 152 mm tall, 54 mm apart, so 6 mm between them) in a holder at (0.50, 0.00), one with a green band.
  Each neck ends in a crimp Ø33.2 mm; on it a **cap disc** (rigid, 40 g, Ø32 × 3 mm, μ 0.15 combined as the minimum) over a slot 2 mm high and
  3.5 mm deep. Under the marked bottle's disc the rubber **stopper**, level with the crimp: a solid collider except the marked port, a hole Ø9
  mm with its middle 5.5 mm off the bottle's axis.
- **Stand** (static) at (0.47, 0.27): two walls 27 mm apart, 120 mm high and 56 mm long, open toward the robot, between them a plate 90 mm above the
  trolley with four small rails, 2.5 mm high, beside the wings' sides. On it, by its wings (30 × 12 × 3 mm), hangs the **drip set** (rigid, 120 g): a spike Ø6 mm with a tapered tip, a collar Ø14 × 5 mm under the wings, the clear chamber Ø15 mm
  (μ 0.08 combined as the minimum), the head with the vent, 73 mm above the wings; in the head a recess 6 × 5 mm and, 8 mm down in it,
  the **vent's lever** (rigid, 8 g). On the spike the **sleeve** (rigid, 15 g, Ø11 × 34 mm, a knob Ø14 mm at its lower end).
- **Roller clamp** (static) at (0.35, −0.17): a track 10 mm wide, 25 mm deep, its mouth 7 mm wide, closed at one end; in it the **roller** (rigid, 100 g,
  Ø8 mm), its top 17 mm below the rim, 28–34 mm from the red end. **Waste bin** (static, 90 × 90 × 70 mm) at (0.60, −0.27).
- The free span of tubing is omitted. A travel limit represents the compressed tube wall at occlusion.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`); each joint that lets go is switched off once, by the runtime hook, when the
measured contact force exceeds the hidden force:
- `CapSeal0..2`: fixed joints world → cap disc (its solver iterations raised to 128); the release load is the lesser of net upward tool force and upward slot contact load (0.1 s median, still above threshold on release); the latter comes from contact of a tool that reaches at least 0.8 mm in under the disc's edge (the whole contact patch, not only the corners that the solver reports), and it does not count while the tool bears down on the crimp with more than half of it (a lip too thick for the slot, jammed in);
- `SleeveFit`: fixed joint drip set → sleeve; the force is what the stand's plate holds the set up with, less its weight and any push on the set
  or the vent's lever, capped by net downward tool force on the sleeve (0.1 s median, still above threshold on release). So the sleeve comes off only while the set stands in its stand;
- `PortGrip_n`: the rubber round the spike: when the spike's tip enters the marked port, a D6 joint world → drip set is made, every axis free, with
  velocity-0 drives capped at the hidden force along z (Coulomb friction), 5 N sideways, 0.15 N m about each axis; off when the spike is out;
- `VentHinge`, `VentLatch`: the lever's hinge (revolute, 0–30°, friction 0.015 N m) and the latch that holds it shut (fixed joint); release requires net downward contact on the lever (0.1 s median and still pressing);
- `RollerSlide`: the roller's prismatic joint with a velocity-0 drive capped at the hidden friction; its upper travel limit is the hidden tube occlusion point. The red end remains fixed. Its contacts with the clamp body are filtered.
- Three irreversible material failures use three consecutive 30 Hz rows. Radial squeeze over 42 N splits the sleeve, downward lever load over 20 N at ≥28° cracks its hinge, and forward axle load over 42 N within 0.25 mm of bottoming shears the axle. Each marks the affected part visually and latches a failure in the record. A cracked vent hinge or sheared axle disables its guide joint and restores contact with the housing. The split sleeve retains its shape.

## 2. Goal sentence
"Make the infusion ready: take the cap disc off the green-banded bottle and the sleeve off the drip set's spike, both into the waste bin, push
the spike through the marked port of the bottle's stopper, open the air vent and close the roller clamp."

## 3. Design intent
A chain of small ward jobs, each with its own reason for a special tool, in an order the parts dictate: the disc covers the port, the
sleeve covers the spike, the set must leave its stand with a bare spike that nothing may touch. The agent plans five prints in one episode without
resets, carries a part by the only place it may be held and pushes hard through that same grip.

## 4. Why the stock gripper fails (measured)
`controls/stock_only.py` (public scene):
- cap disc: closed on its edge with the fingertips below its underside and pulled up, the fingers slip: it moves 0.00 mm. 70 N per jaw on μ
  0.15 hold at most 21 N, the seal takes 30–45 N. With the tips higher they slip up over the disc and shut above it;
- sleeve: from the front, upright, the fingers stop 49 mm in front of it, tilted 25° 38 mm: two fingertips (15 mm each) and the sleeve (11 mm) are 41 mm
  across, the walls 27 mm apart. One finger alone fits: with the hand level (only by `move_joints`), the other finger outside the walls, it
  pushes down on the knob's ledge and the sleeve comes off (tried once, public scene). The sleeve then stands on the stand's base under the plate,
  where the two fingers do not fit round it; whether they could still bring it to the bin some other way was not tried;
- wings: straight down over the set the hand stands on its head with the fingers' working point 38 mm above the wings (the set is 73 mm tall above
  them, the fingers reach 46 mm below the hand). By the chamber (development, public scene): squeezed with 9, 15 and 21 N it did not leave the stand, only with
  29 N, and it breaks above 6 N;
- clamp: a fingertip (18 x 15 mm) stops on the mouth (7 mm). The vent's recess (5 mm) is narrower still (not simulated).

`controls/wrong_tool.py`: the disc taken off with the reference's claw, then a sleeve puller with arms 10 mm thick: open for the sleeve, the arms stop
on the walls' front edges, 34 mm short; shut, on the sleeve. The sleeve stays on.

Tools of the reference at another's step:
- `sleeve_puller` (4 heights) and `wing_holder` (7 heights) at the cap disc, and a claw whose lips are 2.5 mm thick (3 heights), in development on two
  scenes: closed and pulled up 12 mm, the disc moves 0.00 mm in every try;
- `vent_pin` at the roller (development, public scene): its stem lands on the clamp with the tip 14 mm below the rim, above the roller;
- by their sizes (not simulated): only the puller reaches under the plate beside the set (the holder's upper lips meet the plate and the wings); the claw's fingers (60 mm) and the puller's arms do not reach the
  wings past the chamber; the claw (7 mm thick), the holder (8 mm) and the pusher's blade (8 × 5 mm) do not enter the vent's recess, and the claw and
  the holder not the clamp's mouth.

A different design can do two jobs: a pin 3 mm across and longer than 25 mm would serve the vent and the roller.

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference: T00 → `cap_claw` (PA12
finger pair, at each tip a lip 3 mm deep and 1.3 mm thick) → `sleeve_puller` (PA12 finger pair, two arms 4 mm thick that reach 62 mm forward) →
`wing_holder` (PA12 finger pair, 96 mm long, at each foot a channel with a lip above and one below the wing's end) → `vent_pin` (PA12 flange tool, a pin Ø3 × 14.5 mm) →
`roller_pusher` (PA12 flange tool, a blade 8 × 5 mm, 28 mm long). Five tool changes, five prints, no change back.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `spike_through_the_port` | at the end the spike is in the marked port, the collar's underside within 1.5 mm of the crimp, tilt ≤ 3° |
| `air_vent_open` | at the end the lever turned ≥ 25° |
| `clamp_closed` | at the end the roller ≤ 1.5 mm from tube occlusion |
| `cap_disc_in_the_bin`, `sleeve_in_the_bin` | come off; at the end the middle ≤ 45 mm from the bin's middle in x and in y, ≤ 60 mm above its floor |
| `other_bottles_closed` | at the end their cap discs ≤ 1 mm from where they were |
| `sleeve_wall_whole`, `vent_hinge_whole`, `roller_axle_whole` | median loads within the three material limits in section 1 throughout the episode |
| `spike_sterile` | nothing but the marked bottle and the sleeve ever touches the spike with more than 0.05 N (0.1 s median) |
| `chamber_whole` | robot/tool contacts on the chamber and its head (both jaws together, median over any 0.1 s) never above 6 N; the lever does not count, nor side loads on the recess's walls up to the push on the lever |
| `neck_whole` | the smaller of (the set's and the tool's contacts with the marked bottle plus the rubber's grip whenever the tool presses on the set) and the net force at the wrist, median over any 0.1 s, never above 150 N |
| `other_bottles_untouched` | robot/tool contact with the two other bottles or their discs, measured in the same way, never above 1 N |
| `nothing_dropped` | no contact of a cap disc, the sleeve, the set or its lever with the trolley or the floor (0.1 s median > 0.05 N); a disc or sleeve inside the bin's outline that touches the trolley through the bin's thin floor does not count |
| `released_and_still_1s` | for the last ≥ 1 s the final conditions hold, no robot/tool contact with any part, nothing attached, each part moves ≤ 2 mm |
| `physics_integrity` | all seven parts dynamic with gravity at the end; only declared joints on them |

## 8. Stages
Cap disc in the waste bin → sleeve in the waste bin → spike through the marked port → air vent open → roller at tube occlusion → done. A stage is a
state of the world, so jobs done in another order count when their turn comes.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(310000 + seed)`): every station's place (± 8 to 10 mm in x and y), the turns of the bottle holder (± 3°), the stand (±
6°) and the clamp (± 20°), which bottle has the green band, how high the bottles stand (8 mm), the port's side of the stopper (0–360°), the roller's
start (6 mm). Hidden: the tube pinch point (uniformly 4–20 mm before the red end), the five forces and the spike's length listed at the top, uniform in their ranges.

## 10. Assets and licences
Everything on the trolley and the room round it is authored by the scene (this repository, CC-BY-4.0); the room is that of
`prepare-the-injection-tray`, the cap's and the press fit's mechanisms follow that task and `strip-the-pulley-shaft`. The sky light is an NVIDIA HDRI
from the image. The Franka Panda is the robot of the platform.

## 11. Risks
- The sleeve is a thin moulded protective cap, the vent a small plastic cantilever against a stop, and the roller axle a pair of moulded trunnions on a disposable clamp. The load limits approximate material failure in these geometries. They are not clinical device ratings. A visible fracture and a latched trace field represent failure; the rigid mesh does not deform.

- Cap, sleeve and latch are joints that let go all at once; the loaded arm then springs on by a few millimetres.
- Thin rigid parts under a 40 N squeeze are hard on the solver: with a 12 g disc, lips thicker than the slot sank in and popped through. The disc
  weighs 40 g (a real one 2 g), is solved with 128 iterations and lies 0.6 mm inside the crimp's edge; no such case was seen after that.
- The rubber is a friction joint, not a deformed solid; a spike that misses the port meets a rigid stopper. When the arm is unloaded after the push it
  springs up by about a millimetre and can take the set with it (reference: collar 0.2–0.6 mm above the crimp; the limit is 1.5 mm).
- The set, the sleeve, the discs and the roller are heavier than real ones, and small parts have raised inertias: solver stability.
- The loads on the bottle, the chamber and the spike are thresholds on the contact log.
- Printed tools are rigid in the simulator: the sleeve puller's 4 mm arms, 62 mm long, would bend a little.
