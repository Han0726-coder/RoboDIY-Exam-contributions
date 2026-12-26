# Loosen the screw under the ledge

| Field | Value |
|---|---|
| Setting / robot | Industrial (maintenance bench) / Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×2 (a short feeler to measure with, then one rung of the wrench ladder); 2 tool changes |
| Hidden property | how far the ledge reaches past the screw (55–83 mm) and how wide the channel from its edge to the wall is (155–175 mm) |
| Author | Yuan Liu |

## 1. Scenario
A maintenance bench: a Franka Panda on a yellow pedestal beside a machine table (top z = 0.700 m), an autoshop HDRI,
and the platform's tool station with its printer. Bolted flat to the table is a **bracket plate**, 260 × 190 × 12 mm,
with four counterbored holes at its corners.

A **hex-head screw** sits in the plate 30 mm off its centre: six flats 8.0 mm across and **3.5 mm tall**, their
underside **1.0 mm above** the plate's top face with a bearing face filling that gap, so the top of the head stands
4.5 mm proud. The size across flats, the head's height and that gap are in the instruction; the bearing of the flats
varies per scene (the privileged mode reports it), and a hex repeats every 60°.

That 1.0 mm is not cosmetic. Flush colliders between a static body and an articulation link jitter, and
`loosen-recessed-hex-bolt` puts the same 1.0 mm under its own hex for the same reason. The bearing face itself is
visual: what stops a socket lowered too far is the **plate**, which the socket's rim reaches after 4.5 mm of descent
while its cavity is 6.0 mm deep.

Over the screw reaches a **ledge**: a steel shelf 150 mm long and only **60 mm wide**, 8 mm thick, carried by **one
upright** at the shelf's own −x end (37 to 65 mm from the screw's axis) and cantilevered so that it covers the screw, open on its +x, +y and −y sides.
Its underside sits **38 mm** above the screw head's top face and that height is **published**: it is the premise,
not the secret. What is hidden is how far the shelf reaches past the screw (55–83 mm). Beyond its near edge
stands a **wall** 16 mm thick and 120 mm tall; the gap from that edge across to the wall is the second hidden
length (155–175 mm). The shelf is narrow for a reason given in §3.

Declared mechanism: **the thread**. The screw is the link of a fixed-base articulation; a revolute joint on its axis
carries an angular drive with zero stiffness, damping 100 N·m·s/deg and a torque limit equal to the thread's friction
torque (0.35–0.60 N·m; the privileged `observe()` reports it), plus a one-sided stop 0.3° past the seat in the tightening
direction.
**No axial travel is modelled**: there is no pitch, the screw turns in place, and removal is neither possible nor
judged. Which way it loosens differs from seed to seed: the privileged mode reports it, in the standard mode the screw
shows it (it does not turn the other way).

## 2. Goal sentence
"Turn the hex-head screw in the bracket plate one full turn in its loosening direction."

## 3. Design intent
**Where the tool's own axis may go.** Every other recessed-fastener task in this repository limits how *wide* or how
*deep* the access is, and every one of them is answered by a long thin tool on the fastener's own axis, with the hand
above the opening. Here the opening is wide and shallow and the axis is the thing that is denied: the Franka's
fingertips are 113 mm below the wrist flange, so a coaxial driver wants 113 mm of clear height above the head and
has 38 mm. Lengthening the shaft moves the hand *up*, into the ledge. The torque has to arrive on the screw's axis
from a hand that is not on it.

The second half is **measure then print**, and it rests on the arm's length being bounded from *both* sides by two
**independently drawn** hidden lengths:

- how far the shelf reaches past the screw, 55–83 mm, sets the **shortest** arm that gets the hand out from under it
- how wide the channel from that edge across to the wall is, 155–175 mm, sets the **longest** arm the fixture allows
- and a third bound, **stated in the instruction**, is the robot's own: past a **132 mm** arm it cannot hold the run-in
  pose at all (`channel.arm_window_mm` in the scene's spec, which no mode reports, is the lesser of the fixture's upper
  bound and this one). On 96 of 202 seeds it is the robot's bound that binds, which is why it is published rather than left to be discovered: a solver cannot
  measure it with a stop, and an unpublished bound would make those seeds unsolvable from what the task reports.

Measured over 202 seeds, the shortest arm some seed demands is 123.2 mm and the longest another allows is 107.7 mm,
so **no single arm length works everywhere** while the hand is lower than the wall's top. (A tool that
reaches more than about 107 mm below the hand keeps the hand above shelf and wall; then only its column has to pass between them.) The narrowest window any seed leaves is 8.6 mm wide, 2.2× the 4 mm pitch of the reference ladder.
Both figures moved the unfavourable way in round nineteen, from 134.5/111.5 and 11.5 mm, when the robot's own
132 mm bound began to be published and the hidden reach was narrowed to 55–83 mm so that no seed's lower bound
could cross it. The 15.5 mm that still separates the two is what makes the measurement necessary; the price of
publishing the bound honestly is that the gap, and the window, are smaller than they looked.

**The two bounds take different clearances, and getting that wrong is the most expensive mistake this task has
made.** On the shelf's side the clearance is the hand's half width plus margin, 35 mm: the Franka hand is 63 mm
wide, as `cap-from-under-bread-bin` measured and states, and its 47 mm from hand face to fingertip agrees with
`printer.md`'s 113 − 66. That number is right there — round eight ran in under the shelf with a 112 mm arm
against a 103.2 mm lower bound and the ledge read 7.71 N.

On the **wall's** side it is **104.0 mm**, read from the robot asset: `Assets/Robots/franka/Franka.usd` in the
public `RoboDojo-Benchmark/RoboDojo` dataset that `build.py` pulls the arm from, prim
`/panda/panda_hand/collisions/collisions`, 203 points, which in the hand's own frame spans

| axis | extent | |
|---|---|---|
| x | −31.6 … 31.6 mm | 63.2 mm — the 63 mm the cards publish, to 0.1 mm |
| y | −104.0 … 100.4 mm | **204.4 mm — stated nowhere before this task** |
| z | −25.9 … 66.0 mm | 92.0 mm |

**The hand is not square, and that is the whole of it.** Edge-on past the shelf's corner it needs 35 mm;
facing the wall it presents 104 mm. The fingers carry their own colliders (52 points, 26.4 mm) and `env.py`
names them `tool:T00`, so 104 mm is the hand body alone — exactly the thing a `robot:panda_hand|wall` contact
reports. Round twelve's largest flange-to-wall distance at a 990 N contact was 106.6 mm, which agrees with the
asset to within the 1 mm contact offset.

This one constant has now been wrong **four** times. 25 mm, guessed, made the window **negative** at the tightest
seed while every invariant still passed, because a guess that moves both bounds together is invisible to a check
on their relationship. 35 mm, looked up in a merged task, was right for the shelf and wrong for the wall, and
with it the window was **empty on all 202 seeds**: no arm both reached under the shelf and kept the hand out of
the wall, so two GPU rounds loaded it whatever the solution did — one of them with the screw turned 409° and
every screw predicate passing. The generalisable lesson is the one the second miss did not teach: a clearance
taken from a body's stated width is not the clearance that body needs while an arm swings it, and only the
contacts say which.
Each is
measurable on its own, by a guarded horizontal stop — one onto the shelf's near edge, one onto the wall — and
neither can be computed from the other, which is why both are drawn rather than one.

An earlier draft of this task hid the headroom instead, and it did not work: the headroom bounds a bit's length
only from **above**, while the floor under it is published, so the shortest bit that reaches the head was a free
pass at every seed and the hidden number was decoration. A hidden length forces a measurement only when it moves
a bound that the solver cannot satisfy by going to the other extreme.

**Why the drive is an external hex.** It was a 1.6 mm slot in the first draft, and the slot could not work, twice
over.

*It could not exist.* A scene body's collider here is one **convex hull per mesh** (`author.make_collider` applies
`convexHull`), so a recess cut into a scene body is not there as far as physics is concerned: the head's own hull
closes over it. The slot, and the two walls placed beside it to take the torque, were all inside the head's hull.
The drive feature bore nothing, and the only thing a bit could have pushed on was the head's top face — which
would have made the task "press something flat on the head and rub", with no tool design in it at all. A **male**
hex prism is its own convex hull, so its flats are exact. `loosen-recessed-hex-bolt` makes the same choice, and
for the same reason. The solver's tool may still be female: the printer runs a CoACD decomposition
(`printer.py:159`) tuned, in its own comment, so that cavities keep their shape.

*It could not be aligned.* Measured on the public seed, the wrist holds a band of hand bearings only **126° wide**
(−53.8° … +72.2°, the same for a 100 mm arm and a 132 mm arm, so the limit is the wrist and not the reach), and the
upright shadows 60–75° of the circle, leaving **104–120°** usable. A drive that repeats every 180° has no aligned
bearing on most seeds, and no fixture layout repairs that, because 126 < 180 before any shadow is counted. A cross
(90°) would leave 13° of margin, which is less than the band moves from seed to seed. A hex (60°) leaves 43°.

The lower bound is the shelf's **corner**, not its near edge. The grip point travels a circle about the screw as
the driver sweeps, and rounds that corner at `hypot(reach, half width)`. An arm sized off the edge clears it
straight ahead and fouls it through most of the circle: geometries tried that way swept 50–100° of the 360° the
task needs. That is why the shelf is only 60 mm wide — narrowing it pulls the corner in far enough that the
window can contain it. The worst of 202 seeds now leaves 288° contiguous.

**Nearest tasks here and what separates them.** The repository has nine fastener tasks:
`loosen-recessed-hex-bolt`, `loosen-nut-in-counterbore`, `wing-nut-in-a-recess`, `hold-bolt-and-tighten-nut`,
`nut-into-the-hex-pocket`, `screw-from-behind-the-card`, `replace-valve-cover-gasket`,
`valve-service-with-vent-plug` and `fixture-changeover-with-clamp-bolt`. In **every one of them the tool's axis is
the fastener's axis** — a socket goes straight down a pocket, and the limit is the pocket's width and depth. Zero of
them redirect torque through 90°. The motion differs too: the wrist cannot simply spin, because the hand is off the
screw's axis and has to travel an arc around it, in strokes.

The closest is `loosen-recessed-hex-bolt`, and after the change above it now **shares this task's drive feature**:
an external hex, met by a printed socket. That overlap should be read for what it is. It is not a design choice
either task made for its own sake — it is the only exactly-representable drive the platform offers, for the
collider reason above, so any task in this family that wants torque transmitted through real geometry arrives at
it. What the two tasks are *about* is the obstruction, and there they are opposites:

| | `loosen-recessed-hex-bolt` | this task |
|---|---|---|
| the axis | **permitted**, and long: a 28 mm pocket 55–68 mm deep | **denied**: 38 mm of the 113 mm the hand needs |
| the answer | a long thin socket **down** the axis, hand above the opening | a socket on an arm, hand **never** over the head |
| hidden | the hex size and the thread hand — *what the tool must fit* | two lengths bounding the arm both ways — *where the hand may stand* |
| the turn | the wrist spins on the fastener's own axis | the hand travels a 288° arc about an axis it is not on |
| failure if guessed | the socket does not fit the head | the arm fouls the shelf's corner, or the wall |

So: same fastener, same drive, and the tool a solver prints for one is useless for the other. If a reviewer reads
that as one idea submitted twice, this task is the one to drop — it is the newer of the two.

## 4. Why the stock gripper fails (measured)
Stated honestly: reach is not the problem and grip is not the problem. The closed fingertips are 18 × 30 mm and the
head is 8 mm across flats, so the fingers cannot close on the flats without the ledge taking the hand first, and
nothing of them keys into a hex — but that alone would be answered by printing a socket, which is what the other
recessed-fastener tasks need. The binding fact is the 113 mm the hand needs above the screw against the 38 mm the
ledge leaves, which no shaft length changes.

`controls/stock_only.py` (the stock fingers' best attempt, graded 0) and `controls/straight_driver.py` (a printed
hex socket of exactly the right size on the screw's own axis — the tool every other task in this family would want,
and the same cup the reference uses, only mounted straight) are measured in §11. The second is the sharper of the two: its socket is *right*, and it still cannot be used.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s charged on the first mount of each). The
reference uses two printed designs and two tool changes, as the header row says: a short feeler to measure with, then
one rung of the wrench ladder, the feeler handed back before the rung is printed. A `finger_pair` mounts on the finger
carriage with its own y = 0 on the gripping plane; a `flange_tool` mounts rigidly on the wrist flange. No change-back
is required.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

**Before platform 0.5.0 it solved 14 of 20 held-out seeds.** That is the number to hold this task to, not the gate: the gate runs every
one of its six episodes on the public seed (`run.py:279`), so it cannot speak for any other scene. The per-seed
table, the three failure mechanisms and the one failure that is a defect in the reference rather than in the task
are at the end of §11.

## 7. Success predicates
Ten, all of which must hold; the same numbers as instruction.md.
- `screw_loosened` — the screw's net rotation in its loosening direction is ≥ **360°**. The scene module signs this
  per seed, so a positive number is always the loosening direction
- `turned_by_the_tool` — of that net rotation, ≥ 360° must have advanced **while a robot or tool contact was bearing on
  the screw above 0.5 N**, with the tool's working point at least half the flats' height below the top of the head. Rotation that advances with nothing touching the screw is not credited. The thread has a
  friction torque and no pitch, so a screw nudged by a stray contact would otherwise count. Judged is the smaller of the
  credited forward sum and the net rotation less the uncredited forward sum, so degrees wound back do not count twice
- `not_wound_back` — the longest unbroken run in the *tightening* direction is ≤ **20°**. Small reversals are the
  seat's own stop and the tool re-indexing between sweeps; a large one means the count was padded by winding back and
  re-loosening
- `ledge_undamaged` — the robot and its tool never press on the ledge (shelf and upright) with more than **120 N**: the
  push on it (`N` of the contact rows, averaged over 1/30 s, added up over the pairs), as the median over any 0.1 s
- `wall_undamaged` — the same on the wall, **120 N**
- `plate_undamaged` — the same on the bracket plate, **120 N**
- `released` — no robot or tool contact of 0.5 N or more on the screw at the end
- `still` — the screw under **0.10 rad/s**
- `held_released_and_still` — turned, released and still at every sample of the last ≥ **1.0 s**
- `physics_integrity` — the screw dynamic, the thread the only declared joint referencing it, no pose writes after
  reset

## 8. Stages
1. **driver under the ledge** — the TCP is under the shelf, ≥ 2.0 mm below its underside: the tool is in the gap at all
2. **socket on the flats** — a robot/tool contact bears on the screw above 0.5 N, with the TCP at least half the
   flats' height below the top of the head
3. **screw turned one full turn** — 360° in the loosening direction
4. **done** — every predicate holds

## 9. What varies between seeds
- How far the shelf reaches past the screw, **55–83 mm** (hidden), drawn continuously — the arm's lower bound
- The channel's width from that edge to the wall, **155–175 mm** (hidden), drawn independently — the fixture's
  upper bound. The robot's own **132 mm** bound is fixed, stated in the instruction, and binds on 96 of 202 seeds
- The headroom under the shelf is fixed at **38 mm** and **reported**: it denies the screw's axis to any coaxial
  driver, which is the task's premise, and it is no longer what has to be discovered
- The thread's friction torque, 0.35–0.60 N·m, and which way it loosens — reported in the privileged mode
- The bearing of one of the head's flats, 0–60° (a hex repeats every 60°), reported in the privileged mode
- The plate's position (±20 mm) and yaw (±10°), reported in the privileged mode

The fixed cameras do not follow the seed: `gap` looks in from the open side, level with the ledge's underside, and shows
the screw, the shelf's near edge and the wall; `top` looks under the shelf's long side at the head.

## 10. Assets and licences
Own geometry (table, pedestal, bracket plate, screw, ledge, walls, floor) authored in `scene.py`. From the platform
image: the Franka (Apache-2.0); ambientCG Metal009 and Metal029 (CC0); NVIDIA Skies `autoshop_01_4k.hdr` (NVIDIA
Isaac Sim additional software and materials terms).

### Faults found by running the measurement against the geometry, not by reading it

The reference's first measurement was designed, read twice, and sent to a GPU without anything ever checking that
it measures: the local stand-in answered every `move_hand` with "reached", so a probe that began on the wrong side
of the wall looked perfect. On the first real episode it reported a **124 mm reach on a 61 mm shelf** and printed
nothing. A geometric model of a guarded stop, built from the scene's own spec, then found all of this in seconds:

| fault | what it did | why no earlier check saw it |
|---|---|---|
| the probe began at a fixed 150 mm, beyond the wall | the wall stood between the probe and the shelf | the stub always "reached" |
| `PLATE_LOCAL_SCREW_X` is mm, multiplied as if metres | datum at -29 870 mm | both operands are floats; nothing is out of range |
| the edge probe ran 12 mm **below** the shelf | sailed under a face only 8 mm tall and reported no contact | the stub has no geometry to miss |
| the drive was a slot cut into the head | the head's convex hull closed over it, so the slot and its two torque walls bore nothing: a bit could only press on the top face | the gate reads `reward == 0`, and a control that never engaged scores 0 too |
| the slot needed 180° of alignment | the wrist holds 126°, so most seeds had no aligned bearing at all | no local check knew what the wrist could reach; it took three rung diagnostics on the pod |
| the stand-in's `move_hand` returned no `reached` | the one field whose absence caused three separate pod faults; a program that reads it looked broken locally, one that ignores it looked fine | the stand-in was written from memory of the API, not from `api.py` |
| the blind control guessed a **middle** rung | 124 mm is admissible on both gate seeds, so the control scored 0 for its other reason while claiming the length was why | "scored 0" was read as "failed as stated" |

The model leaves the probe's own reach `h` a free parameter, because a program that calibrates correctly must
land on the same rung for every `h`. Sweeping it over 4-20 mm across 102 seeds (306 runs) is therefore a test of
the calibration, not of one guessed number.

Two scene faults surfaced with them. The wall was based at the plate's top face while standing at local x
171-225 mm, past the plate's own edge at 130 mm, so it **floated 12 mm above the bench on every seed**; it now
stands on the bench. And `_lbox` rotated each fixture's *position* by the seed's yaw while leaving the box
axis-aligned, so the published `yaw_deg` was a number the geometry did not honour -- a solver probing along the
reported heading would have met a face square to the world. The fixtures are now children of one yawed frame.

### The station's opening is wider here than usual

The hand goes into the station turned by 90°, so a tool may reach only half the opening less 3 mm to each side of the
hand. The usual 250 × 150 mm lets 122 mm out along the tool's y: an arm of 115 mm with its socket. But the shortest arm
that clears the shelf is up to 123 mm, so on about a third of the seeds no admissible arm could be mounted at all, and
before platform 0.5.0 a tool that was too wide jammed in the opening. This task's station is **320 × 150 mm**: 157 mm
along y (72 mm along x), which lets every arm up to the robot's 132 mm in and out. `./robot spec` reports the reach.

The reference measures with a 60 mm **feeler**: the same bit on a short arm, carrying a thin probe plate whose own face
is the TCP.

This is also why nothing on either tool reaches past its working point. With the feeler's post overhanging the probe
by 6 mm, the feeler read the wall -- tall enough to reach the post -- 6.3 mm near, while reading the shelf -- short
enough that the post passes above it -- true to 0.7 mm. A gauge whose offset depends on how tall the thing it
touches is is not a gauge. The rungs are never used as gauges, but they follow the same rule: each one's arm stops
exactly at its socket's own outer flat, so the widest thing on the tool is the working feature itself.

## 11. Risks

- **Lowering the thread torque does not open a gripper route, and the reason is geometric, not a torque margin.**
  The torque went from 0.9–1.8 to 0.35–0.60 N·m after six rounds stalled at 85–90° of 360: at 1.234 N·m the arm
  had to build ~22 kN on the hex to break static friction, and a stroke that could not build it turned the screw
  under a degree. The question that change raises is whether stock or printed fingers can now turn the screw
  instead, and the answer is no, twice over. Put the fingertips on the head and the hand's lower face — 47 mm
  above them — sits **9.0 mm inside the ledge**, which is the same 113 mm-of-headroom argument that forbids a
  coaxial driver. And a printed finger long enough to reach under the ledge is derated by its own lever
  (`printer.md`: 70 N × min(1, 60 mm / tcp_z)), so an 80 mm finger makes 0.218 N·m, a 110 mm one 0.159, a 140 mm
  one 0.125 — all under the 0.35 N·m low end, and *getting worse the longer the finger has to be*. The
  derating works for the task here. The difficulty was never how tight the screw is; it is the ledge denying the
  axis, two hidden lengths bounding the arm from both ends, and a 60° alignment inside a 126° wrist band.

- **The loosening sign is not a matter of taste, and this task had it inverted on every seed.**
  `extra_state()` returned `-sign * net`, so a left-hand seed genuinely loosened 41.88° reported **−41.88**
  against a **+360** threshold: no amount of correct robot work could have satisfied the verifier, on either
  hand. Four GPU rounds passed without seeing it because rounds 1–3 never produced a real turn to put a sign
  on. Three independent sources fix the direction — this scene's own dead stop (which sits past the seat in the
  *tightening* direction, so the hand with the large travel is the loosening one), `loosen-recessed-hex-bolt`'s
  own `sgn = -1.0 if hand == "left" else 1.0`, and the physical convention that a right-hand screw loosens
  counter-clockwise. `check_sign.py` now reads the joint's per-hand limits and the expression `extra_state`
  applies, both out of `scene.py`, and asserts they agree for both hands; it was tested by putting the minus
  back, which it reports as two failures.
- **Ranking the next flat by clearance starves the sweep.** Round four seated at the flat furthest from the
  upright, which after 40° of turning sat 12° from the wrist's limit: strokes three and four gained 1° each and
  the oracle stopped on two stalls. A flat 60° away had **72°** of room at the same moment. The oracle now ranks
  candidates by how many sweep steps remain, breaking ties on clearance, and learns the arm's refused yaw edges
  within the episode instead of trusting `_yaw_ok`, which only models `api.py`'s ±170° refusal.
- **A field can exist in the trace and not in the observation, and reading the wrong one is silent.**
  `screw_loosened_deg` comes from `extra_state()`, which `env.py:290` merges into the trace row builder and
  nowhere else; `observe()` has never carried it. The oracle read it from `observe()`, so a stroke that turned
  the screw **38.13 deg** captioned itself "0 deg loosened", was counted as a stall, and ended the episode. The
  runtime stand-in published the field too, so no local check could see it — the same shape as the invented
  `tcp_xyz` in the stage test, one artifact's key read off another. `check_obs_keys.py` now builds the
  observation's key set from `api.py`'s own dict plus the task's `privileged_observation`, reports a read of an
  `extra_state` key as its own distinct kind of miss, and was tested by putting the bad read back.
- **One stroke is about 40 degrees.** The wrist band is 126° and the upright closes most of what is left, so a
  full turn needs roughly nine seat-sweep-lift cycles. A reviewer timing this task should expect that, not four.
- **A guard tight enough to protect the fixture is too tight to seat a socket.** The second GPU round descended
  with `stop_on_contact_N=6.0` and stopped at 0.7166 m — the head's own top face — at 17 N, then swept against
  that face at 26–162 N and turned the screw **0.000°** for the whole episode. The geometry was innocent:
  stepping the head into the cup at the bearing the program picks gives 0.0000 mm³ of interference at every
  depth and tolerates 2° of phase error, which `check_fit.py` asserts for all nine rungs.
  **That sentence was false when it was written, in two ways, and round 21 found both.** `check_fit.py`
  defaulted its design list to `[]` when given no argument — which is how `checks/README.md` documents running
  it — so it asserted nothing at all and printed `problems: 0` over an empty table. And it measures the
  *design's* geometry, where the nominal cavity is a clean hexagon; Isaac collides against a CoACD
  decomposition of it, which is where this task's socket actually failed. The nominal fit was innocent and
  the printed one was not. A hex entering a hex spikes on first graze; the press limit
  has to clear that spike, and the plate takes the overtravel after 4.5 mm anyway.
- **A contact on the screw is not a witness that a tool is on the flats**, and `on_flats` took it to be one, so
  stage 2 fired on that run while nothing could carry torque. The predicate now also requires the working point
  to be at least half the flats' height below the top of the head. Correcting it moved this task's measured
  stage progress **down**, from 0.5 to 0.25.
- **The wall's force cap was judged but never stated.** `wall_undamaged` has capped it at 120 N since the wall
  was added, `instruction.md` listed only the ledge and the plate, and the second round broke it at 205.9 N. A
  solver had no way to know the cap existed — the same defect this benchmark's own review caught in
  `yl_plate_capture`, reproduced here. `check_task.py` could not see it because three caps share the value
  120.0 and two mentions looked like enough; it now counts occurrences against the number of keys sharing a
  value, which is also how it found that `seated_frac_of_head` was being "stated" by the sentence about
  `engaged_force_N`.
- **A collider on the threaded shank destroys the task, silently.** The first GPU run had one. The shank is drawn
  where a threaded shank belongs — down through the plate — so its collider and the plate's overlapped by the plate's
  full 12 mm. PhysX pays a penetration off through whatever axis is free, and a revolute joint about Z leaves exactly
  one: the screw went 0 → −107° in a single 1/30 s step during `settle`, thrashed between −2811° and +1248°, and
  came to rest wound 2234° the wrong way — all before the program had issued one command. Every local check was about
  what the program did, and the program had not started, so none of them could see it. `loosen-recessed-hex-bolt`
  gives its bolt no shank collider for the same reason. `check_spawn.py` now asserts that the screw link carries
  exactly one collider, the head's, and that the head clears the plate; it was tested by putting the fault back.
- **A stage predicate that reads a key no row carries can never fire.** `under_ledge` read `row["tcp_xyz"]`; the
  trace's key is `tcp`. 497 of this run's 2833 rows satisfied stage 1 and the gate reported zero stages. The
  synthetic rows in the stage test spelled it the same way, so the test confirmed the invention instead of catching
  it. That test now takes its row template from a real `trace.jsonl` and refuses to run if a key `verify.py` reads
  is absent from it, and `check_trace_keys.py` audits every row and spec key the verifier touches against a real
  episode.
- **The ledge is the whole task.** Bolt it down lower and nothing fits; raise it past 113 mm and a straight driver
  solves the task; give it a second upright and the shaft can no longer sweep. `scene.py` states this as a
  load-bearing invariant at the top of the file, and the scene's own test asserts that every seed's headroom stays
  below the 113 mm a coaxial driver would need — a prose invariant would not have caught a later widening.
- **A side wall would not do this job**, and the first sketch of this task used one. A wall beside the screw stops
  nothing: a shaft is thin and the hand stands above the wall's top, which is exactly how `loosen-recessed-hex-bolt`
  is solved. Only headroom binds.
- **The sweep is bounded by the wrist, not by the upright — and this corrects what this card used to say.** The
  figure here used to be 275° of contiguous bearing, computed from the scene's constants, with the conclusion that
  one full turn needs the bit re-indexed once. That was geometry only, and the geometry is not what binds. Measured
  on the GPU: stepping the hand round the screw's axis reaches between yaw −53.8° and +72.2°, **the same two numbers
  at a 100 mm arm and at a 132 mm one**, so what runs out is the wrist, not the reach. This seed's upright closes 83°
  of that 126° band, so a stroke sweeps about 70° and nets about 58° of turn. A full turn takes **six or seven**
  seat–sweep–lift cycles; the reference run took seven and reached 409°.
- **A press cannot seat a socket that has slid off the head, and pressing harder is how it slides.** Measured at
  the first seat of three episodes with the arm in the same pose to 0.7°: a 112 mm arm pressing 55 N held 0.07 mm
  off the screw's axis and the cup went in; a 116 mm arm pressing 55 N sat 1.5 mm off, and raising the press to
  90 N drove it to 7.9 and 9.2 mm — off an 8 mm head altogether. `move_hand` returns the achieved `tcp_xyz` and
  a `tracking_lag_mm`, so a solver can see this; reading only the height calls a miss a failed descent and
  answers it with more force. The two failures want opposite things — an entry graze that stayed centred needs
  more force, a cup off the axis needs a lift and another approach — and the returned pose is what tells them
  apart.
- **A printed socket must have its corners relieved, and the reason is the collision mesh, not the metal.**
  *(Read the round-21 bullets at the end of this section first: the premise of this one is right and every
  measurement in it was taken with the reliefs on the wrong bearings, so the counts and the per-rung verdicts
  below describe a cup that was never built.)* Isaac
  collides against a CoACD convex decomposition of a printed tool, and a hexagonal *hole* does not survive one
  intact: a hull holding material beside two adjacent flats is convex, so its closure cuts across the notch
  between them. With the reference ladder's nominal 0.231 mm corner gap, hulls ate 0.4–0.6 mm and **twelve of
  eighteen rungs were blocked** — the cup pressed 177.9 N on the head's top face without descending a micron,
  with the bearing correct to 0.2°. The one rung that had ever reached the simulator before was among the six
  that happened to decompose cleanly. **Correcting that, with the artifact in hand:** reading the hulls out of
  the `tool.usda` the printer writes, the rung that seats twice and the rung that never seats both leave 0.418
  and 0.419 mm of corner interference — identical. The decomposition was never the difference between them; the
  check that said otherwise was judging intruded *volume* against a fixed threshold, and volume scales as length
  cubed. What the decomposition does reliably eat is the **lead-in**: a chamfer at the mouth is the feature a
  solver needs most and the one most easily absorbed, and without it a head 0.4 mm oversize at the corners lands
  on the rim instead of being guided in. Size the chamfer against the printed hulls, not the design — 1.5 mm of
  opening over 2.0 mm survives, 0.9 mm over 1.2 mm does not. **The printer's report does not reveal any of
  this** — correcting what this card said a moment
  ago: the hull/part volume ratio reads 1.001–1.004 whether the socket is clear or blocked, because the slivers
  are a thousandth of the part. A solver has no reading that shows it and will meet it as "the socket will not go
  on", which is why it is written here. Truncating the head's corners instead does not help at any hex size: the
  bite is proportional (0.65 mm at 8 mm across flats, 1.39 mm at 17 mm), so clearing it needs 12% off the corner
  radius at every size, which leaves 27–46% of each flat — `loosen-recessed-hex-bolt` truncates 1%.
- **A stroke carries no force guard, and cannot.** Peak contact on `screw|tool` is 18.4 kN — the hex corners set
  that, not the thread torque — so any cap low enough to protect the 120 N fixtures stops the stroke on the screw
  itself. Protection has to be positional: the reference solution probes the wrist's edge **before** the cup is
  engaged, unloaded and with a 60 N guard, and keeps every stroke inside it afterwards. The eighth GPU run taught
  this: it turned the screw 409° with all three screw predicates passing and still scored 0, because the sweep's
  guard tested api.py's ±170° refusal instead of the edge the episode had already learned, and so overstepped once
  per stroke — 386 N on the wall, 670 N on the plate. A solver that sweeps blindly meets the same two caps.
- **The wall used to bite before the wrist did — and that turned out to be a scene fault, not a task feature.**
  Through rounds eight to twelve the wall loaded even on steps that *reached*: removing every overstep from round
  eight leaves the plate clean and the wall still at 291 N, with 0 N at yaw −36 and above and 146–409 N from −42
  down. That was read as "the usable sector is narrower than the wrist band and has to be found by touch", and a
  probe was built for it. **The real cause was `channel.hand_wall` = 75.9 mm.** With the hand's measured 104.0 mm,
  the window on gate seed 11 was *then* [103.2, 104.5] mm while the reference had printed 116 mm (with the channel since widened to 155-175 mm it is [101.5, 127.6]) — the scene was handing
  the solver an upper bound 44 mm too high and then judging it for taking it. At 130–150 mm the window was in fact
  **empty on 153 of 203 seeds**: for three quarters of its own seed set the task was unsolvable.
  With the channel at 155–175 mm and the clearance read from the asset, the window is a guarantee rather than a
  hint — `arm · cos(bearing) < reach + channel − 104` is worst at bearing 0, which is where the bound is set, so
  an arm inside the window with 3 mm to spare clears the wall at every bearing (a corner of the hand comes up to
  2.4 mm nearer a few degrees off). The reference still walks the sector unloaded with a
  60 N guard, because the **wrist's** travel is genuinely unknown, but a contact stop on that walk is now reported
  as a bug rather than absorbed as one limit of three.
  What made all of this findable at all: **every over-cap row in round eight was in flight under an unguarded
  command; no guarded move exceeded 120 N all episode.**
- **Friction on the head's top face does not turn the screw.** The depth condition of `turned_by_the_tool` reads the TCP,
  which the solver declares, so a pad with its TCP below its face would meet it. Tried with a TPU pad and a TPU ring at up
  to about 230 N, on 0.443 and 0.355 N·m threads: 0°. `controls/pad_on_top.py` keeps the attempt.
- **What each control actually did at the gate, measured, including the part its docstring does not
  claim.** A control has to score 0 *for the reason it states*; "scored 0" is not the same thing, and
  this task has already been bitten by that — the gate's own test is `reward == 0.0 and not
  infra_error`, which **a crash satisfies**, and `blind_arm` once crashed at its gate and was recorded
  as a pass. So here is the whole picture of the 2026-12-21 gate rather than the two predicates each
  docstring names. Forces are the **0.1 s window median the predicate judged then** (`F`, all contact forces added up;
  since platform 0.5.0 it judges the push `N`, which reads lower), with the raw
  single-row peak after the slash; this card used to print the peaks alone, which reads as four times
  worse than what is actually judged. Stage 1 did not yet ask that the TCP is under the shelf; with that rule
  `blind_arm` and `stock_only` reach 0/4.

  | | stages | screw turned | ledge N | wall N | plate N | prints | actions |
  |---|---|---|---|---|---|---|---|
  | reference ×2 | 4/4 | 393.60° | 6.7 / 15.9 | 20.7 / 28.0 | 0.0 / 0.0 | 2 | 329 |
  | Harbor nop | 0/4 | 0.00° | 0.0 / 0.0 | 0.0 / 0.0 | 0.0 / 0.0 | 0 | 0 |
  | `straight_driver` | 0/4 | 0.00° | 16.9 / 57.2 | 0.0 / 0.0 | 0.0 / 0.0 | 1 | 19 |
  | `blind_arm` | 1/4 | 0.00° | **153.4** / 210.6 | 81.0 / 81.6 | **214.6** / 234.8 | 1 | 17 |
  | `stock_only` | 1/4 | 0.00° | **537.9** / 562.4 | 0.0 / 0.0 | 0.0 / 0.0 | 0 | 35 |

  Against a 120 N cap on all three fixtures. Every control fails `screw_loosened` and
  `turned_by_the_tool`, which is what each docstring predicts; two of them **also** break a fixture,
  which none of them claims. Each premise below was read off that control's own episode, not off its
  docstring:

  - `blind_arm` printed `ra132` and captioned *"Stopped 205 mm short of the screw's axis"*. 132 mm is
    the ladder's longest rung and seed 11's window is **[101.5, 127.6] mm**, so the guess is 4.4 mm too
    **long** — over the wall side, which is the side whose bound carries no margin (`HAND_WALL` =
    104.0 mm is the hand collider's own reach, read from `Franka.usd`). The 153 N on the shelf and
    215 N on the plate are that interference, so the premise holds. **This corrects what this card
    said through round twenty**, when the control guessed 100 mm: it then reached 2 of 4 stages and the
    card concluded "reach survives, rotation does not". With the guess at the other end of the ladder
    the cup never arrives at all, stage 2 does not fire, and that conclusion describes a control that
    is no longer there.
  - `stock_only` printed nothing — that *is* its premise — then tried the screw's own axis, a side
    pinch of the head, and wrist bearings at +120°, 0° and −120°, reporting `loosened 0.0 deg` after
    each. It ground the bare fingers on the shelf at a **537.9 N** median, the largest median fixture
    load in this task's records. Its docstring says bare fingers cannot turn a recessed hex; it
    does not say they wreck the shelf trying, and a solver is better off knowing.
  - `straight_driver` is the clean one, and its docstring is the only one that named a force predicate
    in advance ("the guarded stop should keep `ledge_undamaged` true — if it does not, that is worth
    knowing and is reported either way"). It stayed true at **16.9 N**, captioning *"Stopped with the
    cup 46.5 mm above the head"* and *"The hand is on the shelf; its underside is at 0.7545"* — the
    113-mm-of-clear-axis argument, measured inside the episode rather than asserted beside it.

- **A guarded stop can overshoot its guard by more than ten times.** In `blind_arm`'s trial a
  `stop_on_contact_N=10.0` move came back with `contact_force_N: 119.3`; at a lower speed the same
  episode's 8 N guard stopped at 11.8 N. The guard is a trigger, not a cap, and the overshoot scales
  with speed. The reference therefore probes at 0.01–0.04 m/s, and every number it reads from a
  guarded stop is a position, never a force.

- The thread has **no pitch**. That keeps the task honest about what it judges (turns, not removal) but it also means
  a stray contact can turn the screw, which is why `turned_by_the_tool` credits only rotation that advanced under a
  bearing tool, and `not_wound_back` caps the reverse run.
- `ledge_undamaged` and `plate_undamaged` are separate caps on purpose. The ledge is the thing a solver smashes into
  while feeling for the gap; the plate is what it leans on while turning.

- **The corner reliefs were on the wrong bearings for eleven rounds, and three separate notes measured something
  else while saying they had measured that.** `design.py` placed them at `30 + 60k`, commented "the reliefs, on
  the cavity's own corner directions". Measured from manifold's own output, `cylinder(h, r, r, 6)` puts its
  **vertices at `0 + 60k`** — so every relief sat in the middle of a *flat* and every real corner was left for
  the decomposition to close. Across all nine rungs, at 2.5 mm depth on the printer's own `tool.usda`,
  **32 of 54 real corners were tighter than the head's 4.619 mm corner radius**; the head stopped at 1.535 mm,
  43.9 % of its height, at the only phase where a wrench bears. Round twenty's simulator read 44.9–47.2 % on
  eleven seeds — the same wall, to 0.1 mm, and reproducible on a laptop in seconds.
  Enlarging the relief from 1.2 to 1.6 mm "to clear all eighteen rungs" was enlarging a pocket 30° away from the
  problem. Moving it to `60 * k` and taking the wall from 2.4 to 2.6 mm clears **0 of 54** and reaches full depth
  on every rung, with a ±8° phase window.
- **A wall of 0.150 mm passed `min_wall` for four rounds**, because the misplaced relief reached 6.450 mm under
  the outer hexagon's *flat* at 6.600, and that thin band is under 1 % of the surface. `p1_thickness_mm` reported
  a comfortable 1.281 mm — it is the 1st percentile — and `fraction_below_min` read 0.0093 against a 0.0100
  limit: one sample short of failing. With the reliefs where the corners are, it falls to 0.0000–0.0007.
- **Two of this task's own checks passed the exact fault they were written for.** `check_bore.py` asked for
  corner clearance along `30 + 60k` and flat clearance along `60k` — swapped — so the real corner reading of
  4.358 mm was compared against the flat's threshold of 4.000 and printed as 0.36 mm to spare, while the head
  needed 4.619. Its other column reported its own bisection cap of 8.000 mm, which sits outside the cup, as
  clearance. Round nineteen's pass reads `ra132 … 8.000 4.358 ok`: every number on that line is the wrong
  number. It no longer infers from radii — it lowers the head into the printed hulls, sweeps the phase over a
  full 60° period, and measures the driving phase off the cavity's own flat faces rather than assuming it.
  Both checks have since been run against a design known to be bad, to confirm they fail on it.
- **`check_fit.py` was deriving the cup's axis as `bounding_box()[4] - 6.6`** with the wall hard-coded. Taking
  the wall to 2.6 mm put its test head 0.2 mm off the axis and it reported 0.0320 mm³ of interference on all
  nine rungs — a jam it had invented. It reads the design's own `ARM` now. The pattern across all four of these
  is one thing: **a number that looks derived should be derived, and a check should open the file the simulator
  opens.**
- **A control must fail for the one reason its premise names, and `coaxial_socket`'s did not.** Its docstring
  says "the socket itself is RIGHT … on a head standing in the open it would turn the screw", with the failure
  being that the hand needs 113 mm of clear axis where the ledge leaves 38. But it carried the same misplaced
  reliefs the rungs did, and an inverted lead-in the oracle had already fixed, so it could not have seated
  either. Its cup is now the oracle's cup exactly.
- **Where this leaves the task: the reference solves 14 of 20 held-out seeds, and the six failures are
  three different mechanisms rather than one weakness.** Seeds 21–40, one episode each, every verdict
  read from that episode's own `verifier/result.json`:

  | | seeds | stages | turned | actions per degree |
  |---|---|---|---|---|
  | solved | 21 22 23 27 28 29 30 32 33 34 35 36 37 38 | 4/4 | 370–727° | 0.36–2.76 |
  | budget exhausted | 24 25 31 39 | 2/4 | 225–301° | **3.86–4.28** |
  | arc-starved | 26 | 2/4 | 175° | 2.15 |
  | loosened, broke the plate | 40 | 3/4 | 400° | 0.45 |

  Actions per degree is the statistic that separates them, and it is read straight off each
  `reward.json`. Wall-clock does not separate them: seed 35 **solved** at 768 s and 1027 actions,
  longer than seed 39 which failed. What the four budget seeds share is that they spend 3.9–4.3
  actions for every degree of screw where every solved seed spends under 2.8 — a gap with no member in
  it. Seed 26 at 2.15 and seed 40 at 0.45 sit inside the solved band, so neither of them is slow; they
  fail for reasons of their own. **The mechanism behind the budget family is not established.** Thread
  friction does not explain it: over these twenty seeds the fourteen solves average τ = 0.458 N·m
  (0.355–0.586) against 0.498 (0.392–0.599) for the six failures, and the budget family's own four are
  0.599, 0.590, 0.469 and 0.461 — straddling seed 36, which **solved** at 0.586. Nor does sweep
  oscillation: reversals run at 49 % on failing seed 24 and 58 % on solved seed 22, so the seed that
  swings about more is the one that finishes.

  Three things a reviewer should take from this in place of the 70 %:

  **The gate cannot speak for any of it.** `run.py:279` runs all six gate episodes on the public seed,
  so a passing gate says the task is well-formed and the reference is deterministic on seed 11 — which
  it is, to the byte: the round-33 trace hashes identically to round 30's over 7894 rows. The held-out
  rate is a separate measurement, and this table is it.

  **Seed 40 is a fixture predicate catching the reference itself**, which is the clearest evidence
  these caps are not decoration. It turned the screw 399.82° and failed `plate_undamaged` alone. The
  load is not press overtravel: the tool drops 1 mm within a single frame during a *sweep* yaw step and
  is back three frames later — `+1.12 mm at 0.0 N → +0.11 mm at 348.6 N → 302.4 → 250.5 → +0.13 mm at
  0.0 N` — and three frames is exactly the 0.1 s window, so the median cannot discount it. Because it
  happens inside `move_hand`, no observation the program is allowed to take can see it: a rim floor the
  reference checks after every press never fired on any of the twenty seeds. **The mechanism of the
  1 mm drop is not established.** It appears three times on seed 40, once on seed 27, and on none of
  the other eighteen.

  **Loosening the stall rule bought one seed and made another worse.** The rule used to end an episode
  after two strokes that turned nothing, which stopped seeds 26 and 27 with 60–70 % of their time
  budget unused. Requiring a stroke to sweep past the socket's own backlash before it counts as
  evidence — 5.72° at 8.4 mm across the cup's flats over the head's 8.0 — turned seed 27 into a solve
  (147° → 392°). On seed 26 it turned a clean give-up into a grind:

  | seed 26 | turned | sim | actions | ledge median / peak |
  |---|---|---|---|---|
  | before the rule | 167.36° | 273 s | 129 | 8.3 / 176.8 N — `ledge_undamaged` **true** |
  | after | 175.39° | 325 s | 377 | **359.9** / 965.6 N — `ledge_undamaged` **false** |

  Eight more degrees for 248 more actions and a broken shelf, over 104 trace rows above the cap between
  t = 118.4 and t = 201.7. The rule is right that those strokes are no evidence the screw is stuck —
  they never loaded it, 0.2–0.4 N of wrist lateral against 17.6 N on a stroke that works — but it
  supplies no second reason to stop, so on a seed whose arc the upright has closed the reference keeps
  paying. **That is a defect in the reference, not in the task**, and the task's own predicate is what
  caught it.

- **Before platform 0.5.0 the flag `IK_SMOOTH = True` stopped the socket from falling through the plate; since then it
  has no effect, because every straight move is planned before it starts.**
  Lula's inverse kinematics occasionally returns a solution on a different null-space branch: the hand
  arrives at the commanded pose, but by a path through a 13–24° commanded-joint step. On seed 40 all
  thirteen plate loads over 50 N fell within 0.2 s of such a step, four of them on the same frame
  (`t = 131.100`, a 0.332 rad jump, 348.6 N; `t = 173.600`, 0.234 rad, 450.6 N). Those are single trace
  rows, the same quantity `raw_single_row_max_N_diagnostic_only` reports, not the 0.1 s window median the
  predicate scores. Scored, that episode reads **`plate_undamaged` 302.36 N against a 120 N cap** — so the
  branch switch is not a spike the window discounts but a load that survives it, two and a half times over.
  This was recorded twice as an unexplained 1 mm three-frame plunge before it was measured; the measurement
  is the per-step maximum of `q_cmd`, not of `q`, so it is the command and not the physics.

  The same episode carries the counter-example, which is why the caps are judged on a window at all: its
  `ledge_undamaged` raw peak is **641.46 N**, eighty-two times its own window median of 7.80 N, and the
  predicate passed it. One frame of 641 N on the fixture is forgiven; a tenth of a second at 302 N on the
  plate is not. A card that quoted raw peaks would have called the first a catastrophe and the second mild.

  `env.py:382` is the opt-in: above 0.08 rad the platform retries with damped least squares seeded from
  the commanded joints, which stays on the branch. The flag works, and the gate's own traces say so:

  | episode | steps | largest step (rad) | steps over 0.08 |
  |---|---|---|---|
  | reference, before the flag | 7893 | 0.117 | 1 |
  | reference, with it | 8024 | **0.046** | **0** |
  | `blind_arm` | 1904 | 0.379 | 3 |
  | `stock_only` | 1472 | 0.326 | 13 |

  **It is a mitigation, not a guarantee, and a task author should know which.** The fallback is taken
  only when the damped step is itself under 0.08; otherwise the jumping solution is used anyway. Both
  controls drive the arm into poses where it is not, so they still jump — which is why `stock_only`'s
  shelf load rose from 492.7 to 537.9 N here even as its single-row peak fell from 1093.2 to 562.4. A
  jump delivers one enormous frame that the 0.1 s median discounts; smooth motion presses steadily
  instead. `blind_arm` and `straight_driver` reproduced to the cent, so the flag changed nothing they do.

  It costs something on the reference too, and in the unfavourable direction: its load on the far wall
  went from 5.1 to 20.7 N. That is the same designed event in both rounds — the feeler touching the
  channel's far side to measure it, `tool:D_feeler|wall` at t = 44.83–44.90, three frames — pressed
  harder because the arm no longer jumps into it. 20.7 N against a 120 N cap.

  The difficulty check (GPT-6 Astra, 5 runs, 2 successes) was run on the scene **before** this flag, so
  it is no longer a byte-identical endorsement. Its three failures were read before deciding not to
  re-run: two never turned the screw and never approached a cap (stages 0.25 and 0.5, largest load
  113.1 N on the wall), and the third broke the shelf at 752.4 N while turning 0.03°, so it would score
  zero with the load removed. None of them is a failure this flag could flip. That argument is about
  where they failed; their own traces were not kept, so whether they jumped is not known.
