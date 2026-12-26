# Ribbon cable out of the connector

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench, a flat-cable connector on a circuit board; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `latch_pick`); 1 tool change |
| Hidden property | which long edge the connector's latch pivots on, and how stiff it is (0.08–0.12 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the memory-module task; worktop z = 0.78). A circuit
board (120 × 90 × 1.6 mm, static) on four 8 mm standoffs at (0.48, 0.03) ± 15 / 20 mm. On it, 30 mm behind the board's
centre, a flat-cable (FPC) connector: an ivory housing 6 × 30 × 3 mm (x × y × z) and on its top a dark flip latch, a
plate 11 × 31 × 0.8 mm that overhangs the housing by 2.5 mm at the front (+x, the cable side) and at the back; both long
top edges of the plate chamfered 0.5 × 0.5 mm, μ 0.1 (the lower friction wins). Posts at the plate's ends (in which its
pivot pins sit, the same on both sides) stand 0.4 mm above it. Two static guard bars (1.5 × 38 × 6 mm) stand on the board 13 mm
outside the plate's long edges; the front one bridges the cable (opening 26 × 1.2 mm). A ribbon cable (50 × 24 × 0.5 mm, 20 g) runs 4 mm into
the housing's front and lies on the board along +x; 2–3 mm before its outer end a stiff pull tab (14 mm wide, 1 mm
thick) stands 7 mm up. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the connector is a fixed-base articulation
(`/Mech/Conn`; the housing its root link, anchored to the world by the fixed joint `/Mech/Conn/Anchor`). The latch turns
on a revolute joint along y at its pivot edge, the back edge or the front edge of the plate (`/Mech/Conn/LatchHinge`, 0
to 100° open, a hard stop on the closed side), with a friction drive (a saturated velocity-0 drive, damping 20 N m per
deg/s): the hidden stiffness. The cable slides on a prismatic joint along x (`/Mech/Conn/CableSlide`, 0 to 30 mm out)
with a friction drive (damping 10⁷ N s/m: at 20 N the clamped cable creeps 2 µm/s): 40 N while the latch is closed (the contacts clamp the cable), lowered to
0.4 N by the runtime hook once the latch has opened 70°. Moved more than 1 mm while clamped, the cable is torn (latched in
the record). The articulation's self-collisions are off; the joint limits keep the latch and the cable in place.

## 2. Goal sentence
"Open the connector's latch and pull the ribbon cable out of the connector."

## 3. Design intent
Find the free edge by touch, then lift it with something thin: the latch looks the same on both edges and only one of
them lifts (pushed up at the other, the push acts at most 1.5 mm from the pivot, and below about 50 N the plate does not
move); the overhang is only 2.5 mm and 3 mm above the board (2.5 mm above the cable at the front), so only a thin toe gets
under it; and the plate turns about its pivot, so the lift has to follow its edge up and over. The cable comes out easily,
but only after that.

## 4. Why the stock gripper fails
The fingertips (18 mm wide, 14.4 mm thick in the collider) do not get under the 2.5 mm overhang, and the guard bars, 13 mm
from the latch's long edges and 6 mm tall, leave no room for a finger beside the plate (`controls/stock_only.py`,
`controls/stock_push.py`). Without the bars a finger's flat inner face, pushed against the free edge with 100 to 150 N, took
the edge up with it; the 18 mm sides do not (their corners are bevelled over the last 3 mm, so the edge meets a face that
looks down). The posts keep fingers off the plate's ends. Pinching the pull tab and pulling with the latch closed tears the
cable (more than 40 N) or does not move it. A pick with a 3.5 mm foot (`controls/wrong_tool.py`, `latch_pick_thick`) does
not fit under the overhang; it then pushes the tab regardless.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `latch_pick` (PA12
flange tool: a stem 8 × 8 mm down to z 82, a neck, a thin blade 1.6 × 3 mm, and at its foot a flat bar 10 × 3 × 1.2 mm
along the tool's x, z 98.8 to 100: each end a toe; TCP (0, 0, 99.4) = the middle of the foot). One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `latch_opened` | the latch has opened ≥ 70° at some time (the connector let go of the cable) |
| `cable_out` | at the end the cable is ≥ 10 mm out of the housing |
| `not_torn` | the cable never moved more than 1 mm while the latch clamped it (all movement together, whatever moved it) |
| `released_and_still_1s` | for the last ≥ 1 s no robot/tool contact with the latch (from 0.1 N) or the cable (from 0.2 N: their weights), nothing attached, the cable moves ≤ 1 mm and stays ≥ 10 mm out |
| `physics_integrity` | the latch and the cable dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Latch open → cable out (not torn) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(52000 + seed)`): the board's place (± 15 / 20 mm). Hidden: the latch's pivot edge (back
or front, even odds) and its stiffness U(0.08, 0.12) N m.

## 10. Assets and licences
The bay, the bench, the board and the connector are authored by the scene (this repository, CC-BY-4.0); the shelving,
totes and drums are NVIDIA SimReady assets; the station is the platform's; Poly Haven HDRI (CC0). The Franka Panda is
the robot of the platform.

## 11. Risks
The cable is a rigid strip on a slide (it cannot bend); its clamp is a friction drive switched by the runtime hook at
70° of latch, not modelled contacts. The latch's pivot pins are not modelled (the hinge joint carries it). A printed
vacuum cup does not seal on the latch or the cable (marked not sealable).
