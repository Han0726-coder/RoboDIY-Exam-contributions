# Loosen a recessed hex bolt

| Field | Value |
|---|---|
| Setting / robot | Industrial maintenance bay; Franka Panda, one arm, fixed base on a pedestal |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 to ×3 (sockets `s10`, `s13`, `s17`, tried smallest first); 1 to 3 tool changes |
| Hidden property | hex size (10, 13 or 17 mm across flats); thread hand (right or left); thread friction torque 1.8–3.5 N·m |
| Author | Yunbei Zhang |

## 1. Scenario
A machine table (top z = 0.70) carries a cast-iron gearbox housing block (260 × 200 × 100 mm, static) with a round
boss (Ø 70 mm) on top. The boss has a blind pocket Ø 28 mm; at its bottom, 55–68 mm below the rim, the hex head of a
bolt (10, 13 or 17 mm across flats, head height 4.5 / 5.5 / 6.5 mm, slightly truncated corners, μ 0.4) sits on a
washer, with its bearing face 1 mm under the hex. A 9 mm inspection slot in the boss wall shows the head; the stock
fingers do not fit through it. The robot stands on a pedestal (base at z = 0.76); the tool station (assumed tool-change and print service)
is a cabinet beside it.

**Declared mechanism:** the thread. The bolt is the link of a fixed-base articulation (`/World/Cell/BoltMech`, its
joint `/World/Cell/BoltMech/ThreadJoint` in `DECLARED_JOINTS`): a revolute joint about the bolt axis whose angular
drive has zero stiffness, damping 100 N·m·s/deg and a torque limit equal to the thread friction torque τ_f (1.8–3.5
N·m, hidden), i.e. a Coulomb friction torque (measured: 0.95 τ_f creeps at 0.015°/s, 1.2 τ_f slips). The bolt is seated:
a one-sided joint limit 0.3° past the seat stops it in the tightening direction, so it turns only in its loosening
direction, which depends on the hidden thread hand (255 solver position iterations, so that the seat stops a tool). Axial travel (the pitch) is not modelled. Plain PhysX joint drives
were rejected: their force limit acts as an impulse limit; articulation drives have true torque limits.

## 2. Goal sentence
"Loosen the hex bolt at the bottom of the recessed pocket in the gearbox housing by one full turn."

## 3. Design intent
A recessed fastener is the classic case for a purpose-made socket: the hand cannot get near it, and only a tool that
engages the flats can carry the thread torque. The agent has to design a thin-walled socket that fits the pocket,
find the hex size (look through the slot or the pocket, or probe by touch), find which way the bolt loosens (it is
seated, so the wrong way is a dead stop), and turn it a full turn within the wrist's range by strokes, lifting off and
re-indexing on the hex symmetry, without pressing on the housing.

## 4. Why the stock gripper fails (measured)
The closed finger pair (18 × 30 mm at the tips) and the hand (200 × 63 mm, its face 66 mm below the flange) cannot enter a 28 mm
pocket 55–68 mm deep: the fingertips stop on the rim, far above the head. Even a pinch on the flats would give about
2 μ F r ≈ 0.45 N·m, below the thread torque. `controls/stock_only.py` (closed fingers, fingers opened to straddle the
head, a 20° tilted approach, each with wrist turns both ways) stops on the rim every time; the bolt does not turn.
`controls/wrong_tool.py` prints long thin fingers that do reach the head and pinch it across two flats; derated to 43 N
per jaw by their length, they slip on the flats in both directions, and the bolt does not turn.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference sequence: T00 (failed
attempt) → D:s10 → (D:s13 → (D:s17)) until a socket goes on: one to three prints. No change back. Recovery: a socket
that is too small is detected from where its guarded descent stops, and the next size is printed.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bolt_loosened` | net head rotation ≥ 360° in the loosening direction (counter-clockwise from above for a right-hand thread, clockwise for a left-hand one), unwrapped from the 30 Hz pose log |
| `pocket_undamaged` | push of the robot and its tool on the housing (block, boss, pocket wall and floor, rim, washer; `N` of the contact log, averaged over 1/30 s, added over the pairs; while the tool is on the bolt, at most the arm's own push) ≤ 150 N as the median over every 0.1 s window (3 log rows) |
| `released` | no robot/tool contact of 0.5 N or more with the bolt or the housing in the last row |
| `still` | bolt angular speed < 0.1 rad/s in the last row |
| `hold_1s_final` | released and still in every row of the last ≥ 1 s |
| `physics_integrity` | the bolt is dynamic with gravity; the only joint on it is the declared thread joint |

## 8. Stages
1. `tool on the bolt head`: a tool touches the bolt head more than 1 mm below its top face (on its flats).
2. `bolt turned a quarter turn`: net 90° in the loosening direction.
3. `bolt turned one full turn`: net 360° in the loosening direction.
4. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (rng seeded with 1000 + seed): hex size 10, 13 or 17 mm (hidden; head height and washer follow it);
housing centre (0.53, −0.03) ± 20 mm, yaw ± 12°; pocket depth 55–68 mm; hex orientation 0–60°; thread friction torque
1.8–3.5 N·m (hidden); thread hand right or left, even odds (hidden). Public seed 8 (13 mm, left-hand); the maintainers
keep one hidden seed.

## 10. Assets and licences
Own geometry (pedestal, machine table, housing, boss, bolt, washer, cabinet and props, room) authored in `scene.py`.
From the platform image: ambientCG Metal009 and Poly Haven `concrete_floor_worn_001` (CC0); the platform's procedural
`wall_paint.png`, `pegboard.png` and `work_order_t12.png`; the RoboDojo Franka (Apache-2.0); NVIDIA Skies
`autoshop_01_4k.hdr` and SimReady props `industrialsteelshelving_a08`, `steeldrum_a03`, `tote_b02` (visual only;
NVIDIA Isaac Sim additional software and materials terms).

## 11. Risks
- Under a loaded hex (2–3.5 N·m) the socket runs 3–5° ahead of the head (measured with 0.4 mm of play across flats), and
  a loaded socket wedges axially. Unloading the flats before lifting is real practice, and the reference does it.
- The hand dips by up to 0.7 mm under the turning torque; with the socket held only 0.3 mm above the washer, the PA12
  mouth was driven into the washer on one scene (measured), hence the 1.2 mm hold height (the hex stays engaged by
  3.7 mm or more).
- The seat stops a socket: turned the wrong way, one with 0.4 mm of play stops after 2–15° (measured; most on 10 and 13 mm heads).
  This needs 255 solver iterations on the bolt's articulation; with 64 the socket was forced through the seated head.
  Now and then a turn against the seat still snaps the socket down onto the washer, with up to thousands of newtons in the
  log that nobody pushes with (measured on 13 and 17 mm heads). While the tool is on the bolt, `pocket_undamaged` therefore
  counts at most the arm's own push: joint gains × (commanded − measured angle), capped at the joint torque limits,
  through the arm's Jacobian. In steady presses on rim and wall that figure was 3–30 % above the real push (measured). A
  tool that pries between head and wall loads the wall more than the arm pushes, and is under-read (1271 N as 258 N).
- A contact jam reads high forces that nobody pushes with; `pocket_undamaged` therefore judges the net push `N`, not the
  sum of the contact forces `F`.
- A socket can ride up the hex under load (cam-out, 7 mm on one scene, measured before the 255 iterations); the
  reference checks the socket's height after every 25° step and re-engages.
