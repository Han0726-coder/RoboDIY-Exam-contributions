# Unplug the network cable

| Field | Value |
|---|---|
| Setting / robot | Electronics: ESD service bench in a warehouse bay; one Franka Panda arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A cable fingers with thumbs `net_fingers`); 1 tool change |
| Hidden property | how hard the jack grips the plug once its latch is pressed (12–22 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The electronics cell of the CPU task (ESD worktop z = 0.78, the robot on a riser plate at the origin, its tool station
at (−0.02, −0.60)). An 8-port network switch (static, 105 × 160 × 33 mm) with its front face at x = 0.50 ± 15 mm and
its row of ports centred at y = 0 ± 20 mm, facing the robot (−x): eight jack pockets (16 mm deep, 12.2 × 8.2 mm) at
14.5 mm pitch, their axis 15 mm above the bench, built as static blocks (the floor under the pockets its own collider,
`jack floor`; LEDs, shields and label visual). Every port holds a patch cable: a plug 15 mm deep in the jack (11.7 × 8
mm), a snagless boot outside it (a convex hull 24.5 mm long, 12.4 × 9.5 mm at the jack, 8.4 × 8 mm at its tail, μ 0.15
"min"), a latch pad on the boot's top (from 1.5 to 9 mm in front of the jack, 11 mm wide, its top 8 mm above the axis,
μ 0.15 "min"; the tab's spring: a compliant contact, 8 N/mm), the cable's straight part (50 mm, a 6.5 mm square
collider under a round visual, μ 0.5) and its bend down onto the bench (visual). Between two cables: 8 mm; between two
boots, 2.1 mm at the jack. The seven other cables are static colliders (their plugs in the jacks visual). The blue one
(port 1–6, by seed) is a rigid body (40 g, centre of mass 10 mm in front of the jack, inertia raised for stability,
angular damping 1/s): plug, boot, latch pad, cable.

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the jack's hold on the blue plug, a D6 joint world →
plug at its seat that resists only pull-out (transX limited to 0..20 mm into the jack; the other axes free: the
pocket's contacts hold the plug), break force 1e4 N. The runtime hook measures the robot's and its tools' push on the
latch pad from the contact points (normal impulses of the points over the pad's top, per physics step, the largest
step of each 1/30 s) and sets the break force to the hidden grip, U(12, 22) N, while that push is at least 3 N, and
back to 1e4 N when it is let go, until the plug has come loose (1.5 mm out).

**The two modes**: the privileged mode reports, besides poses and sizes, the push on the latch, whether it is pressed and
the load on the jack's floor (all over the last 1/30 s); the standard mode reports none of these.

## 2. Goal sentence
"Unplug the blue network cable from the switch and leave its plug on the bench."

## 3. Design intent
The network technician's classic: a packed switch, a latch you cannot reach under a snagless boot, and fingers too
thick for the gaps. The latch has to be held down while the plug is pulled, and one push cannot do both: the tool
itself must press and pull at once (thin blades that grip the cable in its 8 mm gaps, with thumbs that lie on the
latch). The grip once unlatched is felt, not reported; pressing hard from above instead (to drag the plug out by
friction) bends the jack. The plug levers in its pocket: its floor carries 1.3 times a push on the latch and, by statics,
2.5 to 6 times one on the cable; lifting the gripped cable loads it too.

## 4. Why the stock gripper fails
The stock fingertips (18 mm wide, 15 mm thick) do not fit the 8 mm gaps between the cables (or the 2.1 mm between the
boots), whichever way they are turned: they stop on the neighbouring cables and close on nothing. Closed (18 x 30 mm) they land on the neighbouring latches as well;
pressing the latch and dragging the plug by friction fails on the slippery hood (μ 0.15): 50 N drag with 7.5 N, less than
the smallest grip (12 N). `controls/stock_only.py` (fingers open 20 mm over the cable, guarded down at 3 N, closed, pulled
20 mm; then the closed tips guarded down onto the latches, pressed 1.5 mm further, about 36 N on the blue latch, and dragged
20 mm): the latch is pressed, the plug stays in. Thin blades without the thumbs (`controls/wrong_tool.py`,
`plain_blades`) grip the cable but nothing holds the latch down: the plug stays in, and lifting the gripped cable
afterwards overloads the jack's floor.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `net_fingers`
(TPU95A finger pair: blades 12 mm wide and 3.5 mm thin down to 50 mm below the carriages, each with a thumb bar 68 mm
long along the cable, 3 mm thin, its underside 7 mm above the TCP; TCP (0, 0, 45) = between the blades, 5 mm above
their tips; limit 70 N per jaw, about 19 N on the cable). One tool change, one print. The thumbs reach both ways along
the cable, so the finger works either way round. Wrong designs: blades thicker than about 6 mm (open 9 mm, they hit
the neighbours), thumbs too low (they land on the boot), too short (they do not reach the pad) or missing.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `plug_out_on_bench` | the blue plug at least 20 mm out of its jack in the last row, touching the bench in the last 0.2 s |
| `jack_not_overloaded` | the jack's floor never carries more than 50 N (the plug's push on it, `N` of the contact row, averaged over 1/30 s; median over any 0.1 s) |
| `released_and_still_1s` | for the last ≥ 1 s the plug out, no robot/tool contact with it (from 0.39 N, its weight), the plug still (< 1 cm/s, < 0.2 rad/s) |
| `physics_integrity` | the plug dynamic with gravity at the end; every joint on it declared; no suction joint left on |

## 8. Stages
latch pressed → plug out (16 mm: its front clear of the jack) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(88000 + seed)`): the switch's place (± 15 mm in x, ± 20 mm in y), which port holds the
blue cable (1–6 of 0–7), the other cables' colours; hidden: the jack's grip once the latch is pressed, U(12, 22) N.

## 10. Assets and licences
The switch and the cables are authored by the scene (this repository, CC-BY-4.0); the bay and the bench are those of
the electronics cell (SimReady shelving, totes and drums from the image; Poly Haven warehouse HDRI, CC0). The Franka
Panda arm is the robot of the platform.

## 11. Risks
The latch is read from contact points: a thumb that touches the pad's top counts, one on its side does not. The tab is
a compliant contact (8 N/mm) so that the hand's small rise under the pull (the arm is compliant) does not lose the
press at once; the reference presses again if it does. The blades have 1.25 mm on each side of the cable while they go
down (opening 9 mm): they must be centred to about 0.5 mm. The press is set by position: the reference lowers in 0.2
mm steps and reads the push, so that the jack's floor stays far below 50 N (it presses the latch with 14 to 22 N; at
most 23.1 N on the floor on seeds 11 and 42). The blades hold the cable by friction, with little to spare over the
hardest jack: closed to 0 they push with about 19 N each. The reference therefore starts the pull in 0.25 mm steps; in
1 mm steps the hand rose and let the latch go while the blades slipped (grip 21.5 N and more). With the cable gripped,
1 to 2 mm of the hand up or down reach 50 N, and the wrist sensor does not feel that load (friction carries it): the
instruction says so. A latch press of 8 N followed by a grip and a pull at the same height stays near 12 N. The plugs'
visuals are opaque: a translucent material was drawn black through the switch and hid the latch pads from the `ports`
camera.
