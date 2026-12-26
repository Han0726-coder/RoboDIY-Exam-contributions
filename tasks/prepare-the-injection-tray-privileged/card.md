# Injection tray: drawer, vial, crimp cap and swab jar

| Field | Value |
|---|---|
| Setting / robot | Hospital: a bench in a medication room; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (hook `drawer_hook`, thin vial fingers `gap_fingers`, cap claw `cap_claw`, suction cup `lid_cup`, tweezers `long_tweezers`); 7 tool changes, two of them back to a printed tool; `max_prints = 5` |
| Hidden property | how hard the drawer sticks (12–28 N), the pull the crimp lets go of (30–45 N), the squeeze or push that breaks a vial's glass (68–92 N); in the standard mode also how the swab roll lies in the closed jar |
| Author | Yunbei Zhang |

## 1. Scenario
One bench (top z = 0.80; the robot on a 12 mm riser), the stations spread over the arm's reach (0.36–0.68 m from its base).
All positions are nominal; section 9 gives the ranges.
- **Drug cabinet** (static, 220 × 200 × 137 mm), its front face at x = 0.60, facing the robot. Its **drawer** (1.2 kg, the link of
  a declared slide, 0–180 mm out): a front 176 mm wide and 14 mm thick from 34 to 123 mm above the bench, flush with the
  cabinet; along its lower edge a lip 5 mm thick reaches down to 24 mm above the bench, open behind.
- In the drawer, part of it, a **foam box**: nine square cells (24.4 mm, 18 mm deep) in 3 × 3 at a 30 mm pitch, divider pins
  Ø13 mm at the cells' corners up to 5 mm under the caps' tops. In it nine **vials** (rigid bodies, 65 g with their caps): a
  body Ø23 × 62 mm, a neck Ø15 mm, a crimped cap Ø22 × 7 mm, 81 mm tall in all; 7 mm between two bodies, 8 mm between two
  caps. One has an orange disc; its **cap** (10 g, μ 0.15 combined as the minimum) is a body of its own: a top disc, a skirt
  and a curled edge 12 mm above the vial's shoulder. The other eight are blue or grey, each one body with its cap.
- **Decapping block** (static) at (0.42, −0.24): a base plate 8 mm thick, a stop behind the vial's place, and a fork 3 mm thick
  whose two tines (16.5 mm apart, 1.75 mm wide, flared at their front ends) lie 1.5 mm above a standing vial's shoulder. Open
  toward the robot. **Sharps bin** (static, 90 × 90 × 70 mm) at (0.60, −0.29).
- **Jar** (static, Ø80 × 175 mm, bore Ø52 mm, 167 mm from rim to floor) at (0.24, 0.43). In a recess of its rim, flush, the **lid**
  (rigid, 120 g, Ø65.6 × 8 mm, 1.2 mm of play all round), on it a paper label 26 × 36 mm that starts 5 mm off its middle and
  on which no cup seals. On the floor the **swab roll** (rigid, 8 g, 40 mm long, Ø16 mm, a tied waist Ø13 × 12 mm). A lid mat
  (Ø90 × 3 mm) at (0.275, 0.235).
- **Tray** (static, 240 × 300 mm, floor 10 mm up, rim 20 mm) at (0.50, 0.37): the vial ring (bore Ø25 × 16 mm, its mouth
  widening over 4 mm more) and the kidney dish (about 124 × 60 mm inside, rim 34 mm above the bench).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- `DrawerArt`: the drawer's slide, a prismatic joint with a damping drive (30 N s/m); its collisions with the cabinet are filtered;
- `DrawerStick`: a breakable joint world → drawer that holds the slide shut and breaks at the hidden break-away force;
- `Crimp`: a fixed joint marked vial → its cap. The runtime hook switches it off (one joint state change) when the pull that
  goes through it exceeds the hidden force. That pull is the smaller of two vertical contact forces (means over 50 ms):
  the push of the fork's underside on the vial's shoulder, and the tool's lift on the cap (on its lower half, or by friction);
  so the cap comes off only in the block. The vial under the fork is held by plain contact.

## 2. Goal sentence
"Lay out the injection tray: take the orange-capped vial out of the drug drawer, pull its crimp cap off into the sharps bin and
stand it open in the tray's vial ring, lay the swab roll from the steel jar in the kidney dish, and leave the jar and the drawer
closed."

## 3. Design intent
A chain of small jobs in which each asks for its own tool for a reason one can see, and the scene sets the order: the vial is
in the drawer, its cap comes off only under the fork, the swab lies under the lid, the lid and the drawer have to be closed
again. The agent plans five prints in one episode without resets, uses two of the tools twice, keeps an open vial upright and
squeezes glass gently.

## 4. Why the stock gripper fails
`controls/stock_only.py` (public scene) tries the two places that lead to everything else:
- the drawer's front is one smooth panel, 176 mm wide (the fingers open 80 mm): pressed on and dragged, the fingers slide and
  the drawer stays shut. Tilted as far forward as the wrist goes there (about 30°) and pushed under the front, the straight
  fingertips meet the lip from below and in front; nothing of them reaches up behind it;
- the lid lies flush in the jar's rim and the jar is as wide as the fingers open: closing on it, they slide over it; it does not move.

By their sizes the fingers would fail further on as well: a fingertip is 15 mm thick, the gaps between the vials are 7 mm (and
pins stand in the wider corners); at 70 N per jaw the smooth cap (μ 0.15) holds at most 21 N against the 30–45 N of the crimp;
the fingers reach 46 mm below the hand, the swab lies 150 mm below the jar's rim, and the hand does not pass its 52 mm bore.

`controls/wrong_tool.py`: the drawer opened with the reference's hook, then vial fingers with sturdy blades 8 mm thick: along
both sides of the box and at 45° they stop on the neighbours' caps or the pins, 52–57 mm above where they would hold the
vial; it stays in its box.

No tool of the reference does another one's step:
- `long_tweezers` and `cap_claw` at the marked vial in its box (tried in development, public scene, at four and three angles):
  they stop on the caps or the pins, 31 mm or more (tweezers) and 7 mm or more (claw) above where they would hold it;
- by their sizes (not simulated): only the hook has a tip that points up behind the lip; only the claw has lips to go under
  the cap (the thin fingers and the tweezers hold it by friction, less than the crimp); only the cup holds a flat lid without
  an edge; only the tweezers reach the jar's floor (the thin fingers end 87 mm below the hand, the hook 153 mm and it does not grip).

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference: T00 →
`drawer_hook` (PA12 flange tool: a stem to z 153, a bar 24 mm wide forward, its tip turned up 9 mm) → `gap_fingers` (PA12
finger pair, blades 12 × 2 mm, 61 mm long, two upright rails on each inner face) → `cap_claw` (PA12 finger pair, at each tip a lip 3
mm deep and 2.5 mm thick) → `lid_cup` (TPU95A flange tool, lip 26 mm across, about 32 N) → `long_tweezers` (PA12 finger pair,
blades 6 × 8.5 mm to z 204, a 3 mm bump on each at z 199) → `lid_cup` → `gap_fingers`. Seven tool changes, five prints.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `open_vial_in_the_ring` | at the end the marked vial, its cap off, ≤ 3 mm from the ring's axis, its bottom within 2 mm of the tray's floor, tilt ≤ 5° |
| `cap_in_the_sharps_bin` | the crimp has let go; at the end the cap's middle ≤ 45 mm from the bin's middle in x and in y, ≤ 60 mm above its floor |
| `swab_in_the_kidney_dish` | at the end the swab's middle over the dish's floor, ≤ 20 mm above it |
| `lid_on_the_jar` | at the end its underside within 1 mm of its seat, tilt ≤ 1.5°, ≤ 2.5 mm off the jar's axis |
| `drawer_shut` | at the end at most 3 mm open |
| `other_vials_in_their_box` | at the end each of the eight ≤ 5 mm (sideways, and in height) from its place in the drawer, tilt ≤ 10° |
| `glass_whole` | the robot/tool contact force on any one vial (`F`: all contacts added up, both jaws; median over any 0.1 s, 30 Hz log) never above the hidden limit |
| `open_vial_kept_upright` | from the crimp's release on the marked vial never tilted over 20° |
| `nothing_dropped` | no contact of a vial, the cap, the lid or the swab with the bench or the floor (a touch: > 0.5 N; cap and swab, which weigh 0.1 N, > 0.05 N) |
| `released_and_still_1s` | for the last ≥ 1 s the first six hold, no robot/tool touch (same forces) on any part (drawer included), nothing attached, each part moves ≤ 2 mm |
| `physics_integrity` | all thirteen parts dynamic with gravity at the end; only declared joints on them; no suction joint left on |

## 8. Stages
Drawer open (100 mm, or the marked vial already out of it in the block) → marked vial in the decapping block (≤ 3 mm from its place, or its crimp has let go, which it does only under the fork) → cap in the sharps bin → lid off the jar (5
mm above the rim) → swab in the kidney dish → lid back on the jar → open vial in the tray's ring → drawer shut → done. A
stage is a state of the world, so jobs done in another order count when their turn comes.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(230000 + seed)`): every station's place (± 6 to 12 mm in x and y), the cabinet's turn (± 4°), the
cell of the orange-capped vial (one of nine), the colours of the others, the label's side of the lid (0–360°), how the swab
lies (any direction, up to 3 mm off the jar's axis). Hidden: the three forces listed at the top, uniform in their ranges.

## 10. Assets and licences
Everything on the bench and the room round it is authored by the scene (this repository, CC-BY-4.0), the drawer's and the
crimp's mechanisms after the tasks `drawer-without-a-handle` and `uncap-the-crimped-vial`; the sky light is an NVIDIA HDRI
from the image. The Franka Panda is the robot of the platform.

## 11. Risks
- The crimp is a joint that lets go all at once, not a deformed skirt; the arm, loaded by the pull, then springs back by 2–3 mm
  and the claw can nudge the open vial (it tilted up to about 4° in development; the limit is 20°).
- The cap weighs 10 g (a real one 1–2 g) and small parts have raised inertias and angular damping: solver stability between
  two stiff jaws.
- The vials are drawn in opaque amber glass: see-through material shows through closed furniture in the camera images.
- The glass's limit is a threshold on the contact log. A full 70 N grip of short fingers (140 N in all) breaks it.
- Printed tools are rigid in the simulator: real 2 mm blades 61 mm long would bend by about a millimetre.
