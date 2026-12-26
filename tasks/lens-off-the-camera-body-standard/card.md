# Lens off the camera body

| Field | Value |
|---|---|
| Setting / robot | Electronics: maintenance bay, ESD service bench; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 button pin `button_pin`, left arm); 1 tool change |
| Hidden property | how hard the lens turns on its bayonet (0.20–0.40 N m) and how stiff the release button's spring is (2–4 N/mm) |
| Author | Yunbei Zhang |

## 1. Scenario
The maintenance bay of the two-arm tasks with an ESD service bench (bench top z = 0.80; right arm at y = −0.32, left at
+0.32, each with its own tool station). Between the arms, at (0.48, 0.00) ± 12/15 mm, a static mirrorless camera body
(95 × 135 × 70 mm) lies on its back on a foam cradle (130 × 170 × 20 mm), its top at z = 0.89. On it a lens (a free
rigid body, 0.4 kg, μ 0.8): a mount flange 58 mm across and 6 mm tall under a barrel 62 mm across and 80 mm long,
inside a 3 mm metal mount ring (inner radius 30 mm). The release button (a rigid body, 5.6 mm across, 10 g) sits 4 mm
down a square hole 8 mm wide in the body's top plate, 50 mm from the lens's axis toward +y. A cork lens pad (a disc
100 mm across and 3 mm thick, a rim 6 mm high round a 72 mm pocket) at (0.40, −0.20) ± 10 mm. Tool stations at
(−0.05, ∓0.92).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- the bayonet: a D6 joint world → lens whose twist axis is world z (its frames rotated so that the joint's x is world
  z): turning 0 to 60° (counter-clockwise seen from above), every other axis locked; an angular drive on the twist
  (velocity target 0, damping 1e4) whose force cap the scene's runtime hook switches between 1000 N m (locked) and the
  hidden turning torque, U(0.20, 0.40) N m (unlocked: while the button is down ≥ 2 mm, or once the lens has turned
  8°); at 58° the hook lowers the joint's break force and torque, and the lens lifts off;
- the button: a D6 joint world → button, 3 mm of travel down and a linear spring drive back up (stiffness hidden,
  U(2, 4) N/mm), every other axis locked; its collisions with the body are filtered (the joint guides it).

## 2. Goal sentence
"Take the lens off the camera body and stand it, mount down, on the lens pad."

## 3. Design intent
A real two-hand job from the camera repair bench: one hand holds the release button down while the other turns the
lens. The button is recessed below the body's top in a hole narrower than a fingertip, so the holding arm needs a thin
printed pin; the hand that turns the lens is right over the camera, so the pin has to reach the button from the side,
keeping the left hand clear of the right one. The turning torque and the button's spring are felt, not reported; the
button is not to be forced (25 N). Once turned 8° the lens no longer needs the button, so the left arm can get out of
the way before the right one turns on to the stop and lifts the lens off.

## 4. Why the stock gripper fails
The button's top is 4 mm down an 8 mm hole: the closed fingertips (18 × 26 mm) stop on the body's top, and a corner of
a 9 mm fingertip reaches at most about 3.4 mm into the hole; without the button the bayonet holds 1000 N m and the
fingers slip on the barrel. `controls/stock_only.py` (left arm: the closed tips, the hand leaning 55° away from the
lens, pressed on the hole; right arm: the barrel gripped and the hand turned 18°): the lens stays locked. A pin 10 mm across (`controls/wrong_tool.py`,
`fat_pin`) does not enter the hole.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode, both arms together (60 s each).
Reference: left arm T00 → `button_pin` (rigid PA12 flange tool: an upside-down L, a 10 × 10 mm shaft down to z 105, an
arm 110 mm along the tool's y, an 8 mm post down to z 165 and a 4 mm pin to z 175; TCP (0, 110, 175) = the pin's tip);
right arm T00 throughout. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `lens_on_pad` | its middle ≤ 8 mm from the pad's middle, its underside within 3 mm of the pad's floor, tilt < 10°, in the last row |
| `button_not_forced` | the push of the robots and their tools on the button ≤ 25 N (`N` of the contact log: averaged over 1/30 s; added over their pairs with it; the median over any 0.1 s) |
| `released_and_still_1s` | on the pad for the last ≥ 1 s, no robot/tool contact with the lens (from 0.5 N), the lens still |
| `nothing_dropped` | no lens–bench or lens–floor contact from 0.5 N |
| `physics_integrity` | the lens and the button dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Button pressed (2 mm) → lens turned (58°) → lens off the body (20 mm) → lens on the pad → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(72000 + seed)`): the camera's place (± 12 mm in x, ± 15 mm in y), the pad's place
(± 10 mm); hidden: the bayonet's turning torque, U(0.20, 0.40) N m, and the button's spring, U(2, 4) N/mm.

## 10. Assets and licences
The camera body, its cradle, the lens, the button and the pad are authored by the scene (this repository, CC-BY-4.0);
the bay and the stations are those of the two-arm tasks (SimReady shelving, totes and drums from the image; Poly Haven
warehouse HDRI, CC0). The Franka Panda arms are the robots of the platform.

## 11. Risks
The bayonet's lock and release are a drive cap switched by the scene's runtime hook (declared; logged in the audit);
the two hands work about 160 mm apart in y while the button is held, the left hand above the right one's flange; the
pin carries up to about 12 N on a 4 mm section (rigid in simulation).
