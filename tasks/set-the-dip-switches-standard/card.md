# Set the DIP switches

| Field | Value |
|---|---|
| Setting / robot | Electronics: service cell in a warehouse bay, ESD workbench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 stylus `stylus`); 1 tool change |
| Hidden property | how deep the knobs sit (their tops 2–3 mm below the top face); how hard they snap over (detent 1.5–3.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and bay of the reset and fuse tasks (mat top z = 0.78; the robot on an 8 mm riser plate). A stepper
motor driver (118 × 76 × 34 mm, 1.2 kg, aluminium μ 0.5, heatsink fins, green terminal blocks, a label with the
setting) lies loose on the bench at (0.47, 0.02) ± 20 / 30 mm, yaw ± 8°. In its top face, at driver-local (−18, +10)
mm, a red bank of six slide switches 6 mm apart along its long side: each a window 3.0 × 10.4 mm (between housing ribs
of the driver's compound collider) and a white knob 2.4 × 1.6 × 2.5 mm (across, along its travel, tall) that slides 4
mm across the long side, OFF (−y) to ON (+y), with 2.4 mm of free window beyond it at either end; the knobs' tops are
2–3 mm below the top face (hidden), the windows' floor 0.2 mm under the knobs. At the start at least three switches
are not at the label's setting (ON, OFF, ON, ON, OFF, ON). Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): each knob is a small rigid body (mass and inertia
raised to 10 g and 1e-6 kg m² for solver stability) on a D6 joint to the driver that locks every axis but its 4 mm
slide (hard stops at both ends), with a linear spring drive toward the end the switch is latched at, of stiffness 2 ×
detent / travel (the detent force, hidden U(1.5, 3.5) N, is reached at the middle of the travel). The runtime hook (30
Hz) moves a drive's target to the other end once its knob is pushed past the middle (event `switch_flipped`; listed in
the audit as declared joint changes): the knob snaps over. More than 20 N on a knob counts as breaking it (verifier).

## 2. Goal sentence
"Set the stepper driver's six DIP switches to the setting on its label: switches 1 to 6 ON, OFF, ON, ON, OFF, ON."

## 3. Design intent
A small precise tool (a pin that fits a 3 mm window beside a knob, with 0.4 mm of play at the window's end), a hidden
depth found by touch (a guarded descent to the window's floor, then up under the knob's top: too high and the pin rides
over the knob), and a detent of hidden force that has to be pushed through. The 20 N limit is for a tool that comes down
on a knob's top (a sideways push slides the loose driver at about 6.5 N).

## 4. Why the stock gripper fails
A fingertip is 15 mm thick and 18 mm wide; even a 90° corner reaches at most 1.5 mm into a 3 mm window, and the knobs'
tops are 2–3 mm down: nothing of the hand reaches a knob. `controls/stock_only.py` (the closed tips, then the tips
tilted 40° so that a corner leads, pressed onto each window to change and swept along it): no switch changes. A 3.4 mm
stylus (`controls/wrong_tool.py`, `stylus_thick`) does not enter the windows.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `stylus` (rigid
PA12 flange tool: a boss tapering from 20 to 5 mm, a Ø1.6 × 14 mm pin; TCP = the pin's tip). One tool change, one print.
Wrong designs: a pin thicker than ~2.2 mm (it does not fit the free window beyond a knob), a pin shorter than ~6 mm (the
boss lands on the top face), a hooked or wide tip.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `switches_set` | all six latched at the label's setting, each knob ≤ 0.8 mm from that end, in the last row |
| `switches_not_broken` | push `N` of the robot and its tools on each knob (averaged over 1/30 s) ≤ 20 N, as the median over any 0.1 s |
| `driver_in_place` | centre within 10 mm of the start, tilt < 3° |
| `released` | no robot/tool contact with the driver or a knob (≥ 0.5 N), no vacuum hold, in the last row |
| `still` | the driver: speed < 1 cm/s, angular speed < 0.1 rad/s |
| `hold_1s_final` | switches set, released, driver in place and still for the last ≥ 1 s |
| `nothing_dropped` | no driver–floor contact > 0.5 N |
| `physics_integrity` | parts dynamic with gravity at the end; every joint on a part declared |

## 8. Stages
First switch set (one more switch at the label's setting than at the start) → all six set → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(64000 + seed)`): the driver's place (± 20 / 30 mm) and yaw (± 8°); hidden: the knobs'
depth U(2, 3) mm and the detent force U(1.5, 3.5) N; the switches at the start (random, at least three to change).

## 10. Assets and licences
The driver and its switch bank are authored by the scene (this repository, CC-BY-4.0); the bench, the bay and the
station are those of the reset and control-box tasks (SimReady shelving, totes and drums from the image; Poly Haven
warehouse HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The windows are gaps between box colliders (0.3 mm contact offsets); the pin's play at a window's end is 0.4 mm; the
detent is a spring drive whose target the runtime hook moves at 30 Hz, not a cam model; the 20 N limit is judged from
the contact log. The knobs can be seen in their windows, by the `switches` camera best; their depth shows in the depth
images only within their noise (2 mm a pixel).
