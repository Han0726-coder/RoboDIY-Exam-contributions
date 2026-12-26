# Take the memory module out of its slot

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench in a service cell; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `dimmfork`); 2 tool changes |
| Hidden property | how far both latch levers must open (12–20°) and their springs' stiffness |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the chip and reset tasks; worktop z = 0.78; the robot
on a riser plate). A circuit board (200 × 120 × 1.6 mm, static) on four 10 mm standoffs stands at (0.48, 0.05) ± 20 /
30 mm, turned ± 10°; on it four DIMM slots side by side (three visual). The second holds a memory module (133.35 ×
31.25 mm, 2.6 mm thick with its chips; its mass raised to 30 g), its lower edge 5 mm down in the slot's groove (0.3 mm
of play each side; the slot's walls and floor are colliders). At each end a latch lever (6 × 7.5 × 12 mm, 20 g) stands
0.5 mm from the module's end, its foot 6 mm below the slot's top; its tab (3 mm thick) on top reaches 18 mm outward
past the foot. A black anti-static tray (inside 170 × 50 mm, 19 mm deep, static) stands at (0.40, −0.22) ± 20 mm,
turned ± 8°. Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): each lever is a free body on a revolute joint world
→ lever about the slot's width at its outer foot (`/Mech/LeverAHinge`, `/Mech/LeverBHinge`; 0–35° outward) with a
spring drive toward closed (its stiffness set so that the torque at the hidden release angle is the hidden 0.010–0.020
N m); their collisions with the module and the slot are filtered; the tabs' colliders have a rest offset of 0.2 mm.
The module: the lock (`/Mech/ModuleLock`), a D6 joint world → module with every axis locked, enabled at the start; the
eject spring (`/Mech/ModuleEject`), a D6 joint world → module with the sideways axes and the rotations locked and a
spring drive along z to 4.5 mm up (400 N/m), disabled at the start. The runtime hook switches the lock off and the
spring on when both levers are open past the release angle at once, and the spring off once the module has been lifted
6 mm.

## 2. Goal sentence
"Release the memory module from its slot on the circuit board and put it in the anti-static tray."

## 3. Design intent
Two things that must happen at once, too far apart for one hand: a tool that spans both latches and presses them
together, outside their pivots (pressed inside, a lever only shuts harder), a little at a time and under a force limit.

## 4. Why the stock gripper fails
The jaws open 80 mm and the tabs end 182 mm apart: the stock fingertips press one tab at a time, and each lever springs
shut when let go, so the module stays locked; pulled by its top edge, it does not move (`controls/stock_only.py`). A
fork with prongs too short (`controls/wrong_tool.py`, `dimmfork_short`: 12.5 mm) comes down with its bar on the
module's top edge, 17 mm above the tabs, before its prongs reach them. (Prongs pushed down between the module's ends
and the levers also open them, by wedging them outward: a valid way.)

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `dimmfork` (PA12
flange tool: the mount pad, a stem, a bar 186 mm long along the tool's y, and two prongs 6 × 7 mm, 28 mm long, their
centres 176.4 mm apart; TCP (0, 0, 52) = the middle between the prong tips) → T00. Two tool changes, one print. Wrong
designs: prongs more than about 185 mm apart, too short for the bar to clear the module's top, or a tool wider than the
station's opening allows (the prongs along the tool's y keep it within it).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `released_from_slot` | both latches let the module go, at some time |
| `out_of_the_slot` | its lower edge 10 mm above the slot's top (or its centre 30 mm away), at some time |
| `in_tray` | at the end, lying or standing: its centre within 20 / 25 mm of the tray's middle (along / across), its lowest corner ≤ 4 mm above the floor |
| `levers_not_forced` | the push of the robot and its tool on either lever (`N`, averaged over 1/30 s) never above 25 N (median over any 0.1 s window) |
| `released` | no robot/tool contact with the module (from 0.29 N, its weight) in the last row, nothing attached |
| `still` | its speed < 1 cm/s and angular speed < 0.1 rad/s in the last row |
| `hold_1s_final` | in the tray, released and still for the last ≥ 1 s |
| `physics_integrity` | the module and the levers dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Module released → out of the slot → in the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(46000 + seed)`): the board's place (± 20 / 30 mm) and yaw (± 10°), the tray's place (±
20 mm) and yaw (± 8°). Hidden: the release angle U(12°, 20°) and the levers' spring torque there U(0.010, 0.020) N m.

## 10. Assets and licences
The board, the slots, the levers, the module and the tray are authored by the scene (this repository, CC-BY-4.0); the
bay and the ESD bench are those of the electronics tasks (SimReady shelving, totes and drums); Poly Haven HDRI (CC0).
The Franka Panda is the robot of the platform.

## 11. Risks
The latches are declared (spring levers on hinges; the module's lock and eject spring are D6 joints switched
by the runtime hook from the levers' measured angles), not modelled hooks; the module's mass is raised.