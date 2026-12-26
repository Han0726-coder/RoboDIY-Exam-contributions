# Bearing press, hidden stub

| Field | Value |
|---|---|
| Setting / robot | Industrial: a fitter's bench in a maintenance bay; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `bearing_driver`); 1 tool change |
| Hidden property | how far the stub stands above the seated bearing (2–14 mm); how hard the bearing goes in (40–60 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A maintenance bay in a warehouse (visual: concrete floor with aisle markings, a block wall, steel shelving with totes
and drums, a rack of spare gearboxes). The robot stands on a 12 mm riser plate on a steel fitter's bench (top z = 0.80).
A steel bearing housing (120 × 100 × 50 mm, bolted down) stands at (0.48, 0.05) ± 20 / 25 mm, turned ± 15°. In its top
face is a bore 30.2 mm across and 12 mm deep; a ball bearing (30 mm outside, 14 mm bore, 9 mm wide) has been started
into it (its underside 0.5 mm in). From the middle of the bore's floor a shaft stub 13 mm across stands up through the
bearing's hole, its top 2–14 mm above where the seated bearing's top will be. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the housing and the bearing are a fixed-base
articulation (`/Mech/Press`: the housing its root link, anchored to the world; collisions between them off: the joint
guides the bearing). The bearing slides down the bore on a prismatic joint along z (`/Mech/Press/Fit`, 0 to 11.5 mm
in) with a friction drive (a saturated velocity-0 drive, damping 10⁵ N s/m, capped at the hidden press force): below that
force the bearing creeps, at less than 1 mm/s.

## 2. Goal sentence
"Press the ball bearing down into its bore until it sits on the bore's floor."

## 3. Design intent
Press on the right surface, around an obstacle of unknown height: a bearing is driven home by pressing on its rings, and
the stub in its middle means the driver must be hollow or reach past the stub on one side, further than the stub stands; the press force is found only by
pressing. The instruction gives both ranges (up to 14 mm, 40 to 60 N), so a hollow deeper than 14 mm fits every scene:
a solved run shows the right tool and a controlled press, not that a hidden property was measured.

## 4. Why the stock gripper fails
The bearing starts 8.5 mm proud of the housing's face; the upright stock fingers can push it down to flush, but
the fingertips (18 × 15 mm) do not fit the 8.6 mm between the stub and the bore's wall, so they stop on the face 3 mm
short of home (`controls/stock_only.py`: closed, then open 14 mm, one either side of the stub, twice). One finger alone fits into the bore over a stub lower than 3 mm, but it stops on the stub, still short of home. With the hand
tilted 30–60° a corner of one finger goes in beside a low stub: with a 2.2 mm stub it stopped 0.7 mm short of home, with
the lowest (2.0 mm) 0.1 mm short after 12 poses. So on a few percent of the scenes (stub below about 2.5 mm) a stock
finger may just press the bearing home; that would be a real press, helped a little by the
bearing's own weight (while the robot touches the housing it sinks by 0.003 mm/s). A flat driver (`controls/wrong_tool.py`,
`bearing_driver_solid`: a solid 20 × 20 mm block) presses the bearing down until its face meets the stub's top, 2–11.5 mm
short of home (a stub higher than 11.5 mm keeps it off the bearing); pushed on hard it skids on the stub and gets about 1 mm deeper, still short of home.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `bearing_driver`
(PA12 flange tool: a stem, a disc 29 mm across and under it four blades 6 mm wide and 40 mm long, 8.5–14 mm out from
the axis at 90° steps; TCP (0, 0, 100) = the middle of the blades' lower ends). Boxes, not a round tube: the printer's
collision decomposition keeps them exact, where a tube's bore can come out narrower. One tool change, one print.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `bearing_home` | at the end the bearing has gone ≥ 11.0 mm of its 11.5 mm down the bore |
| `released` | no robot/tool contact with it (from 0.29 N, its weight) in the last row |
| `hold_1s_final` | for the last ≥ 1 s: home, untouched, speed < 1 cm/s |
| `physics_integrity` | the bearing dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Bearing below the face (8.5 mm in) → bearing home → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(57000 + seed)`): the housing's place (± 20 / 25 mm) and yaw (± 15°). Hidden: the stub's
height above the seated bearing U(2, 14) mm, the press force U(40, 60) N.

## 10. Assets and licences
The bench, the housing, the stub and the bearing are authored by the scene (this repository, CC-BY-4.0); the bay
backdrop is that of the bushing task (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI
(CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The press fit is a friction drive on a prismatic joint, not contact friction; the bearing does not collide with the
housing (the joint guides it), only with the tools. Its collider is one shape (a signed distance field): on a ring of convex
sectors tools were thrown sideways and the bearing jumped. A push of 40–60 N bends the arm about 1 mm sideways, which is
more than a wide driver's play in the bore. The bearing's balls and seals are visual.
