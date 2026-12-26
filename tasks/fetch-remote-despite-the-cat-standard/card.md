# Fetch the remote despite the cat

| Field | Value |
|---|---|
| Setting / robot | Living room (BEHAVIOR-1K `Merom_1_int`, room `living_room_0` only, its armchair removed); Franka Panda, one arm, fixed base on a 0.30 m pedestal, facing +x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house, the sofa and the coffee table are BEHAVIOR-1K assets, the remote, the tray, the sofa's feet and the paw are the task's own |
| DIY | ×1 (`hook200`); 2 tool changes, with a change back to the stock fingers (4 if the cat strikes during the change) |
| Hidden property | the cat (a declared disturbance): when it bats the remote back (1–5 s after the remote first came out, at the first moment the tool is clear of it) and how deep (its centre 110–125 mm behind the front edge) |
| Author | Yunbei Zhang |

## 1. Scenario
The BEHAVIOR-1K sofa `sofa_xhxdqf` (the house's own, scale as in the house) is loaded again 66 mm higher and stands on
six 58 mm feet (the task's own, fixed; declared scene edit: the stock model sits 19 mm above the floor, so nothing could
be under it); its front edge is at y = 8.786, and the gap under it is about 100 mm right behind the edge and narrows to
62 mm from 80 mm behind it on. It is dynamic (it must not be pushed more than 30 mm), but not one of the parts: a
guarded move takes a part that the tool touches for one that it carries, and would stop on the sofa's own weight. Its
place is in every trace row. The TV remote (the task's own: 180 × 48 × 18 mm, 0.12 kg, a smooth case, μ 0.3 with
friction combine `min`, so a fingertip pressed on top can never out-pull the floor) lies on the floor under it, its
centre 108–125 mm behind the front edge (its pose is reported in the privileged mode). The coffee table
`coffee_table_fqluyq_0` (top z 0.387) carries a rimmed tray (the task's own: outer 244 × 100 mm, inner 236 × 92 mm, rim
16 mm, floor 2 mm, 0.35 kg, μ 0.6 combine `min`): the remote fits only within about ±16° of its long axis. The arm
stands on a 0.24 × 0.24 × 0.30 m pedestal at (3.02, 8.16), its base turned to face +x (so the hand's yaws for the sofa
side and for the tray are all within the API's range); the tool station (opening 500 × 500 mm: the rake
is 235 × 200 mm) is south-west of it at (2.55, 7.80). The armchair `armchair_qplklw_0` is removed (it loads sunk into
the floor).
Inspired by SwapBot (Zhang et al., 2026: closed-loop tool use and recovery); here the agent designs its own tool.

Declared disturbance (the cat): a padded paw (the task's own, 50 × 40 × 35 mm, 3 kg, gravity disabled, μ 0.6) is a part
parked below the house. Once the remote's whole footprint has first been in front of the sofa's edge, after a hidden
delay, at the first trace row (30 Hz) at which the remote lies on the floor (z < 30 mm) in front of the edge, nothing of
the robot touches it and the TCP is more than 0.12 m above the floor or more than 0.25 m away from the remote, the paw
appears 15 mm in front of the remote's near side and is driven by velocity (0.10 m/s toward the sofa, re-set every row,
angular velocity zero) until the remote's centre is the hidden depth behind the edge (or 0.40 m of travel, or 8 s); it
stops at once (`paw_blocked`) if the robot or its tool touches the remote or the paw; then it withdraws the way it came
and is parked. Once per episode; only through contact. Events `remote_cleared_sofa`, `paw_start`, `paw_pushed` /
`paw_blocked`, `paw_end`; each trace row carries the paw's phase.

## 2. Goal sentence
"The TV remote slid under the sofa. Put it in the tray on the coffee table. The cat is playing with it: once you
have got it out, it may bat it back under the sofa."

## 3. Design intent
Deep reach through a clearance the hand cannot enter (a long, low rake), a change back to the stock fingers, a carry
round the arm's base and a placement aligned with a narrow tray, plus a disturbance the agent cannot plan for: after the
remote first comes out, the cat may bat it back. A program that assumes "raked once = out" fails; the agent must keep
sensing the remote and redo the raking (and a tool change) when it happens. A solved run need not have met the cat: it
strikes only while the remote lies untouched on the floor, so a tool that grips the remote and lifts it at once never
gives it the chance. `verify.py` reports what happened (`paw`: when it struck, and `outcome` "pushed" or "blocked").

## 4. Why the stock gripper fails
The hand (63 mm thick) does not fit under the sofa, and low in front of it the arm is nearly stretched out: 50 mm above
the floor the stock fingers get to 10–65 mm behind the front edge at x = 2.70–2.85 and not even to the edge at x = 2.60,
far short of reaching behind the remote (its far side 130–150 mm deep), and pressing on the smooth case from above
cannot drag it. `controls/stock_only.py`: tilted fingers pushed in and lowered as far as the arm goes, and dragged back,
on three lanes. A sturdier rake (`controls/wrong_tool.py`: an 18 mm shaft and a 48 mm bar) stops at the sofa's underside
about 55 mm behind the edge: it does not fit between the remote and the sofa.

## 5. Tool structure
Open set. T00 → `hook200` (PA12 flange tool: a vertical shank, a 235 mm shaft 6 mm tall and a 200 mm bar hanging 12 mm;
TCP = the bar's underside centre, 219 mm ahead of the flange and 234 mm below it) → T00 (change back). Recovery: after
the cat bats the remote back, the rake again (re-mounted without a new print if the stock fingers are on).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
In the tray (touching only the tray; a touch counts from 0.5 N), inside (the whole footprint, with the case's 10 mm
corner radius, inside the tray's inner rectangle, 1 mm allowed), resting (underside within −2…+5 mm of the tray's floor,
tilt < 8°), released and still for the last ≥ 1 s, tray stays (< 25 mm, < 10° from its place after the settling,
touching only the table), sofa stays (< 30 mm, likewise), cleared (at some moment the whole footprint in front of the
sofa's edge), physics integrity (the paw: dynamic, gravity disabled, declared). The paw's times and outcome are
reported, not judged.

## 8. Stages
Remote in sight (its centre ≥ 20 mm in front of the edge) → cleared → lifted (50 mm above the floor) → in the tray →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2500 + 7 · seed)`). Varies: the remote's centre x U(2.42, 2.74), depth behind the
front edge U(108, 125) mm, turn ±U(5, 15)°; the tray's offset (±12 mm in x and y) and turn U(76, 110)°. Hidden: the paw's
delay U(1, 5) s and depth U(110, 125) mm.

## 10. Assets and licences
The house `Merom_1_int`, the sofa and the coffee table are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence:
downloaded by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The remote, the
tray, the sofa's feet, the paw, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The
Franka Panda is the robot of the platform.

## 11. Risks
The sofa is dynamic on six small feet: it must settle on them at the start. The cat may strike during the tool change (the remote is then checked again). The rake relies on guarded moves near
the floor (the TCP goes 4 mm below the floor's top on a drop, which the floor stops). The carry turns the hand by about 250°
in all while the arm swings round its base; a waypoint whose yaw falls behind the robot is moved to the API's edge.
