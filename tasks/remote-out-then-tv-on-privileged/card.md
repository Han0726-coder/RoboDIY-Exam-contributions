# Movie night

| Field | Value |
|---|---|
| Setting / robot | Living room (BEHAVIOR-1K `Merom_1_int`, room `living_room_0` only, its armchair removed); Franka Panda, one arm, fixed base on a 0.30 m pedestal, facing +x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house, the sofa and the coffee table are BEHAVIOR-1K assets, the remote (with its power key), the tray, the sofa's feet, the paw and the TV are the task's own |
| DIY | ×2 (`side_rake`, `button_probe`); 3 tool changes, with a change back to the stock fingers (5 if the cat strikes during the change) |
| Hidden property | the cat (when it bats the remote back, 1–5 s after it first came out; how deep, 110–125 mm) and the power switch (soft: on at 3.2–4.0 N, broken at 9.5–11 N; stiff: on at 10.5–12 N, broken at 23–26 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The BEHAVIOR-1K sofa `sofa_xhxdqf` (the house's own, scale as in the house) is loaded again 66 mm higher and stands on six
58 mm feet (the task's own, fixed; declared scene edit: the stock model sits 19 mm above the floor, so nothing could be
under it); its front edge is at y = 8.786 and the gap under it about 60 mm. It is a dynamic part (it must not be pushed
more than 30 mm). The TV remote (the task's own: 180 × 48 × 18 mm, 0.12 kg, a smooth case, μ 0.3 with friction combine
`min`, so a fingertip pressed on top can never out-pull the floor) lies on the floor under it, its centre 108–125 mm
behind the front edge (its pose is reported in the privileged mode). The coffee table
`coffee_table_fqluyq_0` (top z 0.387) carries a rimmed tray (the task's own: outer 244 × 100 mm, inner 236 × 92 mm, rim
16 mm, floor 2 mm, 0.35 kg, μ 0.6 combine `min`): the remote fits only within about ±14° of its long axis. The arm stands
on a 0.24 × 0.24 × 0.30 m pedestal at (3.02, 8.16), its base turned to face +x (so the hand's yaws for the sofa side and for
the tray behind the robot are all within the API's range); the tool station (opening 500 × 500 mm: the rake is about 240 × 200
mm) is south-west of it at (2.55, 7.80). The armchair `armchair_qplklw_0` is removed (it loads sunk into the floor).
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

Declared power switch: the key is a separate cap (5 × 5 × 3 mm, 10 g, a part) in a 6 × 6 mm well 5 mm deep (72 mm from
the remote's centre along +x), joined to the remote by a prismatic joint along the remote's z (declared, under
`/World/Cell/RemoteJoints`) with a spring drive (stiffness k, target = rest) and a hard stop (travel); the two bodies do
not collide. Key force = the push of the robot and its tools on the key, averaged over a trace row (30 Hz; the rows' `N`). A
press registers when the key force stays ≥ F_on for 3 rows (0.1 s) and toggles the TV, but only while the remote lies on
the coffee table (its underside within −5…+15 mm of the table top); the key must be released (< F_on / 2) before the next
press. If the key force reaches F_max (as the median over 3 rows, 0.1 s) the switch is damaged for good. Soft: k 2.5 N/mm, 2.0 mm travel, F_on
U(3.2, 4.0) N, F_max U(9.5, 11) N; stiff: k 5 N/mm, 2.8 mm travel, F_on U(10.5, 12) N, F_max U(23, 26) N (50/50). The TV
(the task's own, visual only: a stand and a screen against the south wall at (3.00, 5.92)) shows an emissive panel while
it is on. Events `power_press`, `switch_damaged`; each trace row carries `tv`, `sw_damaged`, `key_N`, `presses`.

## 2. Goal sentence
"The TV remote slid under the sofa. Get it out, put it in the tray on the coffee table, and switch the TV on with the
remote's power button while the remote lies on the coffee table. The cat is playing with the remote: once you have got it
out, it may bat it back under the sofa."

## 3. Design intent
Three stages that feed each other (remote out → in the tray → TV switched from the tray), two different printed tools
plus a change back, non-prehensile raking under a 60 mm gap, a disturbance that must be detected by re-observing, and a
contact-only hidden property: the switch's force window. A press force tuned on a stiff remote breaks a soft one, and a
gentle press does not switch a stiff one: the press must ramp slowly and watch the TV.

## 4. Why the stock gripper fails
The hand (63 mm) does not fit into the 60 mm gap, and only 46 mm of the fingers stand out below it: they end short of the
remote's near side (at least 60 mm deep), let alone its far side (130 mm and more). `controls/stock_only.py`: tilted and
straight fingertip pushes and drags on three lanes; the arm cannot even bring the hand down to the floor at the edge in
these poses, and the remote stays where it is. A sturdier rake (an 18 mm shaft
and a 48 mm bar) would not fit between the remote and the sofa's underside.

The stock fingertips (18 × 15 mm) cannot enter the 6 mm well; a 9 mm probe (`controls/wrong_tool.py`) rests on its rim.

## 5. Tool structure
Open set. T00 → `side_rake` (PA12 flange tool: a vertical shank, a 225 mm shaft 6 mm tall and a 200 mm bar hanging 12 mm,
set 90 mm to one side of the shaft and level when the hand is tilted by 5°; TCP = the bar's underside centre. The arm hardly
reaches the left end of the remote's range: with the bar in line with the hand it gets behind the remote only in the right
half) → T00 (change back) → `button_probe` (PA12 flange tool: 16 mm stem, a tapered neck, a round 4 mm tip 20 mm long; TCP =
the tip's end, 145 mm below the hand's lower face). Recovery: after
the cat bats the remote back, the rake again (re-mounted without a new print if the stock fingers are on).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
In the tray (touching only the tray; a touch counts from 0.5 N), inside (the whole footprint inside the tray's inner
rectangle, to within 1 mm), resting (underside
within −2…+5 mm of the tray's floor, tilt < 8°), released and still for the last ≥ 1 s, tray stays (< 25 mm, < 10°,
touching only the table), sofa stays (< 30 mm; both from their places after the 1 s in which the scene settles), cleared (at some moment the whole footprint in front of the sofa's edge),
TV on at the end, switch never damaged, the key untouched in the last 1 s, physics integrity (the paw: dynamic,
gravity disabled, declared; the key's joint declared). The paw's start and end times are reported.

## 8. Stages
Remote in sight (its centre ≥ 20 mm in front of the edge) → cleared → lifted (50 mm above the floor) → in the tray →
TV on → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(2900 + 7 · seed)`). Varies: the remote's centre x U(2.42, 2.74), depth behind the
front edge U(108, 125) mm, turn ±U(5, 15)°; the tray's offset (±12 mm in x and y) and turn U(76, 110)°. Hidden: the paw's
delay U(1, 5) s and depth U(110, 125) mm; the switch (soft or stiff, its F_on and F_max).

## 10. Assets and licences
The house `Merom_1_int`, the sofa and the coffee table are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence:
downloaded by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The remote, the
tray, the sofa's feet, the paw, the TV, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The
Franka Panda is the robot of the platform.

## 11. Risks
The sofa is dynamic on six small feet: it must settle on them at the start. The cat may strike during the tool change (the remote is then checked again). The rake relies on guarded moves near
the floor (the TCP goes 4 mm below the floor's top on a drop, which the floor stops). The carry turns the hand by about 250°
in all while the arm swings round its base; a waypoint whose yaw falls behind the robot is moved to the API's edge.
