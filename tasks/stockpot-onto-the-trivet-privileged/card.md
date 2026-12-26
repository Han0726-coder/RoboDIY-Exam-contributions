# Stockpot onto the trivet

| Field | Value |
|---|---|
| Setting / robot | Kitchen: a counter with sage cabinets; two Franka Panda arms, fixed bases |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU95A flange tool `pot_hook`, printed for each arm); 2 tool changes |
| Hidden property | the full pot's mass, handles included (5.8–6.6 kg); what one handle's rivets hold (40–47 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A kitchen (the backdrop of the can task; counter top z = 0.80). Two arms on riser plates at y = −0.32 (right) and +0.32
(left), both facing +x, each with its own tool station beyond its end of the counter. A black glass hob (270 × 300 ×
6 mm, static) at (0.40, 0); on it a full stockpot of soup (a free rigid body: 240 mm across, 200 mm tall, 5.8–6.6 kg
with its handles, hidden; its centre of mass 85 mm up) at (0.40, 0) ± 10 mm, turned ± 4°. Two loop handles 150 mm up its wall, toward
−y and +y: each a free rigid body made of a bar (46 × 6 × 10 mm, its inner face 8 mm off the wall) and two
posts (6 mm wide, at ± 20 mm; 0.4 kg). A cork trivet (static, 230 mm across, 12 mm thick) at (0.66, 0) ± 10 mm. All of it is
real PhysX colliders (the pot's body a 32-sided prism; each handle's bar and posts; the hob; the trivet).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the rivets, a fixed joint pot → handle for each
handle (`/Mech/RivetR`, `/Mech/RivetL`). The runtime hook measures the lift of the robot and its tools on each handle
(the upward part of their push on it, per 1/30 s row, averaged over the last 0.5 s; a push down and friction do not
count) and disables that handle's joint once, if the lift exceeds the rivets' hidden strength U(40, 47) N: the handle comes off and falls. Half the pot's
weight is 28–32 N (always below the strength), the whole pot 57–65 N (always above it). PhysX's own breakForce on
these joints was tried first: it broke them at loads well under the setting (the solver's joint force carries its
position-correction spikes when the arms step); a row's contact force also spikes past the strength for 0.1 s at the
start of a loaded arm's move (it dips a few mm and rebounds), hence the half-second average.

## 2. Goal sentence
"Move the full stockpot from the hob onto the trivet, touching it only by its handles and keeping it level."

## 3. Design intent
A heavy hot load for two hands: only the handles may be touched and their loops are too tight for a finger, so each arm
is meant to use a hook; one handle cannot carry the pot, so both must; and the soup forbids tilting, so with an API that moves
one arm at a time the two arms must take small turns, each bringing its handle to a common height.

## 4. Why the stock gripper fails
The inner fingertip (15 mm thick) does not fit the 8 mm gap between a handle's bar and the wall: lowered across the
bar, the inner finger stops on the hot rim, and closed they hold nothing under it (`controls/stock_only.py`).
This does not rule them out altogether: tilted clear of the rim and closed on the bar's two ends (46 mm apart), they can
hold the pot by friction, and in one test on the public scene they carried it to the trivet without a print (in two tests with heavier pots a bar crept out of the pads near the trivet). A hook made to go down the gap and lift the bar from inside, 9 mm thick
(`controls/wrong_tool.py`, `gap_hook`), does not go in. One hook on one arm lifts
its side only by tilting the pot past 5°, and its handle alone cannot carry the whole pot.

## 5. Tool structure
Open set: stock fingers T00 on both arms plus at most 3 printed designs per episode for both arms (60 s each).
Reference: each arm T00 → `pot_hook` (TPU95A flange tool: a blade 6 × 24 mm straight down 152 mm, at its foot a lip 6
mm thick and 28 mm wide pointing 12.5 mm along the tool's +x, its tip turned up 8 mm; TCP (7, 0, 146) = where the
bar's middle sits on the lip's top). Hooked on, the tip stands in the gap behind the bar between the posts (3 mm to
spare each side, 2.5 mm from the bar and from the wall) and the bar sits on the lip between the tip and the blade; the
hand's lower face is 136 mm above the bar, 96 mm above the pot's rim. Two tool changes, two prints of one design. A
first hook with a flat lip let the bars slide along the lips as the arms stepped in turns: the pot pitched 4° by
mid-carry; a tip 1 mm from the bar caught under it on some rises and the bar rode on the tip, sliding as before (the
reference now checks that the lip, not the tip, met the bar).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `on_the_trivet` | at the end the pot's base middle within 20 mm of the trivet's centre, its base within 2 mm of the trivet's top, tilt ≤ 2° |
| `never_tilted` | the pot's tilt never exceeds 5° |
| `handles_on` | each handle stays within 3 mm of its riveted place on the pot |
| `only_by_its_handles` | no contact of either arm or its tools with the pot's body (from 0.5 N), ever |
| `never_on_the_counter` | the pot never touches the counter (from 0.5 N) |
| `released_and_still_1s` | for the last ≥ 1 s no contact (from 0.5 N) of either arm or its tools with the pot or its handles, nothing attached, the pot moves ≤ 2 mm |
| `physics_integrity` | the pot and the handles dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Pot lifted (its base 10 mm above the hob) → over the trivet (within 20 mm) → on the trivet → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(93000 + seed)`): the pot's place (± 10 mm) and turn (± 4°), the trivet's place
(± 10 mm). Hidden: the pot's mass U(5.0, 5.8) kg plus two handles of 0.4 kg, and the rivets' strength U(40, 47) N.

## 10. Assets and licences
The pot, the handles, the hob, the trivet and the kitchen are authored by the scene (this repository, CC-BY-4.0; the
kitchen is that of the can task); Poly Haven indoor HDRI (CC0). The Franka Panda arms are the robots of the platform
(robodiy_sim.bimanual for the second arm).

## 11. Risks
The soup is not simulated: "never tilted" is the pot's tilt. The heat is a rule (no contact with the pot's body), not a
simulated temperature. The soup's slosh is modelled as damping on the pot (linear 0.5/s, angular 4/s): without it
the hanging pot's swing (its period about 0.8 s) grew to 4° as the arms stepped in turns. Each arm is position-controlled and gravity-compensated; under 28–32 N each hook sags a few mm,
which is why the reference brings each bar to the target by its measured height, not by the commanded one.
