# Unlock and open the cash box

| Field | Value |
|---|---|
| Setting / robot | Home: a home office, a cash box on the desk; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 key turner `keyturner`); 1 tool change |
| Hidden property | which way the key unlocks (clockwise or counter-clockwise) and its friction torque (0.15–0.35 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A home office (visual: oak floor, bookcase, window, chair, a monitor, a keyboard, a mug, a desk lamp). The robot stands
on an 8 mm riser plate on a wooden desk (top z = 0.78). A dark steel cash box (body 260 × 320 × 75 mm, 6 mm walls, 3.0
kg, on rubber feet μ 0.8; a cash tray and notes inside, visual) stands loose on the desk at (0.46, 0.02) ± 15 / 30 mm,
turned ± 10°. Along its front top edge runs a 36 mm ledge (15 mm thick); behind it the lid (222 × 322 × 15 mm, 0.5 kg)
is hinged along the box's back top edge, closed and locked. The lock is in the ledge: a round recess 23 mm across and 10
mm deep (a chrome rosette round it), in which the key's flat brass bow (2.5 × 20 mm) stands 6 mm up from the recess
floor, turned ± 15° from the box's y. Tool station at (−0.02, −0.60), beyond the desk's −y end.

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the box is the root link of a floating-base
articulation `/World/Cell/Mech/BoxArt`; its child is the key, on a revolute joint about the vertical through the recess
centre with a Coulomb friction torque (saturated velocity-0 drive, max torque = the hidden 0.15–0.35 N m) and limits
that let it turn only the unlocking way, up to 92° (which way is hidden). The lid is a free body on two joints box → lid
outside the articulation: the hinge (0…110°) with the lid's spring (a damped angular drive toward 105°, 0.04 N m/°, at
most 1.2 N m), and the latch, a fixed joint; when the key has turned 85° the unlocking way the scene switches the latch
off (one declared joint state change, listed in `audit.json`), and the spring opens the lid all the way back onto its
stop.

## 2. Goal sentence
"Unlock the cash box with its key, which is already in the lock, so that its spring-loaded lid opens."

## 3. Design intent
Access to a small recessed part, then a hidden direction found by touch: the tool must fit a 23 mm recess (the key in it is in sight) and engage a
2.5 mm bow so that the wrist's yaw turns the key; a guarded test turn tells which way it unlocks (the other way it does
not move), gently enough not to twist the loose box round on the desk.

## 4. Why the stock gripper is a poor tool here
The stock fingers are 18 × 15 mm each at the tip, 18 × 30 mm closed. The pair does not fit the 23 mm recess, closed or
across the bow: it stops on the ledge. A single upright finger just enters its mouth, fills it and stops on the bow's
top edge, 4 mm down; pressed there and swung round the lock, it shoves the loose box along and the key hardly moves.
The lid stays locked (`controls/stock_only.py`). This does not hold for every pose: with the exact poses known, one
finger tilted and pressed beside the bow has turned the key all the way, in several strokes, on the public scene.
`verify.py` accepts that, for the lock is really opened. A printed tool is the plain way, not the only one. A key
turner with a 24 mm shank (`controls/wrong_tool.py`, `keyturner_wide`) stops on the ledge as well; its slot never
reaches the bow.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `keyturner` (PA12
flange tool: a boss tapering to a 19 mm shank, 60 mm long, with a slot 3.4 mm wide and 7.5 mm deep across its tip
along the tool's y; TCP = the tip's centre). One tool change, one print. Wrong designs: a shank wider
than ~22 mm, a slot narrower than the bow or shallower than ~5 mm, a single blade too wide for the recess.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `unlocked` | the key turned 85° the unlocking way at some time (the lock opened) |
| `lid_open` | the lid at ≥ 95° on its hinge |
| `box_in_place` | the box's centre ≤ 25 mm from where it stood, tilted < 5° (turning is not judged) |
| `released` | no robot/tool contact with the box, the lid or the key (≥ 0.5 N), the vacuum off, in the last row |
| `still` | the box and the lid: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | the above for the last ≥ 1 s |
| `nothing_dropped` | no box/lid–floor contact > 0.5 N |
| `physics_integrity` | the parts dynamic with gravity at the end; every joint on them declared |

## 8. Stages
Lock open → lid lifted (30°) → lid open (95°) → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(25000 + seed)`): the box's place (± 15 / 30 mm) and yaw (± 10°), the key bow's rest angle
(± 15°). Hidden: which way the key unlocks (either, half the seeds each) and its friction torque U(0.15, 0.35) N m.

## 10. Assets and licences
The room, the desk, the cash box, its ledge, lid, lock and key are authored by the scene (this repository, CC-BY-4.0);
the station is the platform's; Poly Haven indoor HDRI (CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The key's resistance is a friction drive on an articulation joint and its one-way stop a joint limit; the latch is a
joint switched off at 85°; the lid's spring is an angular drive on the hinge; the key's shank and the lock's bolt are
not modelled.
