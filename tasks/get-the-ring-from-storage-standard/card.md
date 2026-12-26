# The ring in the cash box: pot, key, lock and lid

| Field | Value |
|---|---|
| Setting / robot | Home: an oak dresser with a cash box and three herb pots; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×5 (wide pot jaws `pot_jaws`, key holder `key_holder`, lid hook `lid_hook`, suction cup `tray_cup`, long tweezers `ring_tweezers`); 6 tool changes; `max_prints = 5` |
| Hidden property | which pot the key is under; which way the key turns; the lock's friction torque (0.08–0.16 N·m); the lid's magnetic catch (8–14 N); how hard the velvet holds the ring (0.5–1.5 N) |
| Author | Yunbei Zhang |

## 1. Scenario
A room at home (visual: oak floor, bookcase, window, picture, rug, a table lamp). The robot stands on a 12 mm riser plate on an
oak dresser (top z = 0.80).
- **Pots.** To its left, in a row along x, 190 mm apart, three terracotta herb pots (1.2–1.6 kg; foot ring Ø 100 mm and 18 mm tall,
  tapered body, rim band Ø 132 × 20 mm, 131 mm tall in all), each on a static saucer (Ø 136 mm, floor 30 mm above the dresser, rim 12 mm
  higher, a Ø 12 mm drain hole through its middle).
- **Key** (30 g): a flat bow 3 × 20 × 12 mm and a blade 3 × 8 × 22 mm. It stands in one saucer's drain hole, its bow in the hollow under the pot.
- **Cash box** (static, screwed down; 195 × 210 × 118 mm with its lid): a solid front block 40 mm deep; in it an escutcheon Ø 24 mm
  and 30 mm deep, at its bottom the lock cylinder with a keyhole 9.2 × 4.0 mm, chamfered; and a notch 16 × 34 mm before the
  lid's edge that goes on 10 mm under the lid, 9 mm high. The lid (153.5 × 210 × 10 mm, 1.0 kg) is lacquered (μ 0.12, `min` combine; not sealable) and
  flush with the block.
- **Inside:** a flat tray (132 × 188 × 10 mm, 0.35 kg) with 2.5–3 mm of play, its top 13 mm below the box's rim, a paper label
  (90 × 56 mm, a collider named `Label` that the platform's seal check refuses) at one of three places; under it velvet with a slot 24 × 40 mm, 75 mm deep; at
  its bottom the ring (Ø 21 mm, 4 mm band, 8 g).
- **To the right:** a felt mat (170 × 220 mm) and a jewellery dish (Ø 90 mm).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`), all joints world → part:
- `Turn`: the lock cylinder's revolute joint with a Coulomb friction torque (saturated velocity-0 drive, the hidden 0.08–0.16 N·m) and limits
  that let it turn only the opening way (hidden), up to 92°. The key turns it by real contact of its blade in the keyhole.
- `Hinge`: the lid's revolute joint at the box's back top edge, 0–110°, lightly damped (0.005 N·m·s/°): past upright the lid falls slowly
  back to its stop.
- `Bolt`: a fixed joint on the lid, switched off once the cylinder has turned 85° (one declared state change, logged as `unlocked`).
- `Catch`: the magnet, a D6 joint at the lid's front edge that only keeps it from rising; PhysX breaks it above the hidden 8–14 N.
- `Velvet`: a fixed joint on the ring with breakForce = the hidden 0.5–1.5 N, whatever the direction of the pull; its breakTorque (1e6) never decides.

## 2. Goal sentence
"Fetch the ring out of the locked cash box and put it into the jewellery dish: the key is under one of the herb pots; lay the box's inner
tray on the felt mat, and leave the herb pots standing on their saucers."

## 3. Design intent
A long dependent chain in which no step can be skipped or reordered: the pot covers the key, the bolt holds the lid until the key has turned, the
lid covers the tray, the tray covers the ring. Each step asks for another kind of tool (span, slenderness with a wrist
turn, an undercut, suction beside a label, reach), and the pot that was set aside has to be remembered at the end.

## 4. Why the stock gripper fails
- Pots: rims Ø 132 mm, the fingers open 80 mm; they stop on the rim, along the row and across it.
- Lock: the closed pair is 18 × 30 mm at its tips, the escutcheon Ø 24 mm: it stops on the rim, and the bow of the seated key lies 18 mm
  below that. The fingers can take the key by the top of its bow and drop it into the keyhole (a trial run did), but not turn it there.
- Lid: flush, slippery, no edge. One finger alone jams in the 16 mm notch about 10 mm down, level with the lid's underside, so
  nothing of it gets under the lid; pressed against the edge and pulled up it slides off (μ 0.12), on the unlocked lid too.
- Tray: 132 × 188 mm, wider than the jaws open, 2.5–3 mm gaps, no edge to hook.
- Ring: 75 mm down a slot 24 mm wide; the fingers reach 46 mm below the hand.

`controls/stock_only.py` (each pot in two directions, the escutcheon with closed and open fingers and a wrist turn, a finger in the
notch) stops on the rims and moves nothing: no stage. `controls/wrong_tool.py` runs the reference with a key holder whose blades are wider than the escutcheon
(26 mm): it finds and lifts the key, but its blades stop on the escutcheon's rim with the key's blade still above the keyhole (public
scene): two stages.

The printed tools do not replace each other either: the pot jaws are 40 mm wide, the holder reaches 52 mm below the hand (the slot is 75 mm deep), the cup
does not seal on the lid, the hook finds no undercut on the tray, and the thin tweezers, closed and tilted 30–41° into the notch, stop
on its floor before they get under the lid (tried on the unlocked lid in the public scene: it did not move).

## 5. Tool structure
Open set: stock fingers T00 plus at most 5 printed designs per episode (`max_prints = 5`, 60 s each). Reference sequence:
T00 → `pot_jaws` → `key_holder` → `lid_hook` → `tray_cup` → `ring_tweezers` → `pot_jaws` (6 tool changes, 5 prints). Recovery: a key that does not
come up is pinched again, one that does not enter is tried again with small offsets, a lid that slips off is hooked again, a cup that does not
seal is moved to another spot beside the label, a ring that slips is taken again.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `ring_in_dish` | at the end the ring's middle ≤ 40 mm from the dish's middle, its lowest point ≤ 10 mm above the dish's floor |
| `lock_opened` | the lock cylinder turned 85° the opening way, and in the first row in which it had, the key was in the keyhole: its middle ≤ 5 mm from the lock's axis, its bow ≤ 18 mm above its seat (its blade is 22 mm long) |
| `lid_open_or_closed` | at the end the lid ≥ 95° on its hinge, or ≤ 3° |
| `tray_on_mat` | at the end the tray's middle ≤ 40 mm from the mat's middle, its underside within 3 mm of the mat's top, tilt ≤ 3° |
| `pots_back` | at the end each pot's middle ≤ 15 mm from its saucer's middle, its foot within 3 mm of the saucer's floor, tilt < 5° |
| `no_pot_tipped_over` | no pot ever tilted more than 30° |
| `released_and_still_1s` | for the last ≥ 1 s: the four state conditions hold, no robot/tool contact with a part (≥ 0.5 N; key 0.25 N, ring 0.07 N, a little less than their weight), no vacuum hold, every part slower than 1 cm/s and 0.1 rad/s (finite differences of the logged poses) |
| `nothing_dropped` | no contact of a part with the floor from the same forces on |
| `physics_integrity` | parts dynamic with gravity; every joint on a part declared |

## 8. Stages
1. `pot lifted`: a pot 20 mm above its saucer's floor. 2. `key in sight`: the pot over the key lifted 30 mm or moved 70 mm (or the key moved 20 mm).
3. `key in the lock`: its bow at most 4 mm above its seat, within 2 mm of the lock's axis. 4. `lock open` (with the key in it). 5. `lid open` (95°).
6. `tray on the mat`. 7. `ring in the dish`. 8. `pots back`. 9. `done`: every predicate holds.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(212000 + seed)`): the box ± 10 mm and ± 5°, the row of pots ± 8 mm (each ± 3 mm), their masses, the
mat ± 10 / 8 mm, the dish ± 8 / 10 mm, the key's yaw (any), the keyhole's rest angle (28–52° from the box's depth), the label's place (middle, left,
right), the slot's place (± 12 / 30 mm) and the ring in it. Hidden: the pot over the key, the opening way, the friction torque, the magnet, the
velvet's hold.

## 10. Assets and licences
Every object is authored in `scene.py` (this repository, CC-BY-4.0); the indoor sky image is the platform's
(`hospital_room_4k.hdr`). The Franka Panda is the robot of the platform.

## 11. Risks
- The bolt, the magnet and the velvet's hold are joints, not contact physics; the magnet does not come back when the lid is closed again.
- The box, the saucers, the mat and the dish are static.
- Printed tools are rigid in the simulator: thin blades do not bend or break under loads that would break them in reality.
- The key has about 7° of play in the keyhole and can twist in the jaws: a test turn has to be larger than that before it says anything, and
  the hand has to turn further than the lock's 85° (the instruction says so).
