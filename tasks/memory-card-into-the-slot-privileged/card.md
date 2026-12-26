# Push the memory card into the slot

| Field | Value |
|---|---|
| Setting / robot | Electronics: an ESD workbench in a service cell; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (PA12 flange tool `cardpusher`); 1 tool change |
| Hidden property | how deep below the face the slot's click is (1.5–3 mm) |
| Author | Yunbei Zhang |

## 1. Scenario
An electronics service cell in a warehouse bay (the ESD bench of the reset and chip tasks; worktop z = 0.78; the robot
on a riser plate). An aluminium card dock (100 × 120 × 50 mm, static) stands at (0.50, 0.04) ± 20 / 30 mm, turned
± 10°. In its top face, 15 mm from its middle toward the robot, a card slot: a mouth 36 × 7 mm and 4.5 mm deep over
the card's channel, 32 × 5 mm and 46 mm deep (the dock's colliders are boxes around both). A memory card (CFexpress size, 38.5 × 29.6 × 3.8 mm; its mass raised from
15 g to 100 g and its inertia to 2e-5 kg m² for solver stability: the light card threw the pusher off with 20–60 N
contact spikes) stands in it, sticking 15 mm out. Its collider is a box 0.6 mm smaller on every side with a rest offset of 0.6 mm: things
touch it exactly at its visible faces (with a plain box the solver at times pushed a blade off the thin card sideways, by 2–3 mm and with thousands of newtons). The slide alone guides the card, 0.6 mm clear of the channel's walls;
its collisions with the dock are filtered out (contacts generated across that gap kicked the pusher sideways). Tool station at (−0.02, −0.60).

**Declared mechanisms** (`DECLARED_JOINTS`: `/World/Cell/Mech/`): the card is the link of a fixed-base articulation
(`/Mech/CardArt`): a vertical prismatic slide (from 16 mm out to a hard stop 0.5 mm past the hidden click) with a linear
spring drive (200 N/m, at rest 15 mm out with the card's weight: about 3 N at flush); the latch is a D6 joint world →
card outside the articulation, disabled at the start, whose limit holds the card 0.5 mm below the face. The runtime
hook switches the latch on once, when the card comes back up through 0.8 mm below the face after it has reached the
click.

## 2. Goal sentence
"Push the memory card into the card dock's slot until it clicks and stays in."

## 3. Design intent
A push into a thin opening, ended by feel: the tool must be thinner than the slot's mouth (7 mm) to follow the card
past flush, and the click it cannot see is found by probing: push a little deeper, let it come back, look whether it
stayed in, without ever ramming the hard stop behind the click.

## 4. Why the stock gripper fails
The fingertips are 18 mm wide and 15 mm thick, the mouth is 7 mm wide: held upright, they push the card only until it is flush with
the face, where they meet it (`controls/stock_only.py`); short of the click, the card springs back up. Tilted 45° with
`move_hand` (about the jaw axis), a rounded fingertip corner reaches at most 1.6 mm below the face when perfectly centred
(1.5 mm in a trial): short of the click, except where that is at its very shallowest (1.5–1.6 mm). Tilted about 35° the
other way, which only `move_joints` can do, the outer corner of one finger reaches at most 2.6 mm: in a trial it pushed the card
to a click at 1.67 mm, and the card latched. So where the click is not among the deepest, a card can be latched without a print. An 8 mm blade (`controls/wrong_tool.py`,
`cardpusher_thick`) does not enter the mouth either.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `cardpusher` (PA12
flange tool: a 10 × 10 mm stem and at its foot a flat blade 2 mm thick, 24 mm wide and 17 mm long, below a 3 mm taper; TCP = the middle of
the blade's edge). One tool change, one print. Wrong designs: anything thicker than about 6.5 mm at the edge. (First
versions pushed sideways into a slot in a side face: the arm's height wanders about 1 mm under a sideways push and the
tongue rode over a 2.1 mm SD card; a 3.8 mm card held by a D6 slide jittered under the oblique contacts. The final
slot is in the top face, pushed straight down, and the card's slide is an articulation joint. Without the mouth, the
blade's edge crossed the channel's top edges within the contact offset and was kicked sideways with 100-15000 N
spikes in about one push in five; the mouth keeps the blade 2.5 mm from its walls and at least 1.8 mm from the channel's edges.)

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `clicked` | the card reached the click at some time |
| `latched` | at the end the latch holds it, its top edge 0.2–1.2 mm below the face |
| `not_forced` | the push of the robot and its tools on it (`N` of the 30 Hz log: vector sum, averaged over 1/30 s) never above 40 N, as the median over any 0.1 s |
| `released` | no robot/tool contact with it (from 0.5 N) in the last row |
| `hold_1s_final` | latched and released for the last ≥ 1 s |
| `physics_integrity` | the card dynamic with gravity at the end; every joint on it declared |

## 8. Stages
Card pushed to the click → card latched → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(31000 + seed)`): the dock's place (± 20 / 30 mm) and yaw (± 10°). Hidden: the click's
depth U(1.5, 3.0) mm below the face.

## 10. Assets and licences
The dock and the card are authored by the scene (this repository, CC-BY-4.0); the bay and the ESD bench are those of
the electronics tasks (SimReady shelving, totes and drums from the image); Poly Haven warehouse HDRI (CC0). The Franka
Panda is the robot of the platform.

## 11. Risks
The push-push socket is declared (a spring slide and a latch switched on by the runtime hook, one joint state change);
the card's mass and inertia are raised.
