# Uncap the sample tube with two arms

| Field | Value |
|---|---|
| Setting / robot | Molecular-biology lab bench; two Franka Panda arms side by side (fixed bases at y = ∓0.32), each with its own tool station |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the lab, the rack, the tubes, the cap and the tray are the task's own, with NVIDIA SimReady props in the backdrop |
| DIY | ×2 (`gapfinger` on the left arm, `padgrip` on the right arm); 2 tool changes (one per arm) |
| Hidden property | the cap's thread hand (right or left) and its friction torque (1.15–1.60 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A bench (top z = 0.80) with two Franka arms facing +x, bases (0, ∓0.32, 0.812); their tool stations at (−0.05, ∓0.92)
(opening 250 × 150 mm, 270 mm deep). A single-row rack (blue, centre ≈ (0.48, 0) ± 10 mm) holds five 50 mL tubes along y at
32 mm pitch (Ø29 mm bodies: 3 mm gaps, 100 mm tall, a 6 mm neck boss Ø22 mm). Four are static open tubes. The capped
tube (hole 1, 2 or 3) is a link of a fixed-base articulation (`/World/Cell/Mech/TubeArt`): revolute about its axis in
the hole (0.02 N m rack friction), so it cannot tilt or lift but spins with the cap unless held. The cap (Ø31 × 16 mm,
knurled polypropylene, μ 1.0) is coupled to the tube's thread link while screwed on; a green cap tray (inner 75 × 75 mm, 18 mm walls)
stands at ≈ (0.40, −0.17). Ported from the original two-arm tube-uncapping task of the RoboDIY task family (T14-H).

Declared mechanisms (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Tube spin: revolute joint base → tube with a saturated velocity-0 drive (max torque 0.02 N m).
- Cap thread: revolute joint tube → thread link (an invisible, collision-free link) with a saturated velocity-0 drive
  whose maximum torque is the hidden friction torque, and a one-sided limit at the seat in the tightening direction (its
  side set by the hidden thread hand: right-hand loosens counter-clockwise from above, left-hand clockwise). The cap
  (the graded part, a free rigid body from the start, 0.2 mm above the shoulder) is held to the thread link by a fixed
  coupling joint (`/World/Cell/Mech/CapCouple`), which alone carries it: the colliders of the tube's mouth (its
  neck and the top 3 mm of its body) are off until the thread lets go.
- Thread release: when the cap has turned 540° relative to the tube in its loosening direction, the coupling joint is
  switched off (a declared joint state change, listed in `audit.json`) and the colliders of the tube's mouth are switched on;
  the cap is then free on the neck. No pose writes
  to parts. The cap's axial travel on the thread is not modelled.

## 2. Goal sentence
"Unscrew the orange cap of the sample tube in the rack and put the cap in the cap tray; the tube must stay upright in
its rack hole."

## 3. Design intent
Two-arm counter-holding: one arm must hold a tube that the other arm's twist would spin, through gaps far narrower than
the stock fingertips; torque transmission through printed pads; and a hidden property that only a measured test turn
reveals (which way the cap loosens: the seated cap does not move the tightening way). A program written for one thread
hand turns the cap into its dead stop on the other scenes.

## 4. Why the stock gripper fails
The stock fingertips (15 mm thick, 18 mm wide) cannot enter the 3 mm gaps to hold the tube body (they stop on the neighbouring
tubes); turned with the stock fingers alone, the cap drags the loose tube round in its hole, so the cap hardly turns
relative to it. Hard stock pads on the cap (μ 0.5, 70 N per jaw, r 15.5 mm) carry ≈ 1.1 N m by friction, a little below the lowest friction torque (1.15 N m).
`controls/stock_only.py`. The gap blades printed in PA12 (`controls/wrong_tool.py`, μ 0.4) hold ≈ 0.8 N m: the tube
slips in them.

## 5. Tool structure
Open set, one tool per arm. Left: T00 → `gapfinger` (TPU95A finger pair: 16 × 2.0 mm blades reaching 11.5 mm past the
TCP; TCP = blade centre on the gripping plane, 45 mm below the finger origin). Right: T00 → `padgrip` (TPU95A finger
pair: 12 × 4 mm pads; TCP 50 mm below the finger origin).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Cap unscrewed (thread released), cap in the tray (centre inside the inner footprint, below the rim, lowest point
≤ 4 mm above the floor), tube upright in its hole (axis ≤ 1.5 mm, bottom ±2 mm, tilt < 3°), released and still for the
last ≥ 1 s (no contact of either arm or tool with the cap or the tube from 0.4 N, |v| < 1 cm/s, |ω| < 0.1 rad/s), nothing dropped
(no floor contact from 0.4 N), physics integrity (parts dynamic with gravity at the end; every joint on a part declared).

## 8. Stages
Cap loosening (90° its loosening way) → cap unscrewed → cap off the tube (its bottom 10 mm above the shoulder) → cap in
the tray → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(14000 + seed)`): the rack's place (±10 mm in x and y), the capped tube's hole (1–3 of
0–4), the tube's start yaw (±40°), the tray's place (±10 mm). Hidden: the cap's friction torque U(1.15, 1.60) N m and its
thread hand (right or left, 50/50).

## 10. Assets and licences
The lab, bench, rack, tubes, cap, tray and stations are authored by the scene (this repository, CC-BY-4.0); the stool
and bin are NVIDIA SimReady props in the image; the sky is an NVIDIA sky HDRI in the image. The Franka Panda is the
robot of the platform.

## 11. Risks
The thread release switches off a declared coupling joint between the cap and the articulated thread link (a free body
cannot be released from an articulation at runtime; switching one joint keeps the episode repeatable, which the
earlier two-body swap did not);
the cap's rise on the thread is not modelled; PhysX friction between the TPU pads and the knurled cap sets how much
torque the pads carry.
