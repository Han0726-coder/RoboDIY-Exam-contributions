# Sample prep with two arms

| Field | Value |
|---|---|
| Setting / robot | Molecular-biology lab bench; two Franka Panda arms side by side (fixed bases at y = ∓0.32), each with its own tool station (340 mm deep) |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the lab, the rack, the tubes, the cap and the tray are the task's own, with NVIDIA SimReady props in the backdrop |
| DIY | ×3 (`gapfinger` on the left arm; `padgrip` and `tweezers` on the right arm); 4 tool changes, with a change back to the pads |
| Hidden property | the cap's thread hand (right or left) and its friction torque (1.15–1.60 N m) |
| Author | Yunbei Zhang |

## 1. Scenario
A bench (top z = 0.80) with two Franka arms facing +x, bases (0, ∓0.32, 0.812); their tool stations at (−0.05, ∓0.92)
(opening 250 × 150 mm, 340 mm deep). A single-row rack (blue, centre ≈ (0.48, 0) ± 10 mm) holds five 50 mL tubes along y at
32 mm pitch (Ø29 mm bodies: 3 mm gaps, 100 mm tall, a 6 mm neck boss Ø22 mm). Four are static open tubes. The capped
tube (hole 1, 2 or 3) is a link of a fixed-base articulation (`/World/Cell/Mech/TubeArt`): revolute about its axis in
the hole (0.02 N m rack friction), so it cannot tilt or lift but spins with the cap unless held. The cap (Ø31 × 16 mm,
knurled polypropylene, μ 1.0) is held to the tube's thread link while screwed on; the target tube is hollow (wall 1.5 mm, neck bore
Ø19 mm, 3 mm bottom). A green cap tray (inner 75 × 75 mm, 18 mm walls) stands at ≈ (0.40, −0.17); a glass graduated
cylinder (inner Ø22–26 mm, 150–180 mm deep, static, on a hex foot, in a retort stand) at ≈ (0.30, −0.44) holds a PTFE
stir bar (Ø6 × 12–14 mm, μ 0.1; its mass and inertia are raised to 15 g and 2e-6 kg m² for solver stability: at
4 g the squeezing tweezers squirted it out). Ported from the original two-arm sample-prep task of the RoboDIY task family (T28-H),
which builds on uncap-the-sample-tube (T14-H) and the stir bar of T8.

Declared mechanisms (`DECLARED_JOINTS`: `/World/Cell/Mech/`):
- Tube spin: revolute joint base → tube with a saturated velocity-0 drive (max torque 0.02 N m).
- Cap thread: revolute joint tube → thread link (an invisible, collision-free link) with a saturated velocity-0 drive
  whose maximum torque is the hidden friction torque, and a one-sided limit at the seat in the tightening direction (its
  side set by the hidden thread hand: right-hand loosens counter-clockwise from above, left-hand clockwise). The cap
  (the graded part, a free rigid body from the start, 0.2 mm above the shoulder) is held to the thread link by a fixed
  coupling joint (`/World/Cell/Mech/CapCouple`).
- Thread release: when the cap has turned 540° relative to the tube in its loosening direction, the coupling joint is
  switched off (a declared joint state change, listed in `audit.json`); the cap is then free on the neck. No pose writes
  to parts. The cap's axial travel on the thread is not modelled.
- Thread re-catch: a released cap that has been lifted ≥ 5 mm off the neck and set back on it (axis ≤ 1.5 mm, tilt
  ≤ 4°, bottom within 1.5 mm of the shoulder) and turned ≥ 20° the tightening way relative to the tube (turning it the
  other way first takes nothing off) catches the thread: the thread link's joint position is set to the cap's angle (160–520° short of the seat, the drives' velocity
  targets reset to 0) and the coupling joint is switched on again (listed in `audit.json`).

## 2. Goal sentence
"Unscrew the orange cap of the sample tube in the rack, take the magnetic stir bar out of the graduated cylinder and drop
it into the tube, then screw the cap back on tight; the tube must stay upright in its rack hole."

## 3. Design intent
Two-arm counter-holding: one arm must hold a tube that the other arm's twist would spin, through gaps far narrower than
the stock fingertips; torque transmission through printed pads; and a hidden property that only a measured test turn
reveals (which way the cap loosens: the seated cap does not move the tightening way); then a deep reach through a narrow
glass bore with a tool the cap pads cannot replace, and the recap: the change back to the pads, the holding arm back in,
and the same hidden hand now setting the tightening direction. A dependent chain with two arms that can collide.

## 4. Why the stock gripper fails
The stock fingertips (15 mm thick) cannot enter the 3 mm gaps to hold the tube body (they stop on the neighbouring
tubes); turned with the stock fingers alone, the cap drags the loose tube round in its hole, so the cap hardly turns
relative to it. Hard stock pads on the cap (μ 0.5, 70 N per jaw, r 15.5 mm) carry ≈ 1.1 N m, below the friction torque.
The stock hand stops on the cylinder's rim, 150–180 mm above the stir bar. `controls/stock_only.py`. The gap blades
printed in PA12 (`controls/wrong_tool.py`, μ 0.4) hold ≈ 0.8 N m: the tube slips in them.

## 5. Tool structure
Open set (≤ 3 prints for both arms). Left: T00 → `gapfinger` (TPU95A finger pair: 16 × 2.0 mm blades reaching 11 mm
past the TCP; TCP = blade centre on the gripping plane, 45 mm below the finger origin). Right: T00 → `padgrip` (TPU95A
finger pair: 12 × 4 mm pads; TCP 50 mm below the finger origin) → `tweezers` (PA12 finger pair: 5 × 3.5 mm prongs,
228 mm long; TCP 4 mm above the tips) → `padgrip` (re-mounted).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Cap unscrewed (thread released at some time), stir bar in the tube (centre ≥ 0.5 mm inside the bore wall, between the
bottom and the shoulder), cap screwed back on (thread engaged at the end after a release, within 30° of the seat), tube
upright in its hole (axis ≤ 1.5 mm, bottom ±2 mm, tilt < 3°), glassware intact (the arms' and tools' push on the cylinder ≤ 25 N,
averaged over 1/30 s, 0.1 s median), released and still for the last ≥ 1 s (no contact of either arm or tool with the
cap, the tube or the bar, |v| < 1 cm/s, |ω| < 0.1 rad/s), nothing dropped (no floor contact), physics integrity (parts
dynamic with gravity at the end; every joint on a part declared). A contact counts from 0.4 N on the cap or the tube and
0.1 N on the bar.

## 8. Stages
Cap unscrewed → stir bar out of the cylinder (its centre above the rim or beside the cylinder,
also if it was taken out before the cap was off) → stir bar in the tube → cap screwed back on →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(14000 + seed)`): the rack's place (±10 mm in x and y), the capped tube's hole (1–3 of
0–4), the tube's start yaw (±40°), the tray's place (±10 mm), the cylinder's place (±10 mm), inner diameter U(22, 26) mm
and depth U(150, 180) mm, the bar's length U(12, 14) mm and yaw. Hidden: the cap's friction torque U(1.15, 1.60) N m and
its thread hand (right or left, 50/50).

## 10. Assets and licences
The lab, bench, rack, tubes, cap, tray, cylinder, stand, stir bar and stations are authored by the scene (this repository, CC-BY-4.0); the stool
and bin are NVIDIA SimReady props in the image; the sky is an NVIDIA sky HDRI in the image. The Franka Panda is the
robot of the platform.

## 11. Risks
The thread release and re-catch switch a declared coupling joint between the cap and the articulated thread link off and
on (a free body cannot be released from an articulation at runtime; switching one joint keeps the episode repeatable,
which the earlier two-body swap did not); the cap's rise on the thread is not modelled; PhysX friction between the TPU pads and the knurled cap sets how much
torque the pads carry.
