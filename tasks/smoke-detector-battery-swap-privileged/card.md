# Smoke detector battery swap

| Field | Value |
|---|---|
| Setting / robot | Home office (BEHAVIOR-1K `Wainscott_1_int`, rooms `private_office_0` and `playroom_0`, chair `straight_chair_dxusxd_0` removed); Franka Panda, one arm, fixed base on a pedestal, facing +y |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house and the desk are BEHAVIOR-1K assets, the detector, batteries and bin are the task's own |
| DIY | ×2 (`slot_blade`, `latch_cup`); 3 tool changes (the blade is mounted again at the end, no new print) |
| Hidden property | which end of the battery bay holds the spring latch (+x or −x) and its preload (0.6–1.3 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The office desk `breakfast_table_skczfi_1` (top z 0.7892). The smoke detector (the task's own, ABS, a disc R 65 mm ×
40 mm) lies face-down in a cradle fixed to the desk; its body is a static collider built from 15 convex pieces (19
with the latch at −x: an empty pocket at +x then keeps the closed detector from showing the latch's end): the bay (x
−29…+29 mm, y ±14.25 mm, floor at 16.5 mm), the channel for the cover (x ≥ −36 mm, |y| ≤ 25.5 mm, z 37–40 mm), the
latch pocket and the lever notch at the latch's end. The cover (15 g, μ 0.05 combine `min`) and the latch (4 g, steel,
a 10 mm chamfer on top, its face 17.5 mm from the bay's centre) are dynamic parts on declared prismatic joints along
the detector's x, links of one small articulation whose base is fixed to the world: the cover 0–66 mm with a velocity
drive (target 0) capped at 10 N (rail friction), the latch 0–10 mm toward its end wall with a spring drive whose
target lies 5 mm past its rest stop (preload = stiffness × 5 mm). Batteries: 48.5 × 26.5 × 17.5 mm, 45 g, μ 0.5; the
old one centred in the bay (each end 4.75 mm from its wall; the latch overhangs it by 6.75 mm, its underside 0.3 mm
above the battery's top); the new one on the desk. A bin (100 × 100 × 50 mm, 150 g). The arm stands on a 0.24 × 0.24 m
pedestal at (−3.45, −0.33), base z = 0.86, facing +y; the tool station is east of it at (−2.85, −0.33).

## 2. Goal sentence
"Replace the battery in the smoke detector on the desk: put the old one in the bin and close the cover."

## 3. Design intent
Three access problems in a row that take one or two printed tools, plus a layout hidden until the cover is open: a
slot too thin for a fingertip, a battery with no pinch and a spring latch that the battery has to get past (a prong
holds the latch back, or the battery is tilted out from under it), at an end that the cover hides (then a camera or a
probe shows it). Orientation matters on re-insertion (terminals toward +x), and the cover has to be closed again at
the end.

## 4. Why the stock gripper fails (measured)
Fingertips pressed on the cover (1 mm past contact) and slid move it less than 1 mm (μ 0.05 top, 10 N rail friction: a drag would need a press of 200 N); a fingertip (18 × 15
mm) does not fit the 1.6 mm slot; with the cover open the battery offers no pinch (3 mm below the channel floor, 1 mm
at its sides) and the latch holds it. `controls/stock_only.py`: a friction drag, a fingertip at the slot, a straddle
of the cover's end, a pinch of the battery. A sturdier blade (`controls/wrong_tool.py`: 2 mm) does not enter the slot,
and the cover moves by about 2 mm at most.

## 5. Tool structure
Open set. T00 → `slot_blade` (PA12 flange tool: a stem and a 1.3 × 16 × 7 mm blade; TCP = its tip) → `latch_cup` (TPU95A
flange tool: a 22 mm vacuum cup and a 2 mm prong 24.75–26.75 mm along +x, its tip 0.4 mm below the lip; TCP = the lip's
centre) → `slot_blade` again. Recovery: if the new battery's required pick yaw is one the arm cannot take, it is first
turned 90° on the desk.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Seated (bay floor ±1 mm, tilt < 5°, axis ±1.5 mm, ≥ 0.5 mm under the latch, other end inside the bay, terminals within
20° of +x), latched (≤ 0.5 mm), cover closed (≤ 2 mm), old battery in the bin (touching only it), released and still for
the last ≥ 1 s, never dropped, physics integrity (the two joints are declared under `DetectorJoints`).

## 8. Stages
Cover opened (≥ 50 mm) → old battery out (10 mm above the bay floor) → old battery in the bin → new battery seated and
latched → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(1000 + 13 · seed)`). Hidden: the latch's end (±1) and preload U(3.5, 8) / 6 N. Varies: the
detector's place (±30 mm, ±20 mm) and turn U(−30, 30)°, the new battery's place (±30 mm) and turn U(−180, 180)°, the
bin's place (±30 mm).

## 10. Assets and licences
The house `Wainscott_1_int` and its desk are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset licence: downloaded by each
host with `robodiy platform data behavior`, mounted read-only, never redistributed). The detector, the batteries, the
bin, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is the
robot of the platform.

## 11. Risks
The drives' force caps act as the rail friction and the spring (measured: a blade in the slot pushes the cover with
10.0 N). In the version before the correction for platform 0.5.0 the two joints went straight to the world: the rail gave
way to about 0.3 N, so that fingertips could drag the cover open, and a prong could sink into the latch without moving
it. The spring keeps the force that it really had there (0.6–1.3 N preload, not the 3.5–8 N written then). The seat is
precise (0.5 mm from the far wall, 2.5 mm under the latch): the program centres the battery by observing it before
lowering it.
