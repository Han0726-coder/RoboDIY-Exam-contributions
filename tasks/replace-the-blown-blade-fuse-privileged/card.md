# Replace the blown blade fuse

| Field | Value |
|---|---|
| Setting / robot | Electronics: service cell in a warehouse bay, ESD workbench; Franka Panda, one arm, fixed base |
| Simulator | Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS) |
| DIY | ×1 (TPU fuse puller `puller`); 1 tool change |
| Hidden property | the blown fuse's pull-out force (15–35 N) |
| Author | Yunbei Zhang |

## 1. Scenario
The ESD bench and bay of the control-box tasks (mat top z = 0.78; the robot on an 8 mm riser plate). An open black PA66
fuse box (150 × 120 × 40 mm, deck z = 0.82) lies at (0.50, 0.03) ± 20 / 30 mm, yaw ± 6°. Its deck carries 24 ATO blade
fuses in 3 rows of 8 (heads 19.1 × 5.1 × 12 mm, colour = rating; blades = a 15.0 × 4.0 × 6.5 mm block): 6.6 mm pitch in a
row (1.5 mm gaps between broad faces), 23.1 mm between rows (4.0 mm gaps between head ends), an 8 mm rim 4 mm outside the
outer heads, two relays (26 × 26 × 28 mm) beside the field. The 23 good fuses are static colliders of the box. The
blown fuse (row 0–2, column 1–6, never at a row end; rating 7.5, 10, 15 or 20 A) is a free body (mass 20 g and inertia
1e-5 kg m², both raised for solver stability: at 8 g the squeeze of a thin blade sank into the head) in a real pocket (15.6 × 4.6 × 8 mm, 0.3 mm play per side, 0.8 mm lead-in chamfer);
its head is scorched black on top. A grey spare card (110 × 34 × 16 mm) at (0.34, −0.25) ± 20 mm, yaw ± 5°, holds three
loose spares in the same pockets at 32 mm pitch: the blown rating and two others, shuffled. An open red scrap bin (inner
90 × 70 mm, 36 mm walls) stands at (0.33, 0.28) ± 20 mm. Tool station at (−0.02, −0.60).

**Declared mechanism** (`DECLARED_JOINTS`: `/World/Cell/Retention/`): the blown fuse's grip in its socket is a breakable
D6 joint (world → fuse at its seated pose; transZ limit [−0.02, 0], other axes free): it resists only pull-out; PhysX
breaks it when the constraint force exceeds the hidden pull-out force. The emptied socket has no grip modelled: a spare
only rests in it (gravity and the pocket's contacts). Fuse head friction μ 0.55.

## 2. Goal sentence
"Replace the blown fuse in the fuse box: pull it out, drop it in the scrap bin, and push a spare fuse of the same
rating into its socket."

## 3. Design intent
Access-limited extraction: the only free space around the blown fuse's head is the pair of 4 mm gaps at its ends (1.5 mm
along its broad faces), so the tool's thickness, width and reach are set by the box's layout; the grip has to carry an
unknown pull (friction × jaw force, derated for long fingers); then a precise placement (0.3 mm play) of a part held in
the same thin jaws, with the right spare chosen by its colour.

## 4. Why the stock gripper fails
The stock fingertips (15 mm thick, 18 mm wide) fit neither the 4 mm gaps at the head's ends nor the 1.5 mm gaps along its
broad faces: they stop on the neighbouring heads or the rim, and closed there they squeeze nothing (or the tops of the
heads); the blown fuse stays in. `controls/stock_only.py` (end to end, across the row, a top pinch). The puller's layout
with 5 mm thick PA12 blades (`controls/wrong_tool.py`, `puller_thick`) does not enter the 4 mm gaps either.

## 5. Tool structure
Open set: stock fingers T00 plus at most 3 printed designs per episode (60 s each). Reference: T00 → `puller` (TPU95A
finger pair: a 14 × 6 mm stem tapering to a 6 mm wide, 2.4 mm thin blade 17 mm long; TCP = blade centre on the gripping
plane, 4.5 mm above the tips; about 57 N per jaw on the 19.1 mm head with the jaws commanded to 0: they act like springs,
3 N per jaw for each millimetre the part is wider than the command, up to the 68 N limit). One tool change, one print.
Wrong designs: blades thicker than ~3 mm or wider than ~8 mm (they hit the neighbours), fingers so long that the derated grip (70 N × 60 / tcp_z) with PA12
(μ 0.4) does not carry the pull, a stem too low (it lands on the heads).

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
| predicate | condition |
|---|---|
| `blown_fuse_in_bin` | centre inside the bin's inner footprint, below the rim; lowest point ≤ 6 mm above the bin floor |
| `spare_seated` | the spare of the blown rating: head bottom centre ≤ 1.0 mm from the socket axis, ± 0.8 mm of the deck, tilt < 3°, width axis within 5° of the socket's |
| `released` | no robot/tool contact with the blown fuse or a spare (≥ 0.19 N, the weight of a fuse; the contact points added up, so a squeeze counts), no vacuum hold, in the last row |
| `still` | every fuse: speed < 1 cm/s, angular speed < 0.1 rad/s (finite differences of the logged poses) |
| `hold_1s_final` | all of the above for the last ≥ 1 s |
| `nothing_dropped` | no fuse–floor contact ≥ 0.19 N (the weight of a fuse) |
| `physics_integrity` | parts dynamic with gravity at the end; every joint on a part declared |

## 8. Stages
Blown fuse out (its head 5 mm above the deck) → blown fuse in the bin → spare fuse seated → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(21000 + seed)`): the box's place (± 20 / 30 mm) and yaw (± 6°), the blown fuse's row and
column, all 24 ratings (the blown one from 7.5 / 10 / 15 / 20 A), the two other spares and the card's order, the card's
place (± 20 mm) and yaw (± 5°), the bin's place (± 20 mm). Hidden: the pull-out force U(15, 35) N.

## 10. Assets and licences
The fuse box, fuses, spare card and bin are authored by the scene (this repository, CC-BY-4.0); the bench, the bay and
the station are those of the control-box tasks (SimReady shelving, totes and drums from the image; Poly Haven
warehouse HDRI, CC0). The Franka Panda is the robot of the platform.

## 11. Risks
The socket's grip is a breakable joint (PhysX measures its constraint force each step); the blades of a fuse are one
block; the good fuses do not move; the emptied socket does not grip a spare.
