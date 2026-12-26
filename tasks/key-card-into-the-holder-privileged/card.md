# Key card into the holder

| Field | Value |
|---|---|
| Setting / robot | Hotel room (BEHAVIOR-1K `hotel_suite_small`, `bedroom_0` only); Franka Panda, one arm, fixed base on a pedestal, facing −x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house is BEHAVIOR-1K, the glass top, card and holder are the task's own |
| DIY | ×1 (`card_cup`, a printed suction cup); 1 tool change |
| Hidden property | none beyond the scene (standard mode: the card's pose and the slot's place and lean are found with the cameras and by touch) |
| Author | Yunbei Zhang |

## 1. Scenario
The desk `desk_sjugsf_0` (top z = 0.820). On it, a 10 mm glass top (520 × 900 mm, fixed) in a wooden frame 12 mm wide
standing 5 mm proud of the glass. On the glass: a key card (ISO ID-1, 85.6 × 54 × 0.8 mm, 5–6 g, μ 0.4; one rigid box)
lying flat at (−4.84…−4.76, −0.12…0.02), turned 55–125°, inside a low wooden frame fixed to the glass (6 mm wide, 3 mm high,
1.5 mm from the card's edges all round; it lies and turns with the card); a card holder (1.2 kg; a 110 × 90 × 12 mm weighted base on a
felt pad, two walls and two end blocks forming a 3 × 64 mm slot 32 mm deep, leaning back 15–18°) at
(−4.88…−4.82, 0.36…0.44), turned 80–100°. The arm on a pedestal at (−4.28, 0.10), base z = 0.86, facing −x; the tool
station south of it at (−4.05, −0.50). No declared mechanism; the vacuum is modeled (a fixed joint made only after the
measured seal check, released on vacuum off).

## 2. Goal sentence
"Pick up the hotel key card from the glass desk and put it in the card holder."

## 3. Design intent
No graspable edge: a thin flat part on a hard flat surface, low inside a frame, then a precise insertion into a narrow leaning slot (the
part must be turned into the slot's plane, which a top-down grip cannot do).

## 4. Why the stock gripper fails (measured)
The card's edges are out of reach: its frame leaves 1.5 mm beside them, the stock fingertips are 18 × 15 mm, so they stand on
the frame or outside it (without the frame they do lift the card by its long edges); the card cannot be pushed out; pressing
one end does not raise the other. `controls/stock_only.py` tries all of these. `controls/wrong_tool.py`: a 62 mm cup (wider than the 54 mm card: the seal check fails, off
the card's centre and on it, and the card is never lifted).

## 5. Tool structure
Open set. T00 → `card_cup` (TPU95A flange tool: a Ø 16 mm stem, a Ø 28 mm cup; TCP = lip centre). No change back.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
Seated (lower end ≥ 20 mm below the mouth; within 1.5 mm of the slot's mid-plane; centre within 6 mm along the slot;
plane within 8°). Released and still for the last ≥ 1 s (touching only the holder, the vacuum off, < 1 cm/s). Never dropped
(never on the floor). A touch counts from 0.04 N (the card weighs 0.049–0.059 N). Holder stays (< 20 mm, < 5°). Physics integrity.

## 8. Stages
Card lifted (≥ 10 mm) → card in the slot (its lower end below the mouth, inside the slot) → card seated → done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(500 + seed)`): the card's place and turn (55–125°) and mass (5–6 g); the holder's place
and turn (80–100°); the slot's lean (15, 16, 17 or 18°).

## 10. Assets and licences
The house `hotel_suite_small` is a BEHAVIOR-1K dataset asset (BEHAVIOR-1K dataset licence: downloaded by each host with
`robodiy platform data behavior`, mounted read-only, never redistributed). The glass top, the frames, the card, the
holder, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0).

## 11. Risks
The slot leaves 1.1 mm per side for the 0.8 mm card; the tilt the reference needs (72–75°) is near the API's 75° limit,
which is why the slot leans 15–18°.
