# Blue book from the packed shelf

| Field | Value |
|---|---|
| Setting / robot | Attic study (BEHAVIOR-1K `house_double_floor_upper`, room `bedroom_2` only, its swivel chair removed); Franka Panda, one arm, fixed base on a pedestal, facing −x |
| Simulator | OmniGibson 3.9.2 on Isaac Sim 5.1, PhysX 5 (CPU dynamics, 240 Hz, TGS); the house and the bookcase parts are BEHAVIOR-1K assets, the books are the task's own |
| DIY | ×1 (`low_hook`); 2 tool changes, with a change back to the stock fingers |
| Hidden property | the headroom between the blue book's top and the bookcase's top board (15–21 mm; not reported) |
| Author | Yunbei Zhang |

## 1. Scenario
The study desk `desk_uqcmzf_0` (top z = 0.717 m). On it, a small bookcase assembled from BEHAVIOR-1K parts
(`bookcase_shelf/ymtnqa` bottom board 23 mm, `bookcase_top/pfiole` top board 40 mm, two `bookcase_side/bxfkjj` sides
30 mm, `bookcase_back/gjsnrt` back 20 mm; fixed, scaled to the row), its front at x = 3.03–3.06 and its centre at
y = −3.99…−3.93. Inside, twelve hardcover books (the task's own rigid boxes, μ 0.5; 20–40 mm thick, 212–230 mm tall,
160–180 mm deep, 550–750 kg/m³) stand in one row, spines toward the robot, packed with 0.4 mm of total side play. The
blue book (28–40 mm thick, 232–240 mm tall) is the tallest, 5th to 8th from the south. Behind the row: a 25–40 mm gap to
the back panel. Above the blue book: 15–21 mm to the top board (hidden). The arm stands on a 0.40 × 0.40 m pedestal at
(3.54, −3.60), base z = 0.86, turned to face −x; the tool station (opening 500 × 500 mm: the hook is 230 mm long) is
north of it at (3.60, −2.98). No declared mechanism.

## 2. Goal sentence
"Take the blue book from the middle of the tightly packed shelf and put it on the desk, lying flat."

## 3. Design intent
Access through a narrow clearance: to get behind the book, a tool must pass over its top, through a gap whose height is
not reported. It must be both long (reach over the 160–180 mm book) and very low; the headroom can be measured by touch
(a guarded upward probe) or estimated from the pictures of the `shelf` camera. Then a change back to the
stock fingers for the pick, a re-grip and a controlled topple to lay it flat.

## 4. What the stock gripper can do (measured)
A printed tool is not strictly needed. The blue book stands 2–27 mm above its neighbours (public scene: 21 mm), so tilted
stock fingers can pinch the free top of its sides at the spine and draw it out; the less it stands out, the harder this
is. Lower down the neighbours leave no room for the jaws, the spine is flush with the row, and the fingers are too short
to reach over the 160–180 mm deep book to the gap behind it. `controls/stock_only.py`: a pinch across the top edge from
above and a friction drag on the spine's top edge do not move the book (the fingers meet the top board); one tilted pinch
pulls it out 180 mm and leaves it standing, so the control fails because it does not go on to lay the book flat. A
success therefore says something about tool design only together with its number of prints. A taller hook (`controls/wrong_tool.py`: 19 mm, the public scene's headroom is 16 mm)
cannot pass over the book.

## 5. Tool structure
Open set. T00 → `low_hook` (PA12 flange tool: 230 mm shaft, 12 × 4 mm, a 7 mm tip drop; 11 mm tall in all) → T00
(change back). Recovery: the pull is topped up if the hook engaged late.

## 6. Reference solution
Private: its program, its designs and its steps are with the maintainers (`robodiy pack`), not in this repository.

## 7. Success predicates
On the desk (touching only the desk; centre > 20 mm in front of the shelf or > 50 mm beside it, inside x 2.50…3.25,
y −4.65…−3.12). Flat (cover normal within 15° of vertical). Released and still for the last ≥ 1 s (touching only the
desk, < 1 cm/s). Neighbours stay (each other book touches only the shelf and books, moved < 25 mm, tilted < 12°: it
can lean up to 11° into the empty place). Clean (the blue book touches nothing but the shelf, the books, the desk, the
robot and its tools; a brush against the pedestal or the tool station is allowed). A touch counts from 0.5 N (all contact
forces of the pair added up). Physics integrity.

## 8. Stages
Blue book pulled out (its centre ≥ 40 mm in front of where it stood) → out of the shelf → on the desk → lying flat →
done.

## 9. What varies between seeds
`make_spec` (numpy `default_rng(9100 + seed)`): the blue book's place (5th–8th), every book's thickness, height, depth
and density, the gap behind the row (25–40 mm), the bookcase's front (3.03–3.06) and centre (−3.99…−3.93). Hidden: the
headroom above the blue book, U(15, 21) mm.

## 10. Assets and licences
The house `house_double_floor_upper` and the bookcase parts are BEHAVIOR-1K dataset assets (BEHAVIOR-1K dataset
licence: downloaded by each host with `robodiy platform data behavior`, mounted read-only, never redistributed). The
books, the pedestal and the tool station are authored by the scene (this repository, CC-BY-4.0). The Franka Panda is
the robot of the platform.

## 11. Risks
The headroom is small (15–21 mm for an 11 mm hook): the hook passes with 2–5 mm to spare. The topple relies on the
book standing on the desk long enough to be pushed near its top.
