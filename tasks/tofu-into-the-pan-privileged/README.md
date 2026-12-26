# Tofu into the pan

In a BEHAVIOR-1K restaurant kitchen (OmniGibson), the robot oils a frying pan on the stove and moves a block of silken
tofu from the cutting board into the pan in one piece, without crushing it: the short version of the pan-fried tofu
task, with no cutting. Oil and the tofu's fragility are declared models: only printed TPU surfaces carry oil, and the
block crumbles above a contact pressure. The block's wetness and strength are hidden (a wetter block is stronger), so the
grip must be found by contact: squeeze a little, lift a few millimetres, check that it came along, squeeze more. The
reference solution prints two tools: a round TPU oil pad and wide soft TPU tongs (120 × 30 mm pads keep the pressure
low). Between scenes the tofu's wetness and strength (hidden) and the places of the pan, the board and the tofu change.

DIY ×2 · Kitchen · OmniGibson 3.9.2 (Isaac Sim 5.1)
