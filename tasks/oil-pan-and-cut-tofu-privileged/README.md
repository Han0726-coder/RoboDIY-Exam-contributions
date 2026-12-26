# Pan-fried tofu

In a BEHAVIOR-1K restaurant kitchen (OmniGibson), the robot oils a frying pan on the stove, moves a block of silken tofu
from the cutting board into the pan without crushing it and cuts it in the pan into three equal pieces. Oil, the tofu's
fragility and cutting are declared models: only printed TPU surfaces carry oil, the block crumbles above a contact
pressure, and a thin printed edge cuts it at the nearest slice boundary. The block's wetness and strength are hidden (a
more slippery block is stronger), so the grip is best found by contact: squeeze a little, lift a few millimetres, check that it
came along, squeeze more. The reference solution prints three tools: a round TPU oil pad, wide soft TPU tongs (120 × 30 mm
pads keep the pressure low) and a 1.4 mm knife. Between scenes the tofu's wetness and strength (hidden) and the places of
the pan, the board and the tofu change.

DIY ×3 · Kitchen · OmniGibson 3.9.2 (Isaac Sim 5.1)
