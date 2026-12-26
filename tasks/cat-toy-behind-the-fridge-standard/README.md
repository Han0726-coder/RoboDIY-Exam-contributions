# Cat toy behind the fridge

In a BEHAVIOR-1K house (OmniGibson), the robot gets a cat toy out of the narrow gap behind the kitchen fridge and puts it
in a pet bed. The toy lies out of sight, 90-140 mm deep in a 35-45 mm gap the hand cannot enter, and a water line that
must not be touched lies across the gap behind it, so the toy has to be found before anything is lowered behind it. The
reference solution prints a gap hook (a 6 mm blade 230 mm long on a sideways jog, a 45 mm hook at its end) that
feels slowly into the gap until it meets the toy, drops just behind it and drags it out; the stock fingers then pick it
and set it down in the bed. Between scenes the gap's width, the toy's depth (hidden) and turn, and so the line's place
change.

DIY ×1 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
