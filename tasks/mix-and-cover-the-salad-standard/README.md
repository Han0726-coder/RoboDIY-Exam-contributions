# Mix and cover the salad

In a BEHAVIOR-1K kitchen (OmniGibson), the robot stirs a two-colour salad (tomato cubes and cucumber chunks, unmixed at
the start) in a deep, straight-walled bowl until its mixing index M is at least 0.30 (a random mix gives about 0.5),
without spilling, then covers the bowl with its lid.
The hand does not fit in the bowl's opening and the stock fingers stop far above the salad. Once the robot has started,
a padded block may bump the bowl a few centimetres along the island (declared; when, from which side and how far are
hidden), so the lid must go where the bowl is now. The reference solution prints a long paddle and stirs with strokes
from the wall to just past the axis across the colour line, closed loop on the mixing index; it then changes back to
the stock fingers and lowers the lid by its knob onto the bowl's current pose. Between scenes the bowl's place, the
colour line's direction, the pieces' layout and the bump change.

DIY ×1 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
