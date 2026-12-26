# Open the pickle jar

In a BEHAVIOR-1K kitchen (OmniGibson), the robot unscrews the twist-off lid of a pickle jar standing in a counter holder
and leaves the lid on the counter. The lid (108 mm, 24 knurl ribs) is wider than the stock fingers open, its thread holds
4.6-5.4 N m, it must turn 92-100 deg before its lugs let go, and it may be greasy. The reference
solution prints C-shaped jaws whose pads carry teeth at half the knurl pitch: they key in between the ribs (a form lock),
twist the lid counter-clockwise in steps and regrasp until it has turned past the unlock angle, then lift it off and set
it down on the counter. Between scenes the torque, the unlock angle, the lid's surface, the jar's mass (all hidden) and
the jar's place change.

DIY ×1 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
