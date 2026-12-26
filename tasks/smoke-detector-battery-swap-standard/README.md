# Smoke detector battery swap

In a BEHAVIOR-1K home office (OmniGibson), the robot swaps the 9 V battery of a smoke detector lying face-down on the
desk: it slides the battery cover open, takes the old battery out past a spring latch and drops it in a bin, seats the
new one under the latch with its terminals toward the side the cover opens to, and slides the cover closed. The cover's only handle is a 1.6 mm slot and the
battery sits below the rim with no room to pinch it; which end of the bay holds the latch is not reported. The reference
solution prints a thin slot blade (it opens and closes the cover and probes both ends of the bay to find the latch) and
a vacuum cup with a prong that holds the latch back while the cup lifts the old battery out and lowers the new one in.
Between scenes the latch's end and spring (hidden), the detector's place and turn, the new battery's pose and the bin's
place change.

DIY ×2 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
