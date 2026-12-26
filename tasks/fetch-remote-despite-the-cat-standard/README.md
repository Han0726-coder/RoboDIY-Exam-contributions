# Fetch the remote despite the cat

In a BEHAVIOR-1K living room (OmniGibson), the robot gets a TV remote out from under a sofa and puts it in a rimmed tray
on the coffee table. The remote lies 11-12 cm deep under it, where the gap is about 62 mm: the hand cannot enter. The
cat is playing with it: once the remote has come out, a padded paw may bat it back under the sofa, once, at a hidden
moment and to a hidden depth (a declared disturbance), so the robot has to keep checking where the remote is and redo
the raking (and the tool changes) when it happens. The reference solution prints a low rake (a 200 mm bar on a 235 mm
shaft, 18 mm tall at the head), drags the remote out, watches it with the rake held clear, rakes again if it went back,
and checks again after the change to the stock fingers, which then carry it round the arm's base into the tray along its
length.

DIY ×1 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
