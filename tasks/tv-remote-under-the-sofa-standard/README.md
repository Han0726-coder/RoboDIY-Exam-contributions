# TV remote under the sofa

In a BEHAVIOR-1K living room (OmniGibson), the robot gets a TV remote out from under a sofa and puts it in a rimmed tray
on the coffee table. The remote lies out of sight in a gap of about 60 mm that the hand cannot enter, its far side 168-196
mm deep, and its pose is not reported until it is out, so it has to be found by touch or by looking under the edge with
the wrist camera. The reference solution prints a low rake (a 218 mm bar on a 253 mm shaft, 18 mm tall at the head) that
sweeps lanes under the sofa: it passes over the remote, drops behind it and drags it out; the stock fingers then carry it
round the arm's base and lower it into the tray along its length. Between scenes where the remote lies (hidden) and the
tray's place and turn change.

DIY ×1 · Home · OmniGibson 3.9.2 (Isaac Sim 5.1)
