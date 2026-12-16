"""Uncalibrated finite point-patch material in SI units; one dispensed patch."""
import numpy as np

DOT_RADIUS = .008
GEL_SECONDS = .20
CURE_SECONDS = .9
STIFFNESS = 1600.
PEAK_SHEAR = 2.40

class Adhesive:
    def __init__(self,dot):
        self.dot = np.array(dot,dtype=float)
        self.wet_since = None
        self.wet_body = None
        self.anchor = None
        self.broken = False
        self.peak = 0.

    def wet(self,body,local,t):
        if self.anchor is not None: return
        if body is None or self.wet_body != body:
            self.wet_since = t
            self.wet_body = body
        if body is not None and t-self.wet_since >= GEL_SECONDS:
            self.anchor = (body,local.copy(),t)

    def force(self,point,velocity,t):
        f = -STIFFNESS*(point-self.dot) - 3*velocity
        f[2] = min(0.,f[2])
        strength = .04 + (PEAK_SHEAR-.04)*min(1.,(t-self.anchor[2])/CURE_SECONDS)
        self.peak = max(self.peak,float(np.linalg.norm(f)))
        if np.linalg.norm(f) > strength: self.broken = True
        return np.zeros(3) if self.broken else f
