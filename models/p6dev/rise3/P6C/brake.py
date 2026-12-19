"""50 Hz anticipatory braking during recovery. One instance per rise stage."""
import numpy as np
from pathlib import Path
with np.load(Path(__file__).with_name('brake.npz'),allow_pickle=False) as trained:
    PULSES=trained['pulses']*np.pi/180.

class Brake:
    def __init__(self):
        self.choice=-1
        self.amplitude=1.

    def step(self,d,i,u):
        if i==90:
            w,x,y,z=d.qpos[3:7]
            gx=2*(x*z-w*y)
            if gx>.21:
                self.choice=0
            elif -.02<gx<.03:
                self.choice=1
            elif .03<=gx<.070:
                self.choice=2
                # Fade the late-tilt correction to zero at the edge of the nominal band.
                self.amplitude=min(1.,(.070-gx)/.015)
        if self.choice<0 or not 90<=i<140:
            return u
        action=self.amplitude*PULSES[self.choice,i-90]
        v=u.copy()
        v[2:7]+=action
        v[12:15]-=action[:3]
        return v
