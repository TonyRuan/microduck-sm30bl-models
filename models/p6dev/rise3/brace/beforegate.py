"""P6R2's prone pressing and standing stage. Inputs are SI radians at 50 Hz."""
from pathlib import Path
import numpy as np

with np.load(Path(__file__).with_name('brace.npz'),allow_pickle=False) as archive:
    adjustment=archive['adjustment']
    reference=archive['reference']
    tuned=archive['gains']

class Brace:
    """One instance per press attempt. Must be reset before restarting the sequence."""
    def __init__(self,delta=adjustment,gains=tuned):
        self.delta=delta
        self.gains=gains
        self.bias=0.

    def step(self,d,i,u):
        v=u.copy()
        if i<len(self.delta):
            v[2:7]+=self.delta[i]
            v[12:15]-=self.delta[i,:3]
        if 61<=i<120:
            w,x,y,z=d.qpos[3:7]
            up=2*(x*z-w*y)
            gx,gy=reference[i-61]
            gain,look,gain2,look2,rate=self.gains
            if i>=81:
                gain,look=gain2,look2
            e=(gx-up)+look*(d.qvel[4]-gy)
            target=np.clip(gain*e,-.081,.081)*min(1.,(120-i)*.08333333)
            self.bias+=np.clip(rate*(target-self.bias),-.021,.021)
            v[4]+=self.bias
            v[14]-=self.bias
        return v
