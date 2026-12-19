"""P6B only. Simulation-side transfer to prone, starts after 100 ticks of back."""
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
def profile(d):
    w,x,y,z=d.qpos[3:7]
    return int(np.searchsorted([.164,.25,.325,.343],2*(x*x+y*y)-1))
def choose(d):
    return np.load(ROOT/'profiles.npy',allow_pickle=False)[profile(d)]
class Roll:
    def __init__(self,m,d):
        self.u=choose(d)
        self.i=0
        self.base=m.key_ctrl[0].copy()
    def act(self,d):
        if self.i>=len(self.u):return self.base.copy()
        u=self.u[self.i].copy()
        self.i+=1
        return u
