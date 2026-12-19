"""50 Hz controls learned from a 2 s free settling period in P4 balance.xml.
Requires the direction-dependent torque and speed limit at every 1 ms step.
For nominal simulator tests only. No reset of the physical state, no external forces.
"""
from pathlib import Path
import numpy as np
class Controller:
    def __init__(self,m):
        self.m=m
        self.data=Path(__file__).resolve().parent
        self.done=False
        self.phase='wait'
        self.kind='front'
    def reset(self,d):
        w,x,y,z=d.qpos[3:7]
        pitch=np.degrees(np.arctan2(2*(w*y-x*z),1-2*(x*x+y*y)))
        self.kind='prone' if pitch<69. else 'ff'
        self.U=np.load(self.data/(self.kind+'.npy'),allow_pickle=False)
        self.i=0
        self.done=False
        self.phase='rise'
    def act(self,d):
        if self.i>=len(self.U):
            self.done=True
            self.phase='hold'
            return self.m.key_ctrl[0].copy()
        u=self.U[self.i].copy()
        self.i+=1
        return u
