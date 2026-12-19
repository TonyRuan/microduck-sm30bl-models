"""Recompute nominal recovery joint-limit constraint forces. Simulation only."""
from pathlib import Path
import sys
import mujoco as mj
import numpy as np

from back_policy import Controller
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent
if not (ROOT/'core.py').exists():
    ROOT=ROOT.parent/'MicroDuck_P5'
sys.path.insert(0,str(ROOT))
from core import load,setup,next20,limit

def audit():
    m=load('balance',235)
    d=setup(m,'back')
    for _ in range(100):
        next20(m,d,m.key_ctrl[0])
    policy=Controller(m)
    policy.reset(d)
    records=np.zeros((4320,m.njnt-1))
    for i in range(216):
        d.ctrl[:]=policy.act(d)
        for j in range(20):
            limit(m,d)
            mj.mj_step(m,d)
            for row in np.flatnonzero(d.efc_type==int(mj.mjtConstraint.mjCNSTR_LIMIT_JOINT)):
                axis=int(d.efc_id[row])
                records[i*20+j,axis-1]=abs(d.efc_force[row])
    print('joint peak_Nm peak_mean_5ms_Nm active_ms impulse_Nms')
    for i,values in enumerate(records.T):
        if not np.any(values>1e-8):
            continue
        mean5=np.convolve(values,np.full(5,.2),mode='valid')
        print(m.joint(i+1).name,round(values.max(),4),round(mean5.max(),4),
              int((values>1e-8).sum()),round(values.sum()*.001,5))

if __name__=='__main__':
    audit()
