from pathlib import Path
import numpy as np,sys,json
P=Path(__file__).resolve().parent;S=P.parent/'P6H_Sim'
sys.path.insert(0,str(S));from recovery import *
from probe.seat import apparatus,support
from core import *
if __name__=='__main__':
 for k in U:print(k,U[k].shape)
 for k in ('back','fb','left','right','fr','fl'):
  u=read(S/f'out/nominal_new/{k}.json');print(k,[(x['choice'],x['t'],np.round(x['up'],2).tolist())for x in u['selection']])
 m=apparatus({});print(m.actuator_ctrlrange.T/RAD)
 b=np.load(S/'out/nominal_new/back.npz')
 for i in range(0,91,4):
  g=225+i;print(i,np.round(fwd(b['qpos'][20*g-1,3:7]),3),np.rint(U['swing'][i]/RAD).astype(int),np.rint((ADJ['normal'][i]+SLOW[i])/RAD).astype(int))
