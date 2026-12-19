"""Reconstruct the three braking ramps from CMA-ES checkpoint arrays."""
from pathlib import Path
import numpy as np
folder=Path(__file__).resolve().parent
def build():
 out=[]
 ids=[60,56,44]
 for sample,idx in zip(('back0','fl3','fr1'),ids):
  with np.load(folder/(sample+'.npz'))as src:
   coeff=src['x'][idx].reshape(6,5)
  pr=np.stack([np.interp(np.arange(65),[0,4,9,15,22,30,39,50],v)for v in np.eye(8)[1:-1]],1)
  out.append(pr@coeff*np.array([3.,4.,4.,3.,3.]))
 return dict(pulses=np.array(out),ids=np.array(ids))
if __name__=='__main__':
 f=next(p/'brake.npz' for p in folder.parents if (p/'brake.npz').is_file())
 with np.load(f)as frozen:
  for k,v in build().items():
   err=np.max(abs(v-frozen[k]))
   assert err<1e-12
   print(k,err)
