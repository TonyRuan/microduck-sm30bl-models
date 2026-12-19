"""Verify the published motion arrays from the selected trial indices, without rerunning training."""
from pathlib import Path
import sys,subprocess,numpy as np
H=Path(__file__).resolve().parent
from trim import correction
def verify():
 from extra import patch
 with np.load(H/'fine.npz')as f,np.load(H/'data/roll.npz')as a:
  for k,row in [('normal',302),('alt',308)]:
   print(k,np.max(abs(a[k]-correction(f['xs'][row]))))
   np.testing.assert_allclose(a[k],correction(f['xs'][row]),rtol=0.,atol=1e-12)
 x=patch(np.load(H/'extra.npz')['xs'][93]);x[44,5]+=np.deg2rad(4.)
 np.testing.assert_allclose(x,np.load(H/'data/slow.npy'),rtol=0.,atol=1e-12)
 with np.load(H/'resfit.npz') as f:
  y=f['values'][:,:,0]
  best=(y.mean(0)+.25*y.max(0)).argmin()
  assert list(f['params'][best])==[22.,6.]
 print('slow and retreat OK')
if __name__=='__main__':
 for p in ['train/engine.py','train/landing/fit.py','train/press/reproduce.py','train/brake/rebuild.py']:
  subprocess.run([sys.executable,'-B',str(H/p)],cwd=H,check=True)
 verify()
