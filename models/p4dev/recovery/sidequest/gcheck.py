import sys
from pathlib import Path
k=Path(__file__).resolve().parents[2]/'MicroDuck_SM30BL_P4'
sys.path.insert(0,str(k/'geom'))
from cadcheck import *
g=Guard(k/'simulation/trainer.xml',groups=False);x=np.load('../results/back.npz')['qpos'][330,-15:].copy()
for n in [5,7,9,11,12,13,14,15,16,17]:
 l=-54.;h=-28.
 for i in range(10):
  j=(l+h)/2
  x[5:7]=np.radians([n,j])
  if g.contacts(x):l=j
  else:h=j
 print(n,h,n-h)
