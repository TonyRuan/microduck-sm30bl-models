from pathlib import Path
import sys
K=Path(__file__).resolve().parents[2]/'P6C';sys.path.insert(0,str(K))
from utils import *
from recovery import Controller
from run import cases
def poses():
 for suite in ['nominal','old64','fresh','stalls','wide']:
  for f in sorted((K/'out'/(suite+'_new')).glob('*_cad.json')):
   x=read(f);s=f.with_name(f.stem[:-4]+'.json');a=read(s);q=np.load(s.with_suffix('.npz'))['qpos']
   for i in [v['t']for v in a['selection']if v['choice']=='roll']:
    t=np.asarray(x['other_frames'])-20*i;idx=t[(t>=1300)&(t<=1700)]
    yield suite,a['tag'],i,len(idx),q[20*i-1:20*(i+90):20]
if __name__=='__main__':
 z=list(poses())
 for suite,k,i,n,q in z:
  if not n:continue
  print(suite,k,i,n);print(np.rad2deg(q[65:81,7:10]).round(2).T);print(gravity(q[65:81]).round(3).T)
 np.savez('frames.npz',q=[x[-1]for x in z],bad=[x[3]for x in z],tag=[x[0]+'-'+x[1]for x in z])
