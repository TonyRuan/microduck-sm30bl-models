from pathlib import Path
import sys
H=Path(__file__).resolve().parents[2]/'P6C'
sys.path.insert(0,str(H))
from utils import *
from brace import Brace
tags=['back0','right1','prone0','fl3','fr1']
def view():
 for suite in ('nominal','old64','fresh','wide','stalls','dropout'):
  V=[]
  for f in sorted((H/'out'/(suite+'_new')).glob('*.npz')):
   j=read(f.with_suffix('.json'));q=np.load(f)['qpos']
   for r in [z['t']for z in j['selection'] if z['choice']=='rise']:
    x=gravity(q[r*20-1::20])[90:220,0]
    if len(x):V.append((round(x.max(),4),f.stem,np.flatnonzero(x>.28)[0]+90 if x.max()>.28 else '-'))
  print(suite,sorted(V,reverse=True)[:8])
def load(tag):
 f=H/'out'/'wide_new'/tag;j=read(f.with_suffix('.json'));data=np.load(f.with_suffix('.npz'))
 r=next(z['t']for z in j['selection'] if z['choice']=='rise')
 m,p,d=setupjob(j);u=data['ctrl'];z,t,q=step(m,p,d,u[:r+90])
 err=abs(t[-1,:22]-data['qpos'][(r+90)*20-1]).max()
 print(tag,'err',err,flush=True)
 b=Brace();b.bias=u[r+89,4]-U['rise'][89,4]
 return m,p,d,b
if __name__=='__main__':
 view()
 with Pool(3)as p:p.map(lambda x:x,[])
 for t in tags:load(t)
