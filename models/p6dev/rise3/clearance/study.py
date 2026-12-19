from pathlib import Path
import sys
K=Path(__file__).resolve().parents[2]/'rise2/P6R'
sys.path.insert(0,str(K/'train'));sys.path.insert(0,str(K))
from engine import *
from recovery import U
A={a['tag']:a for a in gen(61720317,8)}
cases=['fb1','fb3','fl0','fl1','fl2','left6','right1','fl3','fb2']
@lru_cache(None)
def init(k,n=45):
 a=A[k];m,p,d=setupjob(a);start=U[a['case']]
 z,t,q=step(m,p,d,np.vstack([start,U['swing'][:n]]),True)
 s=np.load(K/f'out/paired_new/{k}.npz')['qpos'][:len(q)]
 assert np.max(abs(s-q))<1e-8
 return d
def test(k,u,n=45,end=80):
 m,p=plant(A[k]);d=copy.copy(init(k,n));z,t,q=step(m,p,d,u[n:end],True);l=20*(53-n)
 g=gravity(t)
 return np.array([q[l:,8].max()/RAD,q[l:,7].max()/RAD,max(np.convolve(z[:,6],np.ones(5)*.2,'valid')),g[-1,0],g[-1,1],g[-1,2],z[:,:4].max(),z[:,8].max()])
def run(k):
 U1=U['swing']
 for j in [1,0,2]:
  for width in [2,5,9]:
   for mag in (0,4,9,16):
    a=U1.copy();a[:,j]-=np.interp(np.arange(len(a)),[55-width,55,61,61+width],[0,mag,mag,0])*RAD
    print(k,j,width,mag,test(k,a).round(2),flush=True)
if __name__=='__main__':
 with Pool(2)as p:p.map(run,['fb1','fl0'])
