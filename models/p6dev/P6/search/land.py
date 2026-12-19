"""CMA-ES of onset response. Follow up with full nonlinear replays and CAD checks."""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from fast import *
import cma,copy
from multiprocessing import Pool
H=D/'initial'
with np.load(H/'commands.npz')as a:base={k:a[k]for k in a.files}
routes=read(H/'routes.json')
def evolve(k):
 m=load();d=setup(m,k);u0=m.key_ctrl[0];U=base[k]
 n=52 if k in ('fb','fl','fr','ff')else 35
 T=np.empty((n,20,8));h=copy.copy(d)
 for i in range(n):fast(m,h,U[i],T[i])
 y=fwd(h.qpos[3:7]);c=.2 if k=='back'else .38 if k=='fb'else .34 if k in ('fl','fr') else .14 if k in ('left','right')else .265
 xs=np.array([-1,int(25*c),int(48*c),int(50*c)+6,n-1])
 B=np.stack([np.interp(np.arange(n),xs,v)for v in np.eye(5)[1:-1]],axis=1)
 scale=np.array([2,6,17,16,13,20,23,2,2,0,2,6,17,16,13])*RAD
 def evaluate(z):
  v=z.reshape(3,15).copy()
  if k in ('back','fb','ff'):v[:,11:]=v[:,1:5]*[1,-1,-1,-1]
  t=np.clip(U[:n]+(B@v)*scale,*m.actuator_ctrlrange.T);last=u0
  a=copy.copy(d)
  for i,u in enumerate(t):
   t[i]=last+np.clip(u-last,-6.78*RAD,6.78*RAD);last=t[i];fast(m,a,t[i],T[i])
  x=T.reshape(-1,8);head=max(np.convolve(x[:,5],np.full(5,.2),'valid'));floor=max(np.convolve(x[:,0],np.full(5,.2),'valid'))
  vel=x[:,6].max();over=x[:,1].max()/RAD;l=np.linalg.norm(y-fwd(a.qpos[3:7]))
  return (head+.22*floor+over*350+8*max(0,vel-8)+l*220+np.linalg.norm(a.qvel[3:6])*.9+np.linalg.norm(z)*.3,t,[head,floor,vel,over,l])
 es=cma.CMAEvolutionStrategy(np.zeros(45),.63,dict(popsize=10,seed=list(POSES).index(k)+188,verbose=-9))
 initial=evaluate(np.zeros(45));best=[initial]
 for i in range(18):
  pop=es.ask();ys=[evaluate(z)for z in pop];es.tell(pop,[v[0]for v in ys]);best=sorted(best+ys,key=lambda t:t[0])[:18]
 success=[];rank=0
 for loss,t,summ in best:
  V=U.copy();V[:n]=t
  if abs(np.diff(V[:n+1],axis=0)).max()>6.81*RAD:continue
  a=copy.copy(d);buf=np.empty((len(V),20,8))
  for i,u in enumerate(V):
   fast(m,a,u,buf[i])
   if i+1==routes[k]['turn_start'] and k!='ff' and fwd(a.qpos[3:7])[0]<.54:break
   if i+1==routes[k]['rise_start']and fwd(a.qpos[3:7])[0]>-.56:break
  else:
   e,h,v,w=metrics(m,a)
   if e<.085 and abs(h-.20333)<.011 and v<.06 and w<.42 and buf[100:,:,1].max()/RAD<.22:
    success.append((V,summ,rank))
    if len(success)>=3:break
  rank+=1
 print(k,np.round(initial[2],2),np.round(best[0][2],2),[(np.round(v[1],2),v[2])for v in success],flush=True)
 np.savez_compressed(H/(k+'_land.npz'),**{'pick%d'%i:v[0]for i,v in enumerate(success)})
if __name__=='__main__':
 with Pool(5)as p:p.map(evolve,['ff','back','right','fb','fl','fr','left'])
