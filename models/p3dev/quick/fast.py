"""Physics-identical search helper. Results are screened at the step boundary and final checks use verify.py at 1 ms."""
from pathlib import Path
import os,sys,json,numpy as np,multiprocessing as mp
D=Path(__file__).resolve().parent
P2=D.parents[1]/'p2study'; S=Path(os.getenv('SIM',P2/'MicroDuck_P2'/'simulation')).resolve()
sys.path.insert(0,str(S))
import verify as v
mj=v.mj; v.O=D
read=v.read;save=v.save
pose=read(P2/'sprint'/'run80.json')
x0=np.array(pose['parameters'])
def pack(x,name):
 save(D/(name+'.json'),dict(pose,parameters=x,period_s=x[0],runup_s=x[1],source='Robust gait on P2 b10'))
def start():
 global m,d,r,e,cap,sole
 e=v.Test(os.getenv('XML','balance'),'tuned',1.,0)
 m,d,r=e.model,e.data,e.r;cap=m.actuator_forcerange.copy()
 sole=np.array([[i for i in range(m.ngeom) if m.geom(i).name.startswith(s+'_sole_')]for s in ['left','right']])
def fast(job,trace=False):
 x,t,lag,ratio,*seeds=job
 r.p[:]=x;m.actuator_forcerange[:]=cap*ratio
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d);r.reset(d)
 n=int(t*50)
 hist=np.empty((n,15));a=np.empty((n,15));q=a.copy()
 z=d.subtree_com[1].copy()
 rng=np.random.default_rng(seeds[0] if seeds else 8765+abs(lag))
 for i in range(n):
  target=r.act(d)
  wait=lag if lag>=0 else int(rng.integers(0,1-lag))
  if wait:mj.mj_step(m,d,nstep=wait)
  d.ctrl[:]=target
  mj.mj_step(m,d,nstep=20-wait)
  X,Y,H=d.subtree_com[1]-z
  rot=d.xmat[1].reshape(3,3)
  yaw=np.arctan2(rot[1,0],rot[0,0])
  hist[i,:3]=X,Y,H
  hist[i,3:6]=yaw,np.arctan2(rot[2,1],rot[2,2]),np.arcsin(-rot[2,0])
  hist[i,6:9]=d.qvel[3:6]
  hist[i,9:11]=np.min(d.geom_xpos[sole,2],axis=1)-.00025
  hist[i,11:]=d.site_xpos[1:,:2].ravel()
  a[i]=d.actuator_force
  q[i]=d.qpos[7:]
  if abs(yaw)>.55 or H<-.018 or abs(rot[2,1])>.38:break
 hist=hist[:i+1];a=a[:i+1];q=q[:i+1]
 if trace:return hist,q,a
 b=min(88,(i+1)//2)
 h=hist[b:];j=max(0,len(h)-48)
 X,Y,H,u,roll,pitch,wx,wy,wz,l1,l2,fx,fy,gx,gy=h.T
 err=np.rad2deg(max((q-e.envelope[:,1]).max(),(e.envelope[:,0]-q).max()))
 mean=np.mean
 flight=h[:,9:11]
 slip=np.linalg.norm(np.diff(h[:,11:].reshape(-1,2,2),axis=0),axis=-1)
 mask=(flight[:-1]<.0001)&(flight[1:]<.0001)
 stride=min(16,len(X)-1)
 amp=lambda v:float(max(abs(v))) if len(v) else 0.
 sat=(abs(a[b:])>m.actuator_forcerange[:,1]-1e-6).any(axis=1).mean()*100
 return dict(sec=(i+1)/50,dx=X[-1],dy=Y[-1],end=np.rad2deg(mean(u[j:])),yaw=np.rad2deg(amp(u)),drift=amp(Y),rate=np.rad2deg(amp(u[stride:]-u[:-stride])) if stride else 0.,sat=sat,err=err,rms=np.sqrt(np.mean(a[b:]**2,0)).max(),speed=(X[-1]-X[j])/max(.02,.02*(len(X)-1-j)),p=np.rad2deg(np.std(pitch)),rip=np.rad2deg(amp(pitch[stride:]-pitch[:-stride])) if stride else 0.,wr=amp(wx),lift=np.min(np.quantile(flight,.92,axis=0))*1e3,slip=slip[mask].mean()*5e4 if mask.any()else 100)
def info(z):
 return ' '.join(str(round(float(z[k]),4)) for k in 'sec dx dy end yaw sat speed rms lift slip err rip'.split())
if __name__=='__main__':
 opts=[]
 for k,choices in {5:[.017,.020,.022,.024,.026,.028],2:[5.8,6.1,6.4,6.75,7.1],14:[13.,14.,14.5,15.,15.5,16.],19:[.016,.019,.022,.024,.026,.028,.030],4:[.21,.24,.28,.30],8:[-5.9,-5.7,-5.5,-5.25,-5.1],18:[1.3,1.5,1.8,2.],25:[25,29,36,40],10:[8.,8.4,9.4,10],6:[.05,.2,.4,.6],3:[-.75,-.4,.25,.65],7:[4.8,5.1,5.6,6.]}.items():
  for val in choices:
   y=x0.copy();y[k]=val;opts.append((k,val,y))
 cases=[(0,1.),(10,1.)]
 with mp.Pool(3,initializer=start) as pool:
  rows=[]
  jobs=[(x,9,l,w)for k,val,x in [(0,.32,x0)]+opts for l,w in cases]
  for j,z in enumerate(pool.imap(fast,jobs)):
   k,val,x=([(0,.32,x0)]+opts)[j//2]
   rows.append(dict(k=k,value=val,lag=jobs[j][2],**z))
   print(k,val,jobs[j][2],info(z),flush=True)
   save(D/'survey.json',rows)
