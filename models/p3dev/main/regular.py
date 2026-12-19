from init import *
import numpy as np,multiprocessing as mp, mujoco as mj
sys.path.insert(0,str(S))
from feedback import TrimPolicy
def start(file):
 global m,d,lo,hi,r,sole,fr
 m=mj.MjModel.from_xml_path(str(S/file));d=mj.MjData(m)
 r=TrimPolicy(m,S/'p2.json')
 lo,hi=np.deg2rad(list(read(S/'bounds.json').values())).T
 sole=np.array([[i for i in range(m.ngeom) if m.geom(i).name.startswith(s+'_sole_')] for s in ['left','right']])
 fr=m.actuator_forcerange.copy()
def quick(q):
 p,(lag,ratio,seed),n=q
 r.p[:]=p;m.actuator_forcerange[:]=fr*ratio
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d);r.reset(d);z=d.subtree_com[1].copy()
 n=int(50*n);clear=np.empty((n,2))
 delay=np.random.default_rng(seed).integers(0,1+abs(lag),n) if lag<0 else [lag]*n
 Q,act,raw=np.empty((3,n*20,15));y=0
 for i in range(n):
  t=r.act(d)
  for j in range(20):
   if j==delay[i]:d.ctrl[:]=t
   k=i*20+j;mj.mj_step(m,d);Q[k]=d.qpos[7:];act[k]=d.actuator_force;raw[k]=12*(d.ctrl-d.actuator_length)-.22*d.actuator_velocity
  clear[i]=np.min(d.geom_xpos[sole,2],axis=1)-.00025
  y=max(y,abs(d.subtree_com[1,1]-z[1]))
  if abs(d.xmat[1,7])>.45 or d.subtree_com[1,2]<.75*z[2]:break
 a=act[:k+1];q=Q[:k+1];u=abs(raw[:k+1]);dx,dy,dz=d.subtree_com[1]-z
 err=np.rad2deg(np.max(np.maximum(lo-q,q-hi)))
 rms=(np.mean(a*a,axis=0))**.5;cap=.980665*ratio
 lift=np.min(np.quantile(clear[:i+1],.95,axis=0))*1e3
 swings=np.sum(np.diff((clear[:i+1]>.0015).astype(int),axis=0)>0,axis=0).min()
 return dict(rms=max(rms),total=rms@rms,dx=dx,dy=dy,y=y,lift=lift,sat=100*(u>=cap-1e-6).any(1).mean(),p99=max(np.quantile(u,.99,axis=0)),peak=u.max(),err=err,swings=swings,t=(i+1)*.02)
def penalty(v,n):
 return (.10*v['sat']+.12*v['p99']+v['rms']+.13*v['total']+.10*max(0,v['peak']-1.05)+2.6*v['y']+.075*max(0,4.3-v['lift'])+.085*max(0,(n-1.5)/.34-.46-v['swings'])+6.*max(0,.086*(n-1.34)-v['dx'])+1.8*max(0,v['err'])+1.7*max(0,n-v['t']))
if __name__=='__main__':
 file=sys.argv[1]+'.xml'
 template=read(S/'p2.json');x0=np.array(template['parameters']);rng=np.random.default_rng(1364)
 sc=np.array([0,.055,.25,.26,.043,.0015,.08,.3,.27,.18,.52,.23,.26,.23,.39,.18,.22,.19,.065,.0012,.08,.025,.07,.095,.085,.9,.015,.015,.08,.055,.05,.008,.15])
 xs=[x0];log=[]
 with mp.Pool(4,initializer=start,initargs=(file,))as pool:
  for gen in range(10):
   n=4.5 if gen<4 else 6.8 if gen<8 else 10.
   pp=xs[:3]
   while len(pp)<14:
    x=xs[rng.integers(len(xs))].copy()
    if rng.random()<.5:x=(x+xs[rng.integers(len(xs))])*.5
    x+=sc*rng.normal(size=len(x))*rng.uniform(.22,1)*(rng.random(len(x))<.32)*(.58 if gen>=6 else 1)
    pp.append(x)
   tests=[(0,1.,0),(-10,1.,8785),(5,.9,0)]if gen<7 else [(0,1.,0),(-10,1.,8785),(5,.9,0),(10,1.,0),(-10,1.,8776)]
   v=pool.map(quick,[(x,t,n) for x in pp for t in tests],chunksize=1);rows=[]
   for j,p in enumerate(pp):
    u=v[j*len(tests):(j+1)*len(tests)];w=[penalty(a,n)for a in u]
    rows.append(dict(params=p,score=1.8*w[0]+max(w)+np.mean(w),results=u,gen=gen))
   rows.sort(key=lambda z:z['score']);xs=[x['params']for x in rows[:5]];log+=rows
   t=rows[0];print(gen,t['score'],np.round([[z['dx'],z['dy'],z['rms'],z['sat'],z['err']]for z in t['results']],3).tolist(),flush=True)
   write(D/('regular_'+file[:-4]+'.json'),log)
