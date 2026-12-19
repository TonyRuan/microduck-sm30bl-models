from basics import *
from multiprocessing import Pool
H=np.array([0,0,-27.9,-36.9,3.7,-6.6,-.3,0,0,0,0,0,27.9,36.9,-3.7])
ref=H[2:7];lo=np.array([-50.,-82,-50,-51,-48]);hi=np.array([80.,34,70,14,48])
def make(q,m,zero=False):
 x=np.zeros(q.shape[:-1]+(15,)) if zero else np.broadcast_to(m.key_ctrl[0],q.shape[:-1]+(15,)).copy()
 x[...,2:7]+=(q-ref)*DEG;x[...,12:15]-=(q[...,:3]-ref[:3])*DEG
 return x
def begin(case,dt,rate):
 global m,d,saveq,old,step,start,sign,sub,limit,source
 source=case;m=load(dt=dt);sub=round(.02/dt);limit=rate*.02*DEG
 d=setup(m,case);run(m,d,d.ctrl,2)
 saveq=d.qpos.copy();old=d.qvel.copy();step=d.ctrl.copy()
 sign=1 if case=='prone'else -1;start=m.key_ctrl[0].copy()
def path(a,step,m,limit,stay=0):
 ctrl=make(a[:,:5],m);n=np.rint(a[:,5]*50).astype(int)
 p=step;us=[]
 for u,k in zip(ctrl,n):
  diff=u-p
  us.append(p+np.clip(diff,-np.arange(1,k+1)[:,None]*limit,np.arange(1,k+1)[:,None]*limit))
  p=us[-1][-1]
 if stay:
  k=int(stay*50)
  us.append(p+np.clip(m.key_ctrl[0]-p,-np.arange(1,k+1)[:,None]*limit,np.arange(1,k+1)[:,None]*limit))
 return np.vstack(us)
def eva(args):
 x,stay=args;d.qpos[:]=saveq;d.qvel[:]=old;d.qacc_warmstart[:]=0
 u=path(x,step,m,limit,stay)
 state=np.empty((len(u),22));res=np.empty((len(u),4));coll=0
 for i,c in enumerate(u):
  d.ctrl[:]=c;mj.mj_step(m,d,nstep=sub);state[i]=d.qpos
  res[i,:3]=d.subtree_com[1];res[i,3]=d.ncon
  if d.ncon:
   for g,h in d.contact.geom:
    if g!=0 and h!=0:coll+=1;break
 up=rot(state[:,3:7]);theta=np.arctan2(-up[:,0],up[:,2])/DEG
 sc=state[:,2]+.085*up[:,2]+.017*up[:,0]-.1*abs(up[:,1]);j=sc.argmax()
 return dict(x=x,s=float(sc[j]),j=int(j),end=sc[-1],z=state[j,2],maxz=max(state[:,2]),com=res[j,2],angle=theta[j],end_angle=theta[-1],at=state[j,7:14]/DEG,tilt=max(abs(up[:,1])),coll=coll,vel=np.linalg.norm(d.qvel[:6]))
if __name__=='__main__':
 case=sys.argv[1];rate=int(sys.argv[2]);rng=np.random.default_rng(12)
 n=400
 a=rng.uniform(lo,hi,(n,3,5));a[:70]=np.where(a[:70]>(lo+hi)/2,lo,hi)
 if case=='back':
  a[:180,0]=rng.uniform([12,-80,-45,-51,-46],[80,15,50,14,48],(180,5));a[:180,1]=rng.uniform([25,-80,-45,-51,-46],[80,15,50,14,48],(180,5))
 else:
  a[:180,0]=rng.uniform([-50,-20,-45,-51,-46],[-20,34,70,14,48],(180,5));a[:180,1]=rng.uniform([-50,-20,-45,-51,-46],[-20,34,70,14,48],(180,5))
 a[:,-1]=ref
 a=np.concatenate([a,rng.uniform(.35,.8,(n,3,1))],axis=-1);a[:,-1,5]=1.3
 with Pool(3,initializer=begin,initargs=(case,.002,rate))as pool:
  arr=[]
  for r in pool.imap(eva,[(x,0)for x in a]):
   arr.append(r)
   if len(arr)%50==0:
    out=sorted(arr,key=lambda v:-(v['s']+v['end']));save(D/f'{case}{rate}.json',out)
    print(len(arr),np.round([(z['s'],z['end'],z['z'],z['angle'],z['end_angle'],z['coll'])for z in out[:3]],3).tolist(),flush=True)
