"""Kinodynamic goal refinement from a stored rollout. No state editing in evaluated episodes."""
from replay import *
import pilot as env
def expand(task):
 out=[]
 for st,v,j in env.expand(task):
  q,qd,ctrl,_=st
  z,h,ax,w,u,H,vz,x,vx,wh=v
  tv=(rot(q[3:7])-rot(env.m.key_qpos[0,3:7]))[:2]
  angle=np.linalg.norm(tv)
  vel=np.linalg.norm(qd[3:5])
  pose=np.linalg.norm(q[7:]-env.m.key_qpos[0,7:])
  rate=np.linalg.norm(qd[6:])
  comv=np.linalg.norm(qd[:2])
  f=300-110*angle-5*vel-34*comv-.62*abs(h-215)-.32*abs(z-203)-.24*abs(x+13*vx-6)-.23*abs(x-5)-2*abs(vz)-17*pose-0.6*rate
  out.append((st,np.r_[v,f],j))
 return out
def refine(filename,seed=67,loops=140):
 _,case,speed,*_=filename.split('_');rate=int(speed)
 env.root(case,.001,rate)
 m=env.m
 rng=np.random.default_rng(seed);nodes=[];base=[]
 x=np.array(read(filename)['x']);t=0;state=env.initial;hist=[]
 for row,u in zip(x,[(np.asarray(row[:15]) if len(row)>6 else steps(m,[row],rate,mouth=3,hold=0)[0])for row in x]):
  n=round(row[-1]*50)
  part=env.expand((state,u,n))
  for state,v,j in part:
   base.append((state,v,hist+[np.r_[u,j*.02]],t+j))
  hist=hist+[np.r_[u,n*.02]];t+=n
 assert np.max(abs(state[0]-read(filename)['state'][0]))<1.e-8
 base=base[-14:];nodes=base[:]
 lo0=lo.copy();lo0[0]=-52.;hi0=hi.copy();hi0[0]=55
 seen={};best=-1.e4;wins=0
 def fitness(v):
  return v[-1] if len(v)>10 else 110.
 with Pool(3,initializer=env.root,initargs=(case,.001,rate))as pool:
  for it in range(loops):
   arr=np.array([a[1][:10]for a in nodes]);scores=np.array([fitness(v)for v in arr]);inp=[];parents=[]
   for _ in range(84):
    r=rng.random()
    if r<.16:i=rng.integers(len(base))
    elif r<.27:i=rng.integers(len(nodes))
    else:
     s=scores.copy()
     if r<.7:s+=arr@(rng.normal(size=10)*[.55,1,.6,5,5,.25,4,.18,6,3])*rng.uniform(.04,.85)
     i=s.__add__(rng.gumbel(size=len(nodes))*rng.uniform(1,16)).argmax()
    a=nodes[i];v=a[1];y=rng.random()
    if y<.24 or (fitness(v)>200 and y<.75):goal=ref.copy()
    elif y<.47:
     goal=ref+rng.normal(size=5)*[15,19,22,21,20]
     goal[2]=-env.sgn*v[2]-goal[0]+goal[1]+rng.normal()*12
    elif y<.7:goal=np.array([-50,18,41,-10,-5])+rng.normal(size=5)*[6,27,29,30,40]
    else:
     goal=rng.uniform(lo0,hi0)
     if rng.random()<.56:goal=np.where(goal>(lo0+hi0)/2,hi0,lo0)
    goal=np.clip(goal,lo0,hi0);goal[4]=max(goal[4],goal[3]*1.25-52)
    u=make(goal,m);u[9]=DEG*3
    n=int(rng.choice([2,3,4,4,5,6,8,12,16]))
    if rng.random()<.33 and fitness(v)<234:
     u[[1,11]]+=rng.uniform(-10,9,2)*DEG
     u[[12,13,14]]+=rng.uniform(-10,10,3)*DEG
     u=np.clip(u,m.jnt_range[1:,0]+.012,m.jnt_range[1:,1]-.012)
    inp.append((a[0],u,n));parents.append((a,u))
   for results,(a,u) in zip(pool.map(expand,inp,chunksize=3),parents):
    for st,v,j in results:
     key=tuple(np.round(np.r_[v[:10]/[6,6,5,2,3,8,3,10,2,3],st[0][9:14]/.48]).astype(int))
     f=fitness(v)
     if key in seen and seen[key]>f:continue
     seen[key]=f
     if v[1]<124:continue
     b=(st,v,a[2]+[np.r_[u,j*.02]],a[3]+j)
     if b[3]>t+124:continue
     nodes.append(b)
     if f>best:
      best=f;print(it,len(nodes),round(f,2),np.round(v,1),b[3],flush=True)
      save('catch_'+filename,dict(x=b[2],v=v,score=f,state=st))
     if f>270 and abs(v[8])<2.6:
      with open('catch_'+filename+'.peak','a')as h:h.write(json.dumps(dict(x=b[2],v=v,score=f),default=lambda x:x.tolist())+'\n')
      wins+=1
   if it%20==0:print('iteration',it,len(nodes),best)
   if len(nodes)>2600:nodes=base+sorted(nodes[len(base):],key=lambda a:-fitness(a[1])+rng.normal()*18)[:1280]
   if wins>18:break
if __name__=='__main__':refine(sys.argv[1])
