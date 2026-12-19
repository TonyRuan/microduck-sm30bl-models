from search import *
sys.path.insert(0,str(D.parent.parent))
from geom.floor import model as load
# kinodynamic explorer; nodes retain the full pose and velocity at edge boundaries
def root(source,dt,rate):
 global m,refd,lim,sub,initial,sgn
 m=load(dt=dt,head_guard=True);sub=round(.02/dt);lim=rate*DEG*.02
 refd=setup(m,'ff');run(m,refd,refd.ctrl,2)
 initial=[refd.qpos.copy(),refd.qvel.copy(),refd.ctrl.copy(),refd.qacc_warmstart.copy()]
 sgn=1 if source=='prone' else -1
def expand(t):
 start,u,n=t;d=refd
 d.qpos[:],d.qvel[:],d.ctrl[:],d.qacc_warmstart[:]=start
 out=[]
 for j in range(n):
  d.ctrl[:]+=np.clip(u-d.ctrl,-lim,lim);mj.mj_step(m,d,nstep=sub)
  if (j+1)%4 and j+1<n:continue
  up=d.xmat[1,6:9].copy();ax=sgn*np.arctan2(-up[0],up[2])/DEG
  if abs(up[1])>.48 or abs(ax)>173 or abs(d.qvel[3])>10:break
  q=d.qpos[7:]/DEG
  if max(q[3],-q[13])>40.:break
  if d.ncon and any(g>0 and h>0 for g,h in d.contact.geom):break
  state=[d.qpos.copy(),d.qvel.copy(),d.ctrl.copy(),d.qacc_warmstart.copy()]
  W=d.qvel[4]*sgn;V=10*d.qvel[2]
  mj.mj_subtreeVel(m,d)
  val=np.array([d.qpos[2]*1000,d.subtree_com[1,2]*1e3,ax,W,V,1000*d.xipos[10,2],10*d.subtree_linvel[1,2],1000*(d.subtree_com[1,0]-d.xipos[6,0]),10*d.subtree_linvel[1,0],10*d.cvel[10,5]])
  out.append((state,val,j+1))
 return out
def tree(source,dt,rate,loops,seed):
 root(source,dt,rate)
 rng=np.random.default_rng(seed);base=(initial,np.array([75,68,90,0,0,60,0,0,0,0]),[],0);nodes=[base]
 savefile=f'pilot_{source}_{rate}_{seed}.json';high=hi.copy();high[0]=59.
 def value(v):
  z,h,ax,w,u,H,vz,x,vx,wh=v
  if h>183 and H>341:
   return 326+.42*(h-180)+.12*(H-340)-.24*abs(z-204)-.48*abs(ax+sgn*12)-2*abs(vx)-.24*abs(x-4)-2*abs(w)-abs(vz)
  return h*.93+H*.19-.25*abs(z-204)-.14*abs(ax+sgn*12)+np.clip(4.3*vz+1.45*wh,-15,50)-.05*abs(x)
 seen={};best=-1e4
 with Pool(2,initializer=root,initargs=(source,dt,rate)) as pool:
  for it in range(loops):
   inp=[];parent=[]
   if len(nodes)>1:
    arr=np.array([a[1]for a in nodes])
    v0=np.array([value(x)for x in arr]);n0=np.array([x[3]for x in nodes])
   for j in range(72):
    r=rng.random()
    if len(nodes)<2 or r<.05:i=0
    elif r<.23:i=rng.integers(len(nodes))
    else:
     score=v0.copy()
     if r<.69:score+=arr@(rng.normal(size=10)*[.55,1,.65,5,5,.22,6,.12,3,3])*rng.uniform(.1,1.2)
     i=np.argmax(score-n0*.04+rng.gumbel(size=len(nodes))*rng.uniform(1,15))
    a=nodes[i]
    x=rng.uniform(lo,high)
    if rng.random()<.49:x=np.where(x>(lo+high)/2,high,lo)
    if rng.random()<.13:x=ref.copy()
    if rng.random()<.22:x=np.clip((a[0][2][2:7]-m.key_ctrl[0,2:7])/DEG+ref+rng.normal(size=5)*25,lo,high)
    if a[1][5]>220 or (a[1][5]>165 and a[1][1]>130):
     y=rng.random()
     if y<.56 and a[1][1]>175:x=ref.copy()
     elif y<.36:x=ref.copy()
     elif y<.44:
      x=ref+rng.normal(size=5)*np.array([15,20,12,15,12]);x[2]=-sgn*a[1][2]-x[0]+x[1]+rng.uniform(-10,10);x=np.clip(x,lo,high)
    x[4]=max(x[4],x[3]*1.25-53)
    n=int(rng.choice([8,12,16,20]))
    if a[1][5]>180 and rng.random()<.22:
     x[0]=rng.uniform(-50,-19);x[1]=rng.uniform(-32,16);x[2]=rng.uniform(-15,55)
    if a[1][1]>180:n=int(rng.choice([4,8,12,16]))
    g=make(x,m);g[9]=3*DEG
    inp.append((a[0],g,n));parent.append((a,x))
   for results,(a,x) in zip(pool.map(expand,inp,chunksize=2),parent):
    for state,v,j in results:
     q=state[0][9:14]/DEG
     cell=tuple(np.round(np.r_[v[:3]/[10,9,9],v[3:7]/[3,4,20,2.5],q/42]).astype(int))
     if v[0]>136 and abs(v[2])<44:cell=tuple(np.round(np.r_[v[:3]/[5,5,5],v[3:7]/[1.2,2,12,1.5],q/25]).astype(int))
     if cell in seen and seen[cell]<=a[3]+j:continue
     seen[cell]=a[3]+j
     b=(state,v,a[2]+[np.r_[x,j*.02]],a[3]+j)
     if b[3]<370:nodes.append(b)
     val=value(v)
     if val>best:
      best=val;print(it,len(nodes),round(best,2),v.round(2),b[3],flush=True)
      save(savefile,dict(x=b[2],state=b[0],v=v,score=val))
     if v[1]>182 and v[5]>347 and abs(v[7])<80 and abs(v[3])<3.2:
      with open(savefile+'.peak','a')as f:f.write(json.dumps(dict(x=b[2],v=v,score=val),default=lambda x:x.tolist())+'\n')
   if best>323:break
   if it%20==0:print("iteration",it,len(nodes),round(best,1),flush=True)
   if len(nodes)>2200:nodes=[base]+sorted(nodes[1:],key=lambda a:-value(a[1])+.07*a[3]+rng.normal()*17)[:1100]
   if it%8==0:save(savefile+'.top', [dict(x=a[2],v=a[1],score=value(a[1]))for a in sorted(nodes,key=lambda a:-value(a[1]))[:20]])
if __name__=='__main__':tree(sys.argv[1],.001,int(sys.argv[2]),int(sys.argv[3]),int(sys.argv[4]))
