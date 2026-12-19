from sim import *
def one(pair):
 c,seed,lead,sigma=pair;rg=np.random.default_rng(seed)
 base=ref(c);d=start(c)
 step(d,base[:lead]);U=base[:lead]
 a0=copy.copy(d);rstates=[]
 for u in base[lead:]:
  step(d,u[None,:]);rstates.append(state(d))
 beam=[(0,a0,U,0)];L=4;top=1e8
 for i in range(lead,98,L):
  cands=[]
  std=np.array([8,11,13,14,21])
  for b,(s,data,U,cost0) in enumerate(beam):
   prev=data.ctrl.copy()
   for j in range(13):
    delta=rg.normal(0,1,5)*std*rg.uniform(.15,1.45)*sigma
    if j==0:delta[:]=0
    elif j==1:delta=.75*(prev-base[i-1])[2:7]/RAD
    elif j==2:delta=np.array([2,-2,-2,14,-25])*sigma
    elif j==3:delta=np.array([8,-2,3,15,0])*sigma
    y=base[i:i+L].copy()
    y[:,2:7]=np.clip(y[:,2:7]+delta*RAD,np.array([-51,-78,-52,-52,-52])*RAD,np.array([60,48,73,15,53])*RAD)
    y[:,12:]=-y[:,2:5]
    y=slew(y,prev)
    w=copy.copy(data);z,t=step(w,y,True)
    a=state(w);target=rstates[i+L-1-lead].copy()
    err=a-target
    bound=.005
    over=max(0,z[0]-bound)
    penalty=over*220+z[8]*5+z[10]*.06+np.maximum(0.,t[:,12]/-RAD-52.5).sum()*.006+np.maximum(0.,abs(t[:,9])/RAD-52.5).sum()*.006+max(0,z[4]-153)*.06+max(0,z[3]-7.645)*40
    cost=cost0+penalty
    if cost>160:continue
    bias=rg.uniform(0,.3)
    gain=[.12,1.1,.07,.026,.019,.02,.023,.008]
    r=np.linalg.norm(err*gain)
    if i<74:
     r+=.035*max(0,-a[6]-38)+.06*max(0,-a[3]-49)+.015*max(a[7]-33,0)
    if i>=70:r+=.06*max(a[0]-12,0)+np.linalg.norm(w.qvel[:3])*.55
    if i>=78:r+=abs(a[0]+10)*.15+np.linalg.norm(w.qvel[3:6])*.45+np.linalg.norm(w.qvel[:3])
    if abs(a[0]-target[0])>36:continue
    score=r+cost+bias
    cands.append((score,w,np.vstack((U,y)),cost,a))
  if not cands:break
  cands.sort(key=lambda a:a[0]);beam=[];seen=[]
  for s,w,U,cost,a in cands:
   v=a/[4,.7,8,4,4,4,6,6]
   if len(seen) and np.sum((np.array(seen)-v)**2,1).min()<1.3:continue
   beam.append((s,w,U,cost));seen.append(v)
   if len(beam)>=12:break
  s,w,U,cost=beam[0]
  print(seed,i,len(beam),round(s,2),round(cost,2),np.round(state(w),1),flush=True)
  if i>=70:
   for s,w,U,cost in beam[:5]:
    y=slew(np.tile(st,(30,1)),w.ctrl);h=copy.copy(w);z=step(h,y)
    e,height,v,om=metrics(m,h)
    val=cost+min(4.,(e+v+.1*om+2*abs(height-.203)))*55+z[0]*100+z[8]*7+z[10]*.04
    if val<top:
     top=val;np.save(here/('u%d'%seed),np.vstack((U,y)))
     save(here/('u%d.json'%seed),dict(case=c,seed=seed,i=i,score=val,cost=cost,final=[e,height,v,om],stats=z))
 return top
if __name__=='__main__':
 with Pool(6)as p:print(p.map(one,[('prone',100,49,1),('prone',101,52,.6),('prone',102,41,1),('ff',103,47,.75),('ff',104,50,1.3),('ff',105,43,1.3)]))
