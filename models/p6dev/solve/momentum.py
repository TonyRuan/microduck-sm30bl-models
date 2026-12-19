from sim import *
# Select for upward momentum of the neck in the inertial frame, not only the final trunk angle.
def launch(k):
 seed,lead=k;rg=np.random.default_rng(20000+seed)
 c='prone' if seed%2==0 else 'ff'
 u0=ref(c)[:lead];d=start(c);step(d,u0)
 beam=[(0.,d,u0,0.)];best=1e6;M=15;L=5
 for gen in range(15):
  pop=[]
  for _,ini,U,pen in beam:
   for j in range(12 if gen else 65):
    w=copy.copy(ini)
    i=gen*L+lead
    raw=refdata[i:i+L].copy()if False else ref0[c][i:i+L].copy()
    a=state(ini)
    if j in [1,2,3,4]:raw[:,2:7]=np.asarray(ini.ctrl[2:7])
    delta=rg.normal(0,[12,14,23,19,23])
    if j==0:delta[:]=0
    if gen<5 and j>5:delta[3]+=17;delta[4]-=12
    if gen>=7 and a[0]<19 and j%2:raw[:,2:7]=st[2:7];delta*=.32
    raw[:,2:7]=np.clip(raw[:,2:7]/RAD+delta,[-51,-77,-46,-51,-51],[53,46,72,14,51])*RAD
    raw[:,12:]=-raw[:,2:5]
    y=slew(raw,w.ctrl);z,t=step(w,y,True)
    a=state(w);p,rate,h,hip,knee,ankle,neck,head=a
    if p>79 or p< -39 or h<100 or z[0]>.065 or z[8]>.56:continue
    if z[0]>.009:continue
    extra=max(z[0]-.003,0)*135+max(z[4]-154,0)*.04+z[8]*5+z[10]*.1+.004*z[5]+.0008*(np.maximum(0,-t[:,12]/RAD-52)**2).sum()
    cost=pen+extra
    if cost>22:continue
    vel=rate-w.qvel[11]
    # Horizontal distance from the foot toe to the COM, positive if support ahead.
    toe=max(w.site_xpos[:,0])+.037-w.subtree_com[1,0]
    err=.31*max(p,-9.)+1.45*np.clip(rate,-4.,3.)-.095*min(h,193)
    if p>22:
     err+=max(0,-toe)*46+.26*max(-neck-40,0)+.110*max(-hip-43,0)
     err+=np.clip(vel,-3,4)*(.8 if seed%4<2 else 1.45)+.10*max(p-neck-67,0)
    else:
     err+=np.clip(vel,-1,3)*.65+.30*max(-neck-37,0)+.16*max(5-p,0)
     err+=.3*np.abs(p+10)+.7*abs(rate)+.04*abs(h-199)
    score=cost+err
    pop.append((score,w,np.vstack([U,y]),cost,a))
  if not pop:break
  pop.sort(key=lambda x:x[0]);beam=[];seen=[]
  for s,w,U,cost,a in pop:
   v=a/[3,.7,9,7,8,9,6,7]
   if seen and np.sum((np.array(seen)-v)**2,axis=1).min()<1.:continue
   seen.append(v);beam.append((s,w,U,cost))
   if len(beam)>=M:break
  s,w,U,cost=beam[0];print(seed,gen,len(pop),round(s,2),np.round(state(w),1),flush=True)
  if state(w)[0]<32:
   for s,w,U,cost in beam[:6]:
    z1=state(w)
    if z1[0]>34:continue
    for v in [6.8,4.2]:
     h=copy.copy(w);y=slew(np.tile(st,(35,1)),w.ctrl,v);z=step(h,y)
     e,hg,lin,omega=metrics(m,h)
     val=min(e+2*abs(hg-.203)+lin*.4+omega*.1,3)*65+cost+z[0]*118+z[8]*3+z[10]*.1
     if val<best:
      best=val
      np.save(here/('mom%d'%seed),np.vstack((U,y)))
      save(here/('mom%d.json'%seed),dict(seed=seed,case=c,gen=gen,val=val,cost=cost,final=[e,hg,lin,omega],stats=z))
 return best
ref0={c:ref(c)for c in ('ff','prone')}
if __name__=='__main__':
 with Pool(6)as pool:print(pool.map(launch,[(i,t)for i,t in enumerate([36,41,45,47,51,53])]))
