from reflex import *
DAT=Path(__file__).resolve().parent
def initialize(sub=None,weight=300):
 global gM,gP
 gP=pilot(sub=sub or pre.with_name('near.xml'),weight=weight)
 gM=loadP(**gP)
def candidate(arg):
 case,genes,duration,scale=arg
 m=gM
 a,b,c,d,e,f,g,h,i=genes
 theta_deg=lambda q:q/DEG
 k=np.clip(a,24,32);n0=np.clip(b,.0,2);tau=np.clip(c,-.2,.6);gain=np.clip(d,.08,1.5)
 B1=np.clip(e,0.,1.);B2=np.clip(f,.0,1.);B3=np.clip(g,.0,1.2);K=np.clip(h,45,120);v0=np.clip(i,.5,3.)
 phase=[k,n0,tau,gain,B1,B2,B3,K,v0]
 m.opt.timestep=.001
 d=init(m,case);old=d.ctrl.copy();arms=m.key_ctrl[0];legs=hang(m,qlegs(k));pre=arms.copy()
 st=int(duration*50)
 ss=[];err=0;taum=0;limit=0;vmax=0;force=0;speed=0
 for j in range(st):
  a=angle(d)+12.7;v=d.qvel[4]
  u=arms.copy() if j/50<n0 else legs.copy()
  if j/50<v0 or abs(a)>4.0:
   s=np.clip((a+tau*v/DEG)*gain/28,-1,1)
   u[5]=arms[5]+s*(B1*22*DEG if s>0 else B2*39*DEG)
   u[6]=arms[6]-s*B3*(27*DEG if s>0 else 39*DEG)
  u[9]=1*DEG
  step=K*DEG*.02
  old+=np.clip(u-old,-step,step)
  low=np.ones(15)*1.e3;high=-low
  fv=0
  for _ in range(20):
   sp=d.qvel[6:];sl=sp/7.6445421237
   m.actuator_forcerange[:,0]=-.980665*np.clip((1+sl)*3,.0001,1.)
   m.actuator_forcerange[:,1]=.980665*np.clip((1-sl)*3,.0001,1.)
   d.ctrl[:]=old
   mj.mj_step(m,d)
   low=np.minimum(low,d.qpos[7:]);high=np.maximum(high,d.qpos[7:])
   fv=max(fv,d.qfrc_constraint[2]);vmax=max(vmax,abs(d.qvel[11]))
   taum+=abs(d.actuator_force[5])>.966
  force=max(fv,force)
  z=np.maximum(m.jnt_range[1:,0]-low,high-m.jnt_range[1:,1])/DEG
  limit=max(limit,max(z))
  if j>=st-10:err+=abs(a)+abs(v)*12
  if limit>.9 and j<st/2: break
 err=err/10
 if j<st-1:err+=200
 miss=abs(d.qpos[2]-.168)*1000
 reward=err+miss+limit*58+.016*force+np.clip(force-620,0,1000)*.04+.1*abs(vmax)+max(vmax-7,0)*65+taum*.012
 return np.round([reward,err,miss,limit,force,vmax,taum,*phase],5)
if __name__=='__main__':
 rng=np.random.default_rng(271)
 cases=['ff','fb','prone','back']
 L=np.array([24,0,-.15,.1,.01,.01,.05,60,.6]);U=np.array([31.5,1.7,.4,1.2,1,1,1.12,120,2.8])
 pop=rng.uniform(L,U,(118,9));pop[0]=[28,1.5,.2,.7,1,1,1,120,2.]
 best={s:1.e8 for s in cases}
 top={}
 with Pool(3,initializer=initialize)as pool:
  for i,z in enumerate(pool.imap(candidate,[(s,p,3.6,1)for p in pop for s in cases],chunksize=1)):
   case=cases[i%len(cases)]
   if z[0]<best[case]:
    best[case]=z[0];top[case]=z.tolist()
    print(i,case,z,flush=True)
    (DAT/'opts.json').write_text(json.dumps(top,indent=1))
   if i%80==0:print(i,flush=True)
