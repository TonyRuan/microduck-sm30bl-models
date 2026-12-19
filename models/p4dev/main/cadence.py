from train import *
import train as tr
def fast(job):
 stand,pars,n,lag,ratio,seed=job
 m,d,r=tr.m,tr.d,tr.r
 cm,hold=pose(m,d,stand)
 m.actuator_forcerange[:]=tr.cap*ratio
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.ctrl_ref[:]=m.key_ctrl[0];r.preload[:]=r.ctrl_ref-m.key_qpos[0,7:];r.pitch_trim=-stand[0];r.p[:]=pars;r.reset(d)
 N=round(n*50);a=np.empty((N,5,15));q=np.empty((N,15));hist=np.empty((N,10));foot=np.empty((N,2,2))
 delays=np.random.default_rng(seed).integers(0,lag+1,N) if lag else np.zeros(N,dtype=int)
 for i in range(N):
  u=r.act(d);delay=delays[i]
  if delay:mj.mj_step(m,d,nstep=delay)
  d.ctrl[:]=u
  for j,k in enumerate((1,3,4,5,7-delay)):
   mj.mj_step(m,d,nstep=k);a[i,j]=d.actuator_force
  q[i]=d.qpos[7:];x,y,h=d.subtree_com[1]-cm;R=d.xmat[1].reshape(3,3);yaw=np.arctan2(R[1,0],R[0,0])
  hist[i,:8]=x,y,h,yaw,R[2,1],R[2,0],d.qvel[3],d.qvel[4]
  hist[i,8:10]=np.min(d.geom_xpos[tr.soles,2],axis=1)-.00025;foot[i]=d.site_xpos[1:,:2]
  if abs(yaw)>.52 or h<-.017 or abs(R[2,1])>.29 or abs(y)>.12:break
 t=i+1;b=min(65,t//2);A=abs(a[:t]).reshape((-1,15));q=q[:t];x,y,h,yaw,rol,pit,wx,wy,l1,l2=hist[b:t].T
 flight=hist[b:t,8:];slip=np.linalg.norm(np.diff(foot[b:t],axis=0),axis=-1)
 sel=(flight[:-1]<.0001)&(flight[1:]<.0001)
 mx=lambda v:float(np.max(np.abs(v)))
 Nsec=max(.02,.02*(len(x)-1))
 return dict(t=t/50,x=x[-1],y=y[-1],speed=(x[-1]-x[0])/Nsec,yaw=mx(yaw)/DEG,rms=(np.mean(A*A,0)**.5).max(),p99=np.quantile(A,.99,axis=0).max(),peak=A.max(),sat=np.mean(A.max(axis=1)>=.980665*ratio-1e-6)*100,lift=np.min(np.quantile(flight,.93,axis=0))*1e3,err=max(0.,(q-tr.lims[:,1]).max(),(tr.lims[:,0]-q).max())/DEG,slip=slip[sel].mean()*5e4 if sel.any()else 100,pitch=np.std(pit)/DEG,mean=np.mean(yaw)/DEG)
def score(y,n):
 if y['t']<n-.01:return 30+(n-y['t'])*5+2*y['err']
 L=lambda a: max(a,0.)
 return 6*y['p99']+2*y['peak']+.35*y['sat']+1.5*y['rms']+6*y['err']+.05*y['slip']+.015*y['yaw']+.03*abs(y['mean'])+.08*y['pitch']+7*abs(y['y'])+.52*L(3.55-y['lift'])+43*L(.079-y['speed'])
def run(path,name,offset,seed,base,loops,popsize):
 import cma
 dur=3.7
 es=cma.CMAEvolutionStrategy(np.zeros(34),.6,dict(popsize=popsize,seed=seed,verbose=-9))
 # explore nominal stance, pelvis inclination, knee extension and neck posture separately
 def target(w):
  vec=base+np.clip(w,-3.2,3.2)
  s,p=decode(vec)
  s=ref+np.clip(vec[:5],-3.4,3.4)*[1.6,2.3,2.9,1.9,1.8]
  s[1]=np.clip(s[1],-s[0]+s[2]-8.,-s[0]+s[2]+1.7)
  p[0]=round((.34+.01*w[5])*50)/50
  p[0]=np.clip(p[0],.32,.38)
  return s,p
 log=[]
 with Pool(4,initializer=tr.init,initargs=(path,))as pool:
  for it in range(loops):
   dur=3.5 if it<20 else 4.4
   cond=[(dur,0,1.,0)] if it%2==0 else [(dur,3,.93,332+it)]
   if it>20 and it%3==0:cond=[(dur,0,1.,0),(dur,5,.88,233+it)]
   pop=es.ask();obs=pool.map(fast,[(*target(w),*c)for w in pop+[es.mean.copy()]for c in cond],chunksize=1)
   out=[]
   for i,w in enumerate(pop+[es.mean.copy()]):
    y=obs[i*len(cond):(i+1)*len(cond)];cost=np.mean([score(a,dur) for a in y])
    s,p=target(w);out.append(dict(iteration=it,score=cost,stand=s,parameters=p,results=y,x=w+base))
   es.tell(pop,[z['score']for z in out[:-1]])
   best=min(out,key=lambda a:a['score']);log.extend([best,out[-1]])
   save(D/(name+'.json'),log);z=best['results'][0]
   print(it,round(best['score'],3),np.round(best['stand'],1),*[round(z[k],3)for k in ('t','speed','lift','peak','p99','rms','yaw','sat')],flush=True)
if __name__=='__main__':
 base=np.zeros(34)
 if sys.argv[3]=='alt':base=np.array(read(D/'mt.rank.json')[0]['x'])*.66
 run(sys.argv[1],sys.argv[2],0,int(sys.argv[4]),base,int(sys.argv[5]),16)
