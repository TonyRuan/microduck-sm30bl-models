"""Physical candidate search: simultaneously vary stand geometry, cadence and closed-loop gait."""
from morph import *
from multiprocessing import Pool
import time
def init(path):
 global m,d,r,soles,lims,cap,ref0
 m=mj.MjModel.from_xml_path(str(path));d=mj.MjData(m);r=TrimPolicy(m,V/'tuned.json')
 soles=np.array([[i for i in range(m.ngeom)if m.geom(i).name.startswith(s+'_sole_')]for s in ('left','right')])
 lims=DEG*np.array([read(V/'bounds.json')[m.actuator(i).name]for i in range(15)])
 cap=m.actuator_forcerange.copy();ref0=m.key_qpos[0].copy()
def case(z):
 stand,pars,seconds,lag,ratio,seed=z
 m.actuator_forcerange[:]=cap*ratio
 cm,hold=pose(m,d,stand)
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.ctrl_ref[:]=m.key_ctrl[0];r.preload[:]=r.ctrl_ref-m.key_qpos[0,7:];r.pitch_trim=-stand[0];r.p[:]=pars;r.reset(d)
 n=round(seconds*50);hist=np.empty((n,15));a=np.empty((n,15));q=a.copy()
 rng=np.random.default_rng(seed);delays=rng.integers(0,lag+1,n) if lag>0 else np.zeros(n,dtype=int)
 for i in range(n):
  u=r.act(d);wait=delays[i]
  if wait:mj.mj_step(m,d,nstep=wait)
  d.ctrl[:]=u;mj.mj_step(m,d);a[i]=m.actuator_gainprm[:,0]*(d.ctrl-d.actuator_length)+m.actuator_biasprm[:,2]*d.actuator_velocity
  mj.mj_step(m,d,nstep=19-wait);q[i]=d.qpos[7:]
  x,y,h=d.subtree_com[1]-cm
  R=d.xmat[1].reshape(3,3);yaw=np.arctan2(R[1,0],R[0,0])
  hist[i,:9]=x,y,h,yaw,R[2,1],R[2,0],*d.qvel[3:6]
  hist[i,9:11]=np.min(d.geom_xpos[soles,2],axis=1)-.00025
  hist[i,11:]=d.site_xpos[1:,:2].ravel()
  if abs(yaw)>.54 or h<-.019 or abs(R[2,1])>.38 or abs(y)>.16:break
 t=i+1;b=min(79,t//2);h=hist[b:t];q=q[:t];A=np.abs(a[b:t])
 x,y,z,yaw,roll,pitch,wx,wy,wz,l1,l2,fx,fy,gx,gy=h.T
 err=max(0.,(q-lims[:,1]).max(),(lims[:,0]-q).max())/DEG
 flight=h[:,9:11]
 slip=np.linalg.norm(np.diff(h[:,11:].reshape(-1,2,2),axis=0),axis=-1)
 sel=(flight[:-1]<.0001)&(flight[1:]<.0001)
 lift=np.min(np.quantile(flight,.92,axis=0))*1000
 j=max(0,len(h)-51)
 return dict(t=t/50,x=x[-1],y=y[-1],speed=(x[-1]-x[0])/max(.02,.02*(len(x)-1)),speed_end=(x[-1]-x[j])/max(.02,.02*(len(x)-1-j)),yaw=max(abs(yaw))/DEG,mean=np.mean(yaw[j:])/DEG,err=err,slip=slip[sel].mean()*5e4 if sel.any()else 100,lift=lift,rms=(np.mean(A**2,0)**.5).max(),p99=np.quantile(A,.99,axis=0).max(),peak=A.max(),ak=A[:,[4,14]].max(),sat=(A.max(axis=1)>.980665*ratio-1.e-6).mean()*100,preload=max(abs(hold)),cg=cm[0]*1000)
def loss(z,n):
 if z['t']<n-.01:return 25+(n-z['t'])*4+z['err']
 lim=lambda x:max(x,0)
 return (1.25*z['p99']+2.5*z['peak']+2*z['rms']+.75*z['ak']+.035*z['sat']+.04*z['slip']+z['err']*2+.025*z['yaw']+.02*abs(z['mean'])+.44*lim(3.1-z['lift'])+31*lim(.084-z['speed'])+12*lim(.078-z['speed_end'])+5.5*abs(z['y'])+1.1*lim(z['preload']-.4)+.055*lim(abs(z['cg']+18)-11))
T=read(V/'tuned.json');p0=np.array(T['parameters'])
def decode(w):
 i=np.array([0,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29])
 scale=np.array([.011,.55,.26,.04,.004,.3,.58,.45,.45,.77,.7,.36,.45,1.2,.42,.45,.25,.18,.009,.4,.012,.38,.5,.17,4.,.075,.075,.056,.056])
 v=ref+np.clip(w[:5],-2.5,2.5)*[2,2.4,3,2,2]
 v[1]=np.clip(v[1],-v[0]+v[2]-8.5,-v[0]+v[2]+.6)
 p=p0.copy();p[i]+=np.clip(w[5:],-2.6,2.6)*scale
 p[0]=round(p[0]*50)/50
 return v,p
if __name__=='__main__':
 src=sys.argv[1];name=sys.argv[2]
 import cma
 seed=int(sys.argv[3]);popsize=int(sys.argv[4])
 es=cma.CMAEvolutionStrategy(np.zeros(34),.48,dict(popsize=popsize,seed=seed,verbose=-9))
 track=[];rng=np.random.default_rng(seed)
 with Pool(4,initializer=init,initargs=(src,)) as pool:
  for it in range(int(sys.argv[5])):
   n=4.2 if it<22 else 5.3
   cond=[(n,0,1,820),(n,4,.90,561+it)] if it%3==2 or it>=22 else [(n,2*(it%2),1. if it%2==0 else .93,633+it)]
   pop=es.ask();args=[(*decode(w),*c)for w in pop+[es.mean.copy()]for c in cond]
   res=pool.map(case,args,chunksize=1)
   out=[]
   for k,w in enumerate(pop+[es.mean.copy()]):
    z=res[k*len(cond):(k+1)*len(cond)];costs=[loss(e,n) for e in z];score=np.mean(costs)+.34*max(costs)
    v,p=decode(w)
    out.append(dict(iteration=it,score=score,stand=v,parameters=p,results=z,x=w))
   es.tell(pop,[x['score']for x in out[:-1]])
   ix=np.argsort([x['score']for x in out]);track.extend([out[ix[0]],out[ix[1]],out[-1]])
   save(D/(name+'.json'),track);top=out[ix[0]];z=top['results'][0];print(it,round(top['score'],2),np.round(top['stand'],1),*[round(z[k],3)for k in ('t','speed','lift','peak','p99','rms','yaw','sat')],flush=True)
