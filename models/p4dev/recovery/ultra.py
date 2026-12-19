from getupbench import *
from multiprocessing import Pool
def init_model():
 global m,states
 m=mj.MjModel.from_xml_path(str(THIS.parent/'MicroDuck_SM30BL_P4'/'simulation'/'trainer.xml'));states={}
 for case in ('back','prone'):
  d=init(m,case)
  states[case]=d.qpos.copy(),d.ctrl.copy()
def burn(t):
 case,x,dt=t
 m.opt.timestep=dt
 d=mj.MjData(m);q,old=states[case];d.qpos[:]=q;d.ctrl[:]=old;old=old.copy()
 n=round(.02/dt)
 pose=np.zeros((40*n,15));speed=np.zeros((40*n,2));a=[]
 for i in range(40):
  p=np.asarray(x)[:5] if i<10 else np.asarray(x)[5:]
  target=make(p,m);target[9]=DEG
  rate=120 if len(sys.argv)<3 else int(sys.argv[2])
  old+=np.clip(target-old,-rate*.02*DEG,rate*.02*DEG)
  d.ctrl[:]=old
  for j in range(n):
   v=d.qvel[6:];sl=v/(73*2*np.pi/60)
   m.actuator_forcerange[:,0]=-.980665*np.clip((1+sl)*3,.0001,1.)
   m.actuator_forcerange[:,1]=.980665*np.clip((1-sl)*3,.0001,1.)
   mj.mj_step(m,d)
   pose[i*n+j]=d.qpos[7:];speed[i*n+j]=v[5:7]
  a.append(angle(d))
 nL=pose[:,5].min()/DEG;nH=pose[:,5].max()/DEG
 loss=max(nH-15,-53-nL)
 f=loss+max(max(abs(np.r_[speed].ravel()))-7,0)*3
 return dict(loss=f,maxneck=nH,minneck=nL,rate=float(np.max(np.abs(speed))),q=x,angle=a,theta180=pose[9*n-1,5]/DEG,theta360=pose[18*n-1,5]/DEG)
if __name__=='__main__':
 case=sys.argv[1];rng=np.random.default_rng(7761)
 lo=np.array([-46,-77,-38,-49,-44]);hi=np.array([50,28,60,13,45])
 x=rng.uniform(np.tile(lo,2),np.tile(hi,2),size=(400,10))
 with Pool(3,initializer=init_model)as pool:
  out=list(pool.imap(burn,[(case,q,.002)for q in x],chunksize=3))
 top=sorted(out,key=lambda y:y['loss'])[:10]
 save(THIS/('ultra_'+case+'.json'),top)
 for a in top[:5]:print(a['loss'],a['maxneck'],a['minneck'],a['theta180'],a['theta360'],np.round(a['q'],1))
