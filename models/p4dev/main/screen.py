from train import *
from train import init as start
import train as tr
def motion(job,record=False):
 stand,pars,duration,lag,ratio,seed=job
 m,d,r=tr.m,tr.d,tr.r;cap=m.actuator_forcerange[:]=tr.cap*ratio
 cm,hold=pose(m,d,stand)
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.ctrl_ref[:]=m.key_ctrl[0];r.preload[:]=r.ctrl_ref-m.key_qpos[0,7:];r.pitch_trim=-stand[0];r.p[:]=pars;r.reset(d)
 n=round(duration*50);a=np.empty((n,20,15));q=a.copy();ctrl=np.empty((n,15));xy=np.zeros((n,6));zmin=np.zeros((n,2));feet=np.zeros((n,2,3))
 rng=np.random.default_rng(seed);delays=rng.integers(0,lag+1,n) if lag>0 else np.zeros(n,dtype=int)
 kp=m.actuator_gainprm[:,0];kv=m.actuator_biasprm[:,2]
 for i in range(n):
  u=ctrl[i]=r.act(d);wait=delays[i]
  for j in range(20):
   if j==wait:d.ctrl[:]=u
   mj.mj_step(m,d)
   q[i,j]=d.qpos[7:];a[i,j]=d.actuator_force
  x,y,h=d.subtree_com[1]-cm;R=d.xmat[1].reshape(3,3);yaw=np.arctan2(R[1,0],R[0,0]);xy[i]=x,y,h,yaw,R[2,1],R[2,0]
  zmin[i]=np.min(d.geom_xpos[tr.soles,2],axis=1)-.00025;feet[i]=d.site_xpos[1:]
  if abs(yaw)>.54 or h<-.019 or abs(R[2,1])>.38 or abs(y)>.16:break
 N=i+1;aa=a[:N].reshape(-1,15);q=q[:N].reshape(-1,15)
 err=max(0.,(q-tr.lims[:,1]).max(),(tr.lims[:,0]-q).max())/DEG
 b=min(75,N//2);flight=zmin[b:N]
 slip=np.linalg.norm(np.diff(feet[b:N,:,:2],axis=0),axis=-1);sel=(flight[:-1]<.0001)&(flight[1:]<.0001)
 lift=np.min(np.quantile(flight,.92,axis=0))*1000
 sat=(np.abs(aa)>=.980665*ratio-1e-6).any(axis=1)
 return dict(t=N/50,dx=x,dy=y,yaw=abs(yaw)/DEG,err=err,slip=slip[sel].mean()*5e4 if sel.any()else 100,lift=lift,rms=(np.mean(aa**2,0)**.5).max(),p99=np.quantile(abs(aa),.99,axis=0).max(),sat=sat.mean()*100,peak=np.max(abs(aa)),preload=max(abs(hold)),cg=cm[0]*1000)
def rank(v,n):
 if v['t']<n-.01:return 100+(n-v['t'])*2
 return 12*max(0.,v['err'])+2*v['sat']+4*v['rms']+4*v['p99']+1.1*max(0,3.2-v['lift'])+6*abs(v['dy'])+v['yaw']*.03+.08*v['slip']+34*max(0,.080-v['dx']/(n-.75))
def check(pool,opts,tests,n):
 results=pool.map(motion,[(z['stand'],z['parameters'],n,*test)for z in opts for test in tests],chunksize=1)
 out=[]
 for i,z in enumerate(opts):
  y=results[i*len(tests):(i+1)*len(tests)];scores=[rank(a,n)for a in y]
  out.append(dict(z,weight=np.mean(scores)+.3*np.max(scores),metrics=y))
 return sorted(out,key=lambda x:x['weight'])
def show(row):
 print(row['index'],round(row['weight'],2),np.round(row['stand'],1),[(round(z['t'],1),round(z['dx'],2),round(z['dy'],2),round(z['p99'],3),round(z['sat'],3),round(z['lift'],1),round(z['err'],3))for z in row['metrics']],flush=True)
if __name__=='__main__':
 src=sys.argv[1];name=sys.argv[2];opts=read(D/(name+'.json'))
 with Pool(4,initializer=start,initargs=(src,))as pool:
  inp=[dict(index=-1,stand=ref,parameters=p0)]+[dict(index=i,stand=z['stand'],parameters=z['parameters'])for i,z in enumerate(opts) if i%3!=1]
  a=check(pool,inp,[(0,1,108),(4,.92,934)],6.5)
  save(name+'.candidate.json',a)
  for x in a[:4]+[next(v for v in a if v['index']==-1)]:show(x)
  b=check(pool,a[:7],[(0,1,8765),(5,.9,117),(2,.85,112)],14.)
  save(name+'.rank.json',b)
  for x in b[:3]:show(x)
