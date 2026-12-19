from pathlib import Path
import itertools,sys,time,os,csv,copy
BASE=Path(__file__).resolve().parent
P=BASE.parents[1]/'release15'/'MicroDuck_SM30BL_P1'
S=P/'simulation'
sys.path.insert(0,str(S))
from verify import Test,read,mj,mp,np,json
from feedback import TrimPolicy
from foot import swing_events
def setup():
 global e,m0,r,d,sole,keys
 e=Test('balance','tuned',1,0)
 m0=e.model;r=e.r;d=e.data
 sole=[np.array([m0.geom(s+'_sole_%02d'%j).id for j in range(48)])for s in ['left','right']]
 keys=read(S/'tuned.json')['parameters']
def modify(p,m=None):
 if m is None:m=copy.copy(m0)
 u=p.get
 r.p[:]=keys
 for i,v in p.get('ctrl',{}).items():r.p[int(i)]=v
 h=u('drop',0)*.001
 for s,sig in enumerate([1,-1]):
  b=6+s*10;K=3+s*10;A=4+s*10;ids=sole[s]
  # Whole-leg and lower-shank lateral translations, then foot contact and ankle changes
  m.body_pos[b-2,1]-=sig*u('inset',0)*.001
  m.body_pos[b,1]-=sig*u('shin_in',0)*.001
  m.body_pos[b-4,1]-=sig*u('narrow',0)*.001
  m.body_pos[b-1,[0,2]]*=1-u('short',0)
  m.body_pos[b,[0,2]]*=1-u('short',0)
  m.body_ipos[b-1,[0,2]]*=1-u('short',0)
  m.body_ipos[b-2,[0,2]]*=1-u('short',0)
  for bi in [b-1,b-2]:
   # reduced segment length only in sensitivity studies; keep segment mass constant
   m.body_inertia[bi]*=(1-u('short',0))**2
  if u('ankle_shift',0):m.body_pos[b,0]+=u('ankle_shift',0)*.001
  m.site_pos[1+s,2]+=h
  m.geom_pos[ids,2]+=h
  m.geom(('left','right')[s]+'_foot_shell').pos[2]+=h
  x=m.geom_pos[ids,0].copy()
  if u('low'):
   pivot=-u('edge')*.001
   for ix in ids[-2:]:m.geom_pos[ix,0]=pivot
   x=m.geom_pos[ids,0].copy()
   m.geom_pos[ids,2]=-.03125+u('raised')*.001*np.maximum(0,(pivot-x)/(.02853+pivot))
   shift=np.array([u('advance'),-sig*u('shift')])*.001
   m.geom_pos[ids,:2]+=shift
   m.site_pos[s+1,:2]+=shift
   m.body_ipos[b,:2]+=shift*.47
  if u('ramp',0):
   a=u('start',-15)
   m.geom_pos[ids,2]+=u('ramp')*.001*np.maximum(0,(a-x*1000)/(28.53+a))**u('curve',1)
  if u('heel',0) or u('toe',0):
   a=x.min();z=x.max()
   m.geom_pos[ids,0]+=((z-x)*u('heel',0)-(x-a)*u('toe',0))/(z-a)*.001
  m.geom_pos[ids,1]-=sig*u('padin',0)*.001
  if u('times',0):m.geom_solref[ids,0]=u('times')*.001
  if u('imp',0):m.geom_solimp[ids,:2]=[u('imp'),min(.995,(u('imp')+1)/2)]
  if u('relax',0):m.geom_solimp[ids,:3]=[.8,.94,u('relax')*.001]
  m.body_ipos[b,2]+=h*.73
  m.body_inertia[b]*=(1-u('save',0)/63.26)
  m.body_mass[b]-=u('save',0)*.001
  # Stage one spring screening; no spring weight booked until selection
  if u('ak',0):
   m.jnt_stiffness[A+1]=u('ak');m.qpos_spring[A+7]=sig*np.radians(u('az',4))
  if u('kk',0):
   m.jnt_stiffness[K+1]=u('kk');m.qpos_spring[K+7]=sig*np.radians(u('kz',-44))
  if u('hp',0):
   m.jnt_stiffness[K]=u('hp');m.qpos_spring[K+6]=sig*np.radians(u('hz',-30))
 # dimensions, optional posture
 q=m.key_qpos[0]
 q[9]+=np.radians(u('hip',0));q[11]+=np.radians(u('ank',0));q[10]+=np.radians(u('hip',0)+u('ank',0))
 q[19:22]=-q[9:12]
 if u('ballast',0):m.body_ipos[1,0]+=u('ballast')*.001*.25/m.body_mass[1]
 m.actuator_forcerange[:]*=u('ratio',1)
 origin=m0.key_ctrl[0].copy()
 mj.mj_setConst(m,d);mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 q[2]-=d.site('left_sole').xpos[2]
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 cm=d.subtree_com[1];ext=np.zeros(m.nv)
 y=d.site_xpos[1:,1]+np.array([-1,1])*u('off',9.7)*.001
 w=(cm[1]-y[1])/(y[0]-y[1])
 for s,v,yi in zip(('left','right'),[w,1-w],y):
  mj.mj_applyFT(m,d,-m.opt.gravity*m.body_mass.sum()*v,np.zeros(3),np.array([cm[0],yi,0.]),m.body(s+'_ankle_link').id,ext)
 hold=(d.qfrc_bias-d.qfrc_spring-ext)[6:]
 m.key_ctrl[0]=q[7:]+hold.round(5)/m.actuator_gainprm[:,0]
 r.ctrl_ref=m.key_ctrl[0].copy();r.preload=r.ctrl_ref-q[7:];r.model=m
 mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
 r.reset(d)
 return m
def quick(p):
 m=modify(p); z=d.subtree_com[1].copy();n=int(p.get('secs',4)*50);lag=p.get('lag',0)
 Q,V,act,delta=np.empty((4,n*20,15))
 clear,F=np.zeros((2,n,2));solepos=np.empty((n,2,3));yaw=0
 # upper and lower limit checks at 1 ms
 lo,hi=e.envelope.T
 for i in range(n):
  target=r.act(d)
  for j in range(20):
   if j==lag:d.ctrl[:]=target
   k=i*20+j;mj.mj_step(m,d)
   V[k]=d.actuator_velocity;act[k]=d.actuator_force;Q[k]=d.qpos[7:];delta[k]=d.ctrl-d.actuator_length
  for a,ids in enumerate(sole):clear[i,a]=np.min(d.geom_xpos[ids,2])-.00025
  solepos[i]=d.site_xpos[1:]
  yaw=max(yaw,abs(np.arctan2(d.xmat[1,3],d.xmat[1,0])))
  if abs(d.xmat[1,7])>.5 or yaw>.75 or d.subtree_com[1,2]<.72*z[2]:break
 t=slice(min((i+1)*10,1600),(i+1)*20)
 v=V[t];tau=act[t];raw=delta[t]*12-v*.22
 sat=abs(tau)>.980664*p.get('ratio',1)
 bk=sat&(v*tau<0);mot=sat&~bk
 rms=np.mean(tau*tau,0)**.5
 e2=np.max(np.maximum(lo-Q[:k+1],Q[:k+1]-hi))
 x,y,_=(d.subtree_com[1]-z)
 flight=clear[min(i//2,80):i+1]
 lift=np.min(np.quantile(flight,.92,axis=0))*1e3
 a=(4,14);knee=(3,13);knee99=np.max(np.quantile(abs(raw[:,knee]),.99,axis=0))
 slide=np.linalg.norm(np.diff(solepos[min(i//2,80):i+1,:,:2],axis=0),axis=2)
 filt=(flight[:-1]<.00015)&(flight[1:]<.00015)
 slip=np.mean(slide[filt])*50000 if filt.any() else 100.
 fwd=np.sum(np.diff((flight>.0015).astype(float),axis=0)>0,axis=0)
 return dict(dx=x,dy=y,sec=(i+1)*.02,err=np.degrees(e2),rms=max(rms),sat=np.mean(sat.any(1))*100,bk=np.mean(bk.any(1))*100,mot=np.mean(mot.any(1))*100,p99=np.max(np.quantile(abs(raw),.99,axis=0)),peak=abs(raw).max(),ak99=np.max(np.quantile(abs(raw[:,a]),.99,axis=0)),kn99=knee99,ar=max(rms[list(a)]),kr=max(rms[list(knee)]),hr=max(rms[[2,12]]),roll=max(rms[[1,11]]),arm=rms[5],av=np.max(abs(v[:,a])),lift=lift,swings=int(min(fwd)),slip=slip,watts=np.mean(np.sum(np.maximum(0,tau*v),1)),yaw=np.degrees(yaw),sum2=rms@rms,param=json.dumps(p))
def batch(params,name,nc=6):
 with mp.Pool(nc,initializer=setup)as pool:
  with (BASE/(name+'.csv')).open('w')as f:
   for i,x in enumerate(pool.imap(quick,params)):
    if i==0:w=csv.DictWriter(f,list(x));w.writeheader()
    w.writerow(x)
    if not i%10:f.flush()
def group(u):
 opts=[dict(drop=d,save=17 if d else 0,heel=h,toe=t) for d,h,t in itertools.product([0,8],[0,4,8,12,16],[0,12,20])]
 opts+=[dict(drop=d,save=17 if d else 0,**{k:x})for k,l in dict(inset=[-4,4,8,12,16,20],shin_in=[5,10,15,20],short=[.04,.08,.12,.16,.2],narrow=[-6,6,12],padin=[-6,-3,3,6],ballast=[-20,20,40,60],ankle_shift=[-8,-4,4,8]).items()for x in l for d in (0,8)]
 opts+=[dict(ak=ak,kk=kk,drop=d,save=17 if d else 0)for ak,kk,d in itertools.product([0,2,4,6,8,12],[0,.6,1.2,1.8],[0,8])]
 return opts
if __name__=='__main__':batch(group(None),'screen',6)
