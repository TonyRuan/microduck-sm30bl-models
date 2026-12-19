from coach import Controller,pitch,side,stance
from pre import *
from feedback import TrimPolicy
from foot import swing_events
THIS=Path(__file__).resolve().parent
P4=THIS.parent/'main'
sys.path.insert(0,str(P4))
import morph
def mk(weight=300,plan='mt.candidate.json',idx=0,xml='near.xml',F=.003,emit=None):
 cfg=read(P4/plan)[idx] if plan else None
 par=pilot(weight=weight,sub=P4/xml)
 m=loadP(**par,savefile=emit)
 stand=np.array(cfg['stand']) if cfg else morph.ref
 prms=np.array(cfg['parameters']) if cfg else np.array(read(morph.V/'tuned.json')['parameters'])
 morph.pose(m,mj.MjData(m),stand)
 for i in range(m.ngeom):
  if m.geom(i).name.startswith('arc_'):m.geom_solref[i,0]=F
 return m,stand,prms
def assess(m,stand,prms,case,sec=10,gains=None,walk=0,dt=.001,savepath=None,extra=0,roll=0,delay=0,cap=.980665,push=None):
 m.opt.timestep=dt
 d=init(m,case,extra,roll);bot=Controller(m,gains=gains);bot.reset(d)
 act=TrimPolicy(m,morph.V/'tuned.json');act.p[:]=prms;act.pitch_trim=-stand[0]
 nsteps=round(.020/dt)
 block=round(sec*50);n=block+round(walk*50)
 T=n*nsteps;q=np.zeros((T,22));v=np.empty((T,21));tau=np.empty((T,15));com=np.empty((T,3));u=np.empty_like(tau)
 force=np.zeros(T);touch=np.zeros((n,3));modes=[];dist=np.zeros(n)
 feet=np.zeros(m.ngeom,dtype=int);buf=np.zeros(6)
 for g in range(m.ngeom):
  key=m.geom(g).name
  if key.startswith('left_sole_'):feet[g]=1
  if key.startswith('right_sole_'):feet[g]=2
 for i in range(n):
  if i<block:
   goal=bot.act(d);modes.append(bot.phase)
  else:
   if i==block:act.reset(d);loc=d.subtree_com[1].copy()
   goal=act.act(d);modes.append('walk')
  for j in range(nsteps):
   if j==round(delay*.001/dt):d.ctrl[:]=goal
   t=i*nsteps+j
   v[t]=d.qvel
   speed=v[t,6:]/(73*2*np.pi/60)
   m.actuator_forcerange[:,0]=-np.minimum(cap,.980665*np.clip((1+speed)*3,.0001,1.))
   m.actuator_forcerange[:,1]=np.minimum(cap,.980665*np.clip((1-speed)*3,.0001,1.))
   mj.mj_step(m,d)
   u[t]=d.ctrl;q[t]=d.qpos;com[t]=d.subtree_com[1];tau[t]=d.actuator_force;force[t]=d.qfrc_constraint[2]
  for x,g in enumerate(d.contact.geom):
   if 0 in g:
    mj.mj_contactForce(m,d,x,buf);touch[i,feet[g.sum()]]+=buf[0]
  if i>=block:dist[i]=np.linalg.norm(d.subtree_com[1]-loc)
 rel=rot(q[:,3:7]);up=rot(m.key_qpos[0,3:7]);angular=np.degrees(np.arccos(np.clip(rel@up,-1,1)))
 ei=block*nsteps
 good=np.logical_and.reduce([angular<5,abs(q[:,2]-m.key_qpos[0,2])<.012,np.linalg.norm(v[:,:3],axis=1)<.06,np.linalg.norm(v[:,3:6],axis=1)<.45])
 last=good[ei-nsteps*50:ei].all() and np.all(touch[block-50:block,0]<1) and np.all(touch[block-50:block,1:]>3)
 err=np.maximum(m.jnt_range[1:,0]-q[:,7:],q[:,7:]-m.jnt_range[1:,1])/DEG
 drive=np.where(v[:,6:]*tau>.001,abs(v[:,6:]),0.)
 SAT=np.any(abs(tau)>cap-1.e-6,axis=1)
 valid=bool(last) and bot.phase=='hold'
 label=m.actuator(int(np.max(err,axis=0).argmax())).name
 out=dict(case=case,kind=bot.kind,success=valid,tilt=float(angular[ei-1]),z=q[ei-1,2],phase=bot.phase,extra=extra,roll=roll,lag=delay,torque_cap=cap,dt=dt,drive_speed=float(drive[:ei].max()),speed=float(abs(v[:ei,6:]).max()),peak=float(force[:ei].max()),peak_5ms=float(np.convolve(force[:ei],np.ones(round(.005/dt))/round(.005/dt),'valid').max()),sat_ms=float(SAT[:ei].sum()*dt*1000),angle_over=max(0.,float(err[:ei].max())),worst=label,rise_s=modes.index('rise')/50 if 'rise' in modes else None,stable_s=modes.index('hold')/50 if 'hold'in modes else None,walk_m=float(dist[-1]),end_z=float(q[-1,2]),walk_nonfoot_peak=float(touch[block:,0].max())if walk else None)
 if walk:
  out['walk_sat_pct']=float(SAT[ei:].mean()*100)
  out['walk_z_min']=float(com[ei:,2].min())
  out['walk_dxy']=(com[-1,:2]-com[ei,:2]).tolist()
 if savepath:
  np.savez_compressed(savepath,qpos=q,vel=v,torque=tau,com=com,ctrl=u,load=force,mode=modes,touch=touch,angle=angular)
 return out
def once2(arg):
 case,wt,roll,extra=arg;m,q,p=mk(weight=wt)
 z=assess(m,q,p,case,sec=9.,walk=4.,extra=extra,roll=roll)
 print(case,wt,z['phase'],round(z['tilt'],2),round(z['angle_over'],2),z['worst'],round(z['peak']),round(z['drive_speed'],2),z['sat_ms'],z['rise_s'],round(z['walk_m'],2),round(z['walk_z_min'],3),round(z['walk_sat_pct'],2),flush=True)
 return dict(weight=wt,**z)
if __name__=='__main__':
 with Pool(3)as pool:y=pool.map(once2,[(c,w,0,0)for w in [300,180,255,365,410]for c in ('ff','fb','prone','back')])
 save(THIS/'early.json',y)
