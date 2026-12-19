"""Direct sensitivity tests. Tighter virtual stops and a speed screen are diagnostic assumptions."""
from validate import *
from multiprocessing import Pool
def check(arg):
 side,opt=arg
 m=model(head_guard=True)
 if opt in ('stops','both'):
  m.jnt_range[3,1]=63*DEG;m.jnt_range[13,0]=-63*DEG
  m.jnt_range[6,1]=15.5*DEG;m.jnt_range[6,0]=-53.5*DEG
  m.jnt_solref[1:,0]=.0025
 S=D if side!='fb' else D.parent/'route'
 x=np.array([a[:15]for a in read(S/('recover_'+side+'.json'))['x']for _ in range(round(a[-1]*50))])
 d=setup(m,side);start=m.key_ctrl[0].copy();lim=340*DEG*.02
 if opt=='record':
  a={k:[]for k in ['qpos','vel','torque','ctrl','com','load']}
  for i in range(2000):
   mj.mj_step(m,d)
   for k,v in zip(a,[d.qpos,d.qvel,d.actuator_force,d.ctrl,d.subtree_com[1],d.qfrc_constraint[2]]):a[k].append(np.copy(v))
  with np.load('ff.npz')as f:
   assert np.max(abs(f['ctrl'][0]-d.ctrl-np.clip(x[0]-d.ctrl,-lim,lim)))<1.e-12
   for k in a:a[k]=np.concatenate([np.asarray(a[k]),f[k]])
   run(m,d,f['ctrl'][0],.001)
   assert np.max(abs(d.qpos-f['qpos'][0]))<1.e-10
  np.savez_compressed('full_ff.npz',**a)
  return
 run(m,d,d.ctrl,2)
 sat=0;drive=0.;peak=0.;fps=0
 for j in range(len(x)+125):
  d.ctrl[:]+=np.clip((x[j]if j<len(x)else start)-d.ctrl,-lim,lim)
  for i in range(20):
   if opt in ('speed','both'):
    slope=d.qvel[6:]/(73*2*np.pi/60)
    m.actuator_forcerange[:,0]=-.980665*np.clip((1+slope)*3,.0001,1.)
    m.actuator_forcerange[:,1]=.980665*np.clip((1-slope)*3,.0001,1.)
   v=d.qvel[6:].copy();mj.mj_step(m,d)
   peak=max(peak,abs(v).max());w=max(np.where(v*d.actuator_force>.001,abs(v),0.))
   drive=max(drive,w);sat+=int(w>73*2*np.pi/60)
  if j>=len(x)+75:
   fps+=int(gravity(d.qpos[3:7])@gravity(m.key_qpos[0,3:7])>np.cos(6*DEG) and abs(d.qpos[2]-.2033)<.014 and np.linalg.norm(d.qvel[:3])<.1 and np.linalg.norm(d.qvel[3:6])<.5)
 return dict(side=side,test=opt,final_z=float(d.qpos[2]),pose50=fps,drive_speed=drive,max_speed=peak,above_no_load_milliseconds=sat)
if __name__=='__main__':
 check(('ff','record'))
 with Pool(5)as pool:a=pool.map(check,[(k,s)for k in ['prone','back','ff','fb']for s in ['unchanged','stops','speed','both']],chunksize=1)
 save('physical.json',a)
 for v in a:print(v['side'],v['test'],v['pose50'],round(v['drive_speed'],1))
