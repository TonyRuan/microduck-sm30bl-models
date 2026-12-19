from basics import *
sys.path.insert(0,str(D.parent.parent))
from geom.floor import model
from brake import gravity
def program(side):
 a=read(D/('recover_'+side+'.json'));assert a['source']==side
 return np.stack([row[:15]for row in a['x']for _ in range(round(row[15]*50))])
def simulate(side,ic,dt=.001,record=False,random=None,settle=2.0,restart=False):
 from walk.policy import Walk
 m=model(dt=dt,head_guard=True)
 delay=0
 if random is not None:
  rng=np.random.default_rng(random)
  extra=rng.uniform(-1.,1.);roll=rng.uniform(-1.,1.)
  m.actuator_forcerange[:]*=rng.uniform(.88,1.)
  m.geom_friction[:,0]*=rng.uniform(.90,1.1)
  p=rng.uniform(.97,1.03);m.actuator_gainprm[:,0]*=p;m.actuator_biasprm[:,1]*=p;m.actuator_biasprm[:,2]*=rng.uniform(.95,1.05)
  delay=int(rng.integers(0,6))
  q=rng.uniform(.987,1.013,16);m.body_mass[1:]*=q;m.body_inertia[1:]*=q[:,None]
  mj.mj_setConst(m,mj.MjData(m))
 else:extra=roll=0
 d=setup(m,ic,extra,roll);run(m,d,d.ctrl,settle)
 x=program(side);u=d.ctrl.copy();lim=340*DEG*.02
 q=[];tau=[];vel=[];load=[];z=[];ct=[];cmd=[];C=m.key_ctrl[0]
 up=gravity(m.key_qpos[0,3:7])
 n=round(.02/dt)
 soles={m.geom(i).name.split('_')[0]:[]for i in range(m.ngeom)if '_sole_' in m.geom(i).name}
 for i in range(m.ngeom):
  if '_sole_' in m.geom(i).name:soles[m.geom(i).name.split('_')[0]].append(i)
 sides=np.zeros(m.ngeom,dtype=int);sides[soles['left']]=1;sides[soles['right']]=2
 c=np.zeros(6);ground=m.geom('ground').id;wx=None;walk=None
 for j in range(len(x)+125+int(restart)*200):
  if j==len(x)+125:
   ok=bool(all(ct[-50:]))
   if not ok:break
   walk=Walk(m,zero=True);walk.reset(d);wx=d.subtree_com[1].copy()
  if walk:u=walk.act(d)
  else:u=u+np.clip((x[j] if j<len(x)else C)-u,-lim,lim)
  if record:
   for k in range(n):
    if k==delay:d.ctrl[:]=u
    mj.mj_step(m,d)
    q.append(d.qpos.copy());tau.append(d.actuator_force.copy());vel.append(d.qvel.copy());load.append(d.qfrc_constraint[2]);z.append(d.subtree_com[1].copy());cmd.append(u.copy())
  else:
   if delay:mj.mj_step(m,d,nstep=delay)
   run(m,d,u,.02-dt*delay)
  good=bool((gravity(d.qpos[3:7])@up>np.cos(6*DEG))and abs(d.qpos[2]-.2033)<.014 and np.linalg.norm(d.qvel[:3])<.10 and np.linalg.norm(d.qvel[3:6])<.50)
  if good:
   f=[0.,0.,0.]
   for ii,g in enumerate(d.contact.geom):
    if ground in g:
     mj.mj_contactForce(m,d,ii,c);f[sides[int(g.sum())]]+=c[0]
   good=min(f[1:])>3 and f[0]<1
  ct.append(bool(good))
  if j==len(x)+124:ok=bool(all(ct[-50:]));end=d.qpos.copy()
 a=dict(side=side,initial=ic,step=dt,settle=settle,seed=random,frames=len(x),ok=ok,standing_last_50=sum(ct[len(x)+75:len(x)+125]),height=end[2],error_deg=float(np.arccos(np.clip(gravity(end[3:7])@up,-1,1))/DEG),walk_distance=None if wx is None else float(np.linalg.norm((d.subtree_com[1]-wx)[:2])),final_z=float(d.qpos[2]))
 if record:
  q=np.asarray(q);vel=np.asarray(vel);tau=np.asarray(tau);k=len(x)*n
  a.update(rate_peak=float(np.abs(vel[:k,6:]).max()),command_speed=340,tau_sat_ms=int((abs(tau[:k])>.980664).any(axis=1).sum()),peak_fz=float(np.max(load[:k])),worst_overshoot_deg=float(np.maximum(q[:k,7:]-m.jnt_range[1:,1],m.jnt_range[1:,0]-q[:k,7:]).max()/DEG))
  np.savez_compressed(D/(side+'.npz'),qpos=q,vel=vel,torque=tau,ctrl=cmd,com=z,load=load,ok=ct)
 return a
if __name__=='__main__':
 for side in ['back','prone']:
  a=simulate(side,side,record=True,restart=True)
  print(a,flush=True);save(D/(side+'_nominal.json'),a)
