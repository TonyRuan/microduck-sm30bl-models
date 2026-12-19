"""Continuous fb fall, stand-up, stance check and walk. Simulation only."""
from validate import *
from walk.policy import Walk
def full():
 m=model(head_guard=True);d=setup(m,'fb')
 x=program('fb');u=d.ctrl.copy();lim=340*DEG*.02;C=m.key_ctrl[0]
 n=len(x);frames=100+n+125+200;walk=None
 q=[];v=[];tau=[];ctrl=[];com=[];load=[];sole=[];phase=[]
 s=[];up=gravity(m.key_qpos[0,3:7])
 for j in range(frames):
  i=j-100
  if i==n+125:
   walk=Walk(m,zero=True);walk.reset(d);start=d.subtree_com[1].copy()
  if walk:u=walk.act(d)
  elif i>=0:u=u+np.clip((x[i]if i<n else C)-u,-lim,lim)
  d.ctrl[:]=u
  for k in range(20):
   mj.mj_step(m,d)
   q.append(d.qpos.copy());v.append(d.qvel.copy());tau.append(d.actuator_force.copy());ctrl.append(d.ctrl.copy())
   com.append(d.subtree_com[1].copy());load.append(d.qfrc_constraint[2]);sole.append(d.site_xpos[1:3].copy())
   phase.append(0 if i<0 else 1 if i<n else 2 if i<n+125 else 3)
  if i==n+124:s.append(d.qpos[2])
 t=np.arange(1,len(q)+1)*.001
 q=np.array(q);v=np.array(v);tau=np.array(tau)
 if (D/'fb.npz').exists():
  with np.load(D/'fb.npz') as data:np.testing.assert_allclose(q[2000:],data['qpos'],atol=1e-12,rtol=0.)
 np.savez_compressed(D/'full.npz',t=t,qpos=q,vel=v,torque=tau,ctrl=ctrl,com=com,load=load,sole=sole,phase=phase)
 a=simulate('fb','fb',restart=True)
 assert a['ok']and abs(a['final_z']-q[-1,2])<1e-10
 during=slice(2000,2000+20*n)
 peakvel=abs(v[during,6:])
 power=v[during,6:]*tau[during]
 over=np.maximum(q[during,7:]-m.jnt_range[1:,1],m.jnt_range[1:,0]-q[during,7:])
 a.update(full_frames=len(q),initial_pitch_deg=-41,full_s=t[-1],walk_start_s=(100+n+125)*.02,walk_dx=float(d.subtree_com[1,0]-start[0]),walk_dy=float(d.subtree_com[1,1]-start[1]),peak_rad_s=float(peakvel.max()),peak_positive_rad_s=float((peakvel*(power>0)).max()),peak_axis=m.actuator(peakvel.max(0).argmax()).name,position_overshoot_deg=over.max()/DEG,position_axis=m.actuator(over.max(0).argmax()).name,limit_ms=int((abs(tau[during])>=.980664).any(1).sum()),peak_fz=max(load[during]))
 save(D/'nominal.json',a);print(a)
if __name__=='__main__':full()
