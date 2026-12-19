from validate import *
if __name__=='__main__':
 m=model(head_guard=True);d=setup(m,'ff');U=program('ff');lim=340*DEG*.02
 q=[];v=[];t=[];z=[];f=[]
 for i in range(101+len(U)+125):
  goal=U[i-101]if 101<=i<101+len(U)else m.key_ctrl[0]
  d.ctrl[:]+=np.clip(goal-d.ctrl,-lim,lim)
  for _ in range(20):
   mj.mj_step(m,d);q.append(d.qpos.copy());t.append(d.actuator_force.copy());z.append(d.subtree_com[1].copy());f.append(d.qfrc_constraint[2])
 print(d.qpos[2],gravity(d.qpos[3:7]))
 np.savez_compressed(D.parent/'runs/delay.npz',qpos=q,torque=t,com=z,load=f)
