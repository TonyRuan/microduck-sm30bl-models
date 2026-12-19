from reverse import *
g=np.load('rev0.npy');best=g[np.argmax(g[:,10]),:10].copy()
def buildcontrol(t):
 v,n,rate,name=t
 start=trajectory(v)
 goal=E.ref
 diff=goal-start[n-1]
 ramp=np.clip(diff,-np.arange(1,25)[:,None]*rate*RAD*.02,np.arange(1,25)[:,None]*rate*RAD*.02)
 return np.vstack([start[:n],start[n-1]+ramp,np.tile(goal,(115,1))])
def evaluate_end(t):
 u=buildcontrol(t)
 mj.mj_setState(E.m,E.d,E.x0,st);a=solve(u)
 q=a[-1]
 return [*t[0],t[1],t[2],q[8],q[9],q[10],*a[:,0:7].max(axis=0)]
def record(t):
 u=buildcontrol(t);m,d=initial();step(m,d,2000)
 arr=[]
 for y in u:
  d.ctrl[:]=y
  for j in range(20):
   vel=d.qvel.copy()
   step(m,d,1);arr.append(np.r_[d.qpos,vel,d.actuator_force,d.qfrc_constraint[2]])
 q=np.array(arr);show(m,d)
 name=t[-1]
 np.savez_compressed(name+'.npz',ctrl=u,qpos=q[:,:22],vel=q[:,22:43],tau=q[:,43:58],force=q[:,58])
 save(D/(name+'.json'),u.tolist())
if __name__=='__main__':
 restore()
 for n in range(73,83):
  out=evaluate_end((best,n,600,'test'));print(n,np.round(out[12:15],2),flush=True)
  if abs(out[12]+12.7)<3:record((best,n,600,f'ok{n}'));break
