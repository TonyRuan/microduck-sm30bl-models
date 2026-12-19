"""Recover and walk without resetting the floating body or velocity in between."""
from drive import *
import sys,argparse
sys.path.insert(0,str(D.parent/'recovery'))
from validate_recovery import setup,build,Controller,classify,WMAX,TMAX
def chain(case,seconds,out):
 m=build();d=setup(m,case);bot=Controller(m);bot.reset(d)
 w=Walk(m,read(D/'trainer.gait.json'))
 n=round(seconds*50);T=20*n;com=np.zeros((T,3));q=np.zeros((T,22));u=np.zeros((n,15));tau=np.zeros((T,15));fz=np.zeros(T);mode=[]
 heights=np.zeros((n,2));forces=heights.copy();feet=np.zeros((n,2,3));geom=classify(m)
 soles=[sole_vertices(m,a)for a in ('left','right')];buf=np.empty(6);hold=0
 for i in range(n):
  if i<450:
   goal=bot.act(d);name=bot.phase;hold=hold+1 if name=='hold'else 0
  elif i<530:
   if hold<50:raise RuntimeError('insufficient hold')
   s=min(1.,(i-449)/50);goal=m.key_ctrl[0]+(w.goal-m.key_ctrl[0])*s*s*(3-2*s);name='prepare'
  else:
   if i==530:w.reset(d);yaw0=w.yaw0
   goal=w.act(d);name='walk'
  mode.append(name);u[i]=goal;d.ctrl[:]=goal
  for j in range(20):
   t=i*20+j;v=d.qvel[6:]/WMAX
   m.actuator_forcerange[:,0]=-TMAX*np.clip((1+v)*3,.0001,1.)
   m.actuator_forcerange[:,1]= TMAX*np.clip((1-v)*3,.0001,1.)
   mj.mj_step(m,d);q[t]=d.qpos;tau[t]=d.actuator_force;com[t]=d.subtree_com[1];fz[t]=d.qfrc_constraint[2]
  feet[i]=d.site_xpos[1:]
  for l,(g,v) in enumerate(soles):heights[i,l]=d.geom_xpos[g,2]+np.min(v@d.geom_xmat[g].reshape(3,3)[2])
  for ci,(a,b) in enumerate(d.contact.geom):
   if a*b==0 and geom[a+b]in (1,2):mj.mj_contactForce(m,d,ci,buf);forces[i,geom[a+b]-1]+=buf[0]
 t=np.arange(n)*.02+.02
 swings=[s for s in swing_events(t,feet,heights,forces) if s['lift_s']>=10.6 and s['foot_swing_dx_mm']>1]
 alt=sum(e['side']!=y['side']for e,y in zip(swings,swings[1:]))
 delta=w.R@(com[-1]-com[10599]);base=D.parent/'recovery/results'/(case+'.npz')
 deviation=abs(np.load(base)['qpos']-q[:9000]).max()
 data=dict(case=case,seconds=seconds,hold_s=hold*.02,delta_m=delta,alternations=int(alt),events=swings,max_prefix_error=deviation,min_walk_com=com[10600:,2].min(),peak_walking_joint_velocity=np.max(np.abs(np.diff(q[10600:,7:],axis=0)))*1000,ending_up=fwd(q[-1,3:7]))
 print(case,delta,alt,data['min_walk_com'],deviation,flush=True)
 out.mkdir(exist_ok=True);tag='chain' if case=='ff'else 'chain_'+case;save(out/(tag+'.json'),data)
 np.savez_compressed(out/(tag+'.npz'),qpos=q,mode=mode,torque=tau,com=com,ctrl=u,fz=fz,loads=forces,height=heights,feet=feet)
if __name__=='__main__':
 p=argparse.ArgumentParser();p.add_argument('case',choices=['ff','fb','prone','back']);p.add_argument('--seconds',type=float,default=17.);p.add_argument('--output',type=Path,default=D.parent/'replay')
 args=p.parse_args()
 if args.seconds<11:raise ValueError('Allow at least 11 seconds')
 chain(args.case,args.seconds,args.output)
