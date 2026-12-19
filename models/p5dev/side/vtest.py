from rank import *
sys.path.insert(0,str(D/'expanded'))
from side_policy import Controller
from cadcheck import dump
def params(m,s,z):
 return dict(goal_rad=target(m,z[:10],s),ticks=[round(value)for value in z[-3:]],delta_deg=z[:10])
def write(ix=0,iy=0):
 m=build(XML)
 records={name:params(m,s,np.load('best'+str(s)+'.npy')[i])for name,s,i in [('left',-1,ix),('right',1,iy)]}
 dump(D/'deliver/side_params.json',records)
def episode(m,c,rest=2000,extra=0,roll=0,drop=.002,lag=0,cap=TMAX):
 d=setup(m,c,extra=extra,roll=roll,drop=drop);policy=Controller(m);q=[];commands=[];modes=[]
 for i in range(360+rest//20):
  if i>=rest//20:
   if i==rest//20:policy.reset(d)
   goal=policy.act(d);mode=policy.phase
  else:goal=d.ctrl.copy();mode='passive'
  modes.append(mode)
  for j in range(20):
   if j==lag:d.ctrl[:]=goal
   speed=d.qvel[6:]/WMAX
   m.actuator_forcerange[:,0]=-np.minimum(cap,TMAX*np.clip((1+speed)*3,.0001,1.))
   m.actuator_forcerange[:,1]=np.minimum(cap,TMAX*np.clip((1-speed)*3,.0001,1.))
   mj.mj_step(m,d)
   q.append(np.r_[d.qpos,d.qvel,d.actuator_force,d.qfrc_constraint[2]])
   commands.append(d.ctrl.copy())
  if policy.done or policy.failed:break
 q=np.array(q);o=q[rest:];side=-1 if c=='left'else 1
 v=score(m,o,side);jlim=m.jnt_range[1:];e=np.rad2deg(np.maximum(jlim[:,0]-o[:,7:22],o[:,7:22]-jlim[:,1]))
 row=dict(kind=c,done=policy.done,phase=policy.phase,total_ms=len(q),policy_ms=len(o),up_start=up(o[0,3:7]),up_end=v[:3],max_speed=v[6],force_5ms=v[7],force_1ms=o[:,58].max(),max_power_W=(o[:,28:43]*o[:,43:58]).sum(1).max(),end_speed_norm=v[8],end_neck_deg=o[-1,12]/R,peak_neck_deg=o[:,12].max()/R,
          joint_excess_deg=np.maximum(0,e.max(0)),active_limit_ms=int((abs(o[:,43:58])>.980664).any(1).sum()),peak_ctrl_step_deg=float(np.max(abs(np.diff(np.asarray(commands),axis=0)))/R))
 return row,q,commands,modes
def certify(m,g,c):
 row,q,u,modes=episode(m,c,rest=2000 if len(c)>2 else 0);print('raw',row,flush=True)
 arr=g.audit(q[:,:22]);print('clashes',arr['clashes'],list(arr['hits'].keys())[:5],arr['min_ground_mm'],flush=True)
 np.savez_compressed(D/f'{c}.npz',qpos=q[:,:22],qvel=q[:,22:43],tau=q[:,43:58],constraint_z=q[:,58],ctrl=u,modes=modes)
 dump(D/f'{c}_cad.json',arr);dump(D/f'{c}.json',row)
 return row,arr
if __name__=='__main__':
 write(*map(int,sys.argv[1:]));m=build(XML);g=Guard(groups=True)
 for c in ('left','right','fl','fr'):certify(m,g,c)
