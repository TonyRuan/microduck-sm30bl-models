"""Independent chain test. No resets or rewards inside a trial. Results cover transitions, not full contact certification."""
from demo import *
from multiprocessing import Pool
from walk.plant import domain
def init():
 global m,original,soles
 m=model(head_guard=True)
 original={k:getattr(m,k).copy() for k in ('body_mass','body_inertia','actuator_gainprm','actuator_biasprm','actuator_forcerange','dof_damping','dof_armature','dof_frictionloss','geom_friction','geom_solref')}
 soles=np.array([i for i in range(m.ngeom)if '_sole_' in m.geom(i).name])
def trial(arg):
 seed,ppo=arg
 p=domain(seed)
 for k,val in original.items():getattr(m,k)[:]=val
 scale=np.array(p['body']);scale[0]+=p['payload_g']*.001/m.body_mass[1]
 m.body_mass[1:]*=scale;m.body_inertia[1:]*=scale[:,None]
 cap=m.actuator_forcerange[:,1].copy()*np.minimum(1.,p['torque']*np.array(p['per_servo']))
 m.actuator_gainprm[:,0]*=p['kp'];m.actuator_biasprm[:,1]*=p['kp'];m.actuator_biasprm[:,2]*=p['kd']
 m.dof_damping[6:]*=p['damping'];m.dof_armature[6:]*=p['armature'];m.dof_frictionloss[6:]*=p['frictionloss']
 m.geom_friction[soles,0]=p['mu'];m.geom_friction[m.geom('ground').id,0]=p['mu']
 m.geom_solref[soles,0]=p['tc']
 mj.mj_setConst(m,mj.MjData(m))
 d=setup(m,'stand');bot=Duck(m,ppo);bot.reset(d)
 d.qvel[1]+=p['vy0'];rng=np.random.default_rng(seed+541)
 delays=rng.integers(max(0,p['delay']-p['jitter']),p['delay']+p['jitter']+1,680)
 bias=rng.uniform(-.15,.15,15)*DEG
 start=d.subtree_com[1].copy()
 # Same requests as the two videos' full integration tests, with a final hold.
 air=0;peak=0;worst=0;vmax=0;flight=0;z0=None;last=None
 full=[]
 bounds=json.loads((D/'simulation/bounds.json').read_text())
 low,high=DEG*np.array([bounds[m.actuator(i).name]for i in range(15)]).T
 q=np.empty((20,15));ts={30:'walk',280:'hop',530:'walk',620:'stand'}
 for i in range(680):
  cmd=bot.act(d,ts.get(i))+bias;dl=delays[i]
  for j in range(20):
   if j==dl:d.ctrl[:]=cmd
   speed=d.qvel[6:]/(73*np.pi/30.)
   m.actuator_forcerange[:,0]=-np.minimum(cap,.980665*np.clip((1+speed)*3,.0001,1.))
   m.actuator_forcerange[:,1]=np.minimum(cap,.980665*np.clip((1-speed)*3,.0001,1.))
   mj.mj_step(m,d);q[j]=d.qpos[7:]
   if bot.mode=='hop':
    if d.qfrc_constraint[2]<1:
     if air==0:z0=d.subtree_com[1,2]
     air+=1;flight=max(flight,air);peak=max(peak,1000*(d.subtree_com[1,2]-z0))
    else:air=0
  worst=max(worst,float(np.max(np.maximum(q-high,low-q)))/DEG)
  if bot.mode in ('down','brace','wait'):break
 steps=[v[1]for v in bot.events];dx=float(d.subtree_com[1,0]-start[0])
 ok=bool(steps.count('walk')==2 and 'hop'in steps and not bot.hop.skipped and flight>=25 and peak>=.8 and dx>.24 and bot.mode=='stand' and bot.balanced(d))
 return dict(seed=int(seed),ppo=bool(ppo),dx=dx,flight_ms=int(flight),rise_mm=float(peak),final=bot.mode,skipped=bot.hop.skipped,events=bot.events,completed=ok,bound_error_deg=float(worst),and_in_angle_box=bool(ok and worst<1.e-6),domain=p,zero_offset_deg=(bias/DEG).tolist())
if __name__=='__main__':
 with Pool(6,initializer=init)as pool:
  r=list(pool.imap(trial,[(s,b)for s in range(414170,414186)for b in (False,True)],chunksize=1))
 save(R/'chain.json',r)
 for b in (False,True):
  a=[v for v in r if v['ppo']==b];print(b,sum(v['completed'] for v in a),sum(v['and_in_angle_box'] for v in a),[(v['flight_ms'],round(v['rise_mm'],2),v['final'])for v in a])
