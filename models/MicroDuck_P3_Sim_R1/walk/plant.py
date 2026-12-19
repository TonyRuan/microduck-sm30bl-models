"""Actual MuJoCo plant randomization. The controller does not read the sampled parameters."""
import json,numpy as np,mujoco as mj
if __package__:
    from .policy import Walk,STRIDE,S,DEG
else:
    from policy import Walk,STRIDE,S,DEG
def domain(seed,level=1.,nominal=False):
    r=np.random.default_rng(seed)
    def scale(a,b):return 1+(r.uniform(a,b)-1)*level
    scales=lambda n,s:(1+level*r.uniform(-s,s,n)).tolist()
    if nominal:level=0.
    return dict(seed=int(seed),level=float(level),torque=scale(.84,1.),kp=scale(.94,1.06),
      kd=scale(.91,1.09),armature=scale(.90,1.1),damping=scale(.85,1.15),
      frictionloss=scale(.75,1.25),per_servo=scales(15,.012),body=scales(16,.018),
      payload_g=float(r.uniform(-25,35)*level),mu=.75+float(r.uniform(-.22,.22)*level),
      tc=.002+float(r.uniform(0,.0012)*level),vy0=float(r.uniform(-.02,.02)*level),
      delay=int(round(r.integers(0,7)*level)),jitter=int(round(r.integers(0,4)*level)))
class Plant:
    def __init__(self):
        m=self.m=mj.MjModel.from_xml_path(str(S/'balance.xml'))
        self.d=mj.MjData(m)
        self.base={k:getattr(m,k).copy() for k in ('body_mass','body_inertia','actuator_gainprm','actuator_biasprm',
          'actuator_forcerange','dof_damping','dof_armature','dof_frictionloss','geom_friction','geom_solref')}
        self.soles=np.array([i for i in range(m.ngeom)if '_sole_' in m.geom(i).name])
        self.ground=m.geom('ground').id
        env=json.loads((S/'bounds.json').read_text())
        self.names=[m.actuator(i).name for i in range(m.nu)]
        self.lo,self.hi=np.deg2rad([env[n]for n in self.names]).T
        assert (m.jnt_qposadr[m.actuator_trnid[:,0]]==np.arange(7,22)).all()
        self.q=np.empty((20,15));self.tau=self.q.copy()
        self.pol=Walk(m,zero=True)
    def reset(self,p):
        m,d=self.m,self.d
        for k,v in self.base.items():getattr(m,k)[:]=v
        if p['level']>0:
            scale=np.array(p['body']);scale[0]+=p['payload_g']*.001/m.body_mass[1]
            m.body_mass[1:]*=scale;m.body_inertia[1:]*=scale[:,None]
            m.actuator_forcerange[:]*=np.minimum(1.,p['torque']*np.array(p['per_servo']))[:,None]
            m.actuator_gainprm[:,0]*=p['kp'];m.actuator_biasprm[:,1]*=p['kp'];m.actuator_biasprm[:,2]*=p['kd']
            m.dof_damping[6:]*=p['damping'];m.dof_armature[6:]*=p['armature'];m.dof_frictionloss[6:]*=p['frictionloss']
            m.geom_friction[self.soles,0]=p['mu'];m.geom_friction[self.ground,0]=p['mu']
            m.geom_solref[self.soles,0]=p['tc']
        mj.mj_setConst(m,d)
        mj.mj_resetDataKeyframe(m,d,0);d.qvel[1]+=p['vy0'];mj.mj_forward(m,d)
        self.rng=np.random.default_rng(p['seed']+541)
        self.delays=self.rng.integers(max(0,p['delay']-p['jitter']),p['delay']+p['jitter']+1,6000)
        self.start=d.subtree_com[1].copy();self.up=d.xmat[1].reshape(3,3)[:,2].copy()
        self.pol.reset(d);self.t=0;self.reason='time'
        self.cap=m.actuator_forcerange[:,1]
        self.obs=self.pol.observe(d)
        return self.obs
    def frame(self,ctrl):
        m,d=self.m,self.d;delay=self.delays[self.t]
        for j in range(20):
            if j==delay:d.ctrl[:]=ctrl
            mj.mj_step(m,d)
            self.q[j]=d.qpos[7:];self.tau[j]=d.actuator_force
        self.t+=1
        bad=(self.q<self.lo)|(self.q>self.hi)
        R=d.xmat[1].reshape(3,3);self.yaw=np.arctan2(R[1,0],R[0,0])
        if bad.any():self.reason='bound '+self.names[np.argwhere(bad)[0,1]]
        elif R[:,2]@self.up<.825335615 or abs(self.yaw)>.75 or d.subtree_com[1,2]<.72*self.start[2]:self.reason='pose'
        return self.reason!='time'
    def segment(self,a):
        x=self.d.subtree_com[1,0];sat=0.;done=False
        for j in range(STRIDE):
            target=self.pol.target(self.d,a if j==0 else None)
            done=self.frame(target)
            sat+=((abs(self.tau)>self.cap-1.e-6).any(axis=1)).mean()
            if done:break
            self.obs=self.pol.observe(self.d)
        dx=self.d.subtree_com[1,0]-x
        yaw,dy,pitch,roll,vx=self.pol.buf.mean(axis=0)
        gate=min(1.,self.t/70)
        cost=.42*min(2.,(dy/.018)**2)+.38*min(2.,(yaw/.055)**2)
        cost+=.18*gate*min(3.,((vx-.085)/.035)**2)+.45*sat/STRIDE+.016*np.sum(np.tanh(a)**2)
        reward=1.15+.18*np.clip(dx/.0085,-1,1.5)-cost-6.*done
        return reward,done
