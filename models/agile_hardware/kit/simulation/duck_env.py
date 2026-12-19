"""Small residual Gymnasium environment. No device I/O. Run as a script for a reproducibility check."""
from pathlib import Path
from types import SimpleNamespace
import json, gymnasium as gym, numpy as np, mujoco as mj
from reference import TrimPolicy
D=Path(__file__).resolve().parent
class Duck(gym.Env):
    metadata={'render_modes':[]}
    def __init__(self,variant='pod',duration=20.):
        assert variant in ('full','pod')
        self.variant=variant
        self.m=m=mj.MjModel.from_xml_path(str(D/(variant+'.xml')))
        self.d=mj.MjData(m);self.n=m.nu
        self.horizon=round(duration/.02)
        self.names=[m.actuator(i).name for i in range(m.nu)]
        self.ids=np.array([list(json.loads((D/'limits.json').read_text())).index(k) for k in self.names])
        lim=json.loads((D/'limits.json').read_text())
        self.envelope=np.deg2rad([lim[k] for k in self.names])
        self.qa=m.jnt_qposadr[m.actuator_trnid[:,0]];self.va=m.jnt_dofadr[m.actuator_trnid[:,0]]
        self.torso=m.body('torso').id;self.ground=m.geom('ground').id
        self.feet=set(i for i in range(m.ngeom) if any(m.geom(i).name.startswith(s+'_sole_') or m.geom(i).name==s+'_foot_shell' for s in ('left','right')))
        self.action_space=gym.spaces.Box(-1.,1.,(self.n,),np.float32)
        self.observation_space=gym.spaces.Box(-np.inf,np.inf,(11+3*self.n,),np.float32)
    def expand(self,a):
        out=np.zeros((15,*a.shape[1:]));out[self.ids]=a
        return out
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        m,d=self.m,self.d;mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
        self.ref=r=TrimPolicy(m,D/(self.variant+'_control.json'))
        self.lo,self.hi,self.bias=r.lower,r.upper,r.preload
        if self.n==11:
            for key in ('ctrl_ref','lower','upper','preload'):setattr(r,key,self.expand(getattr(r,key)))
            r.model=SimpleNamespace(actuator_ctrlrange=self.expand(m.actuator_ctrlrange))
        self.start=d.subtree_com[self.torso].copy();self.up=d.xmat[self.torso].reshape(3,3)[:,2].copy()
        self.frame=0;r.reset(d)
        return self.observe(),{}
    def observe(self):
        d=self.d;t=2*np.pi*self.frame*.02/self.ref.p[0]
        return np.r_[d.xmat[self.torso].reshape(3,3)[2],d.qvel[:6],np.cos(t),np.sin(t),
                    d.qpos[self.qa],d.qvel[self.va],d.ctrl].astype(np.float32)
    def step(self,action):
        m,d=self.m,self.d
        a=np.clip(np.asarray(action,dtype=float),-1.,1.)
        if a.shape!=(self.n,) or not np.isfinite(a).all():raise ValueError('One finite residual per active motor required')
        view=d if self.n==15 else SimpleNamespace(ctrl=self.expand(d.ctrl),xmat=d.xmat,subtree_com=d.subtree_com,qvel=d.qvel)
        target=self.ref.act(view)[self.ids]+np.radians(2)*a
        target=np.clip(target-self.bias,self.lo,self.hi)+self.bias
        target=np.clip(target,*m.actuator_ctrlrange.T)
        d.ctrl[:]+=np.clip(target-d.ctrl,-np.radians(120)*.02,np.radians(120)*.02)
        prev=d.subtree_com[self.torso,0];tau=np.empty((20,m.nu));bad=False
        for i in range(20):
            mj.mj_step(m,d);tau[i]=d.actuator_force
            q=d.qpos[self.qa]
            bad|=bool(((q<self.envelope[:,0])|(q>self.envelope[:,1])).any())
        # The reference reads pre-integration kinematics, as in the source controller.
        c=d.subtree_com[self.torso].copy();r=d.xmat[self.torso].reshape(3,3)
        yaw=np.arctan2(r[1,0],r[0,0]);tilt=np.arccos(np.clip(r[:,2]@self.up,-1.,1.))
        nonfoot=any(self.ground in x.geom and all(int(i) not in self.feet for i in x.geom) for x in d.contact)
        done=bool(bad or tilt>.60 or abs(yaw)>.75 or c[2]<.72*self.start[2] or nonfoot)
        self.frame+=1;ratio=np.abs(tau)/m.actuator_forcerange[:,1]
        speed=(c[0]-prev)/.02
        rew=np.exp(-((speed-.08)/.09)**2)-.8*tilt**2-.2*yaw**2-.10*np.mean(ratio**2)-.15*np.mean(ratio>.99)-.02*np.mean(a*a)-3.*done
        return self.observe(),float(rew),done,self.frame>=self.horizon,dict(dx_m=c[0]-self.start[0],leg_or_head_at_limit=float(np.mean(np.max(ratio,axis=1)>.99999)))
if __name__=='__main__':
    from gymnasium.utils.env_checker import check_env
    for name in ['full','pod']:
        env=Duck(name);check_env(env,skip_render_check=True)
        expected=np.load(D/(name+'.npz'))
        env.reset();worst=0
        for i in range(1000):
            o,r,done,end,stats=env.step(np.zeros(env.n))
            worst=max(worst,np.max(np.abs(expected['qpos'][i+1]-env.d.qpos)))
            assert not done and np.all(np.isfinite(o)),i
        print(name,env.n,env.m.body_mass.sum(),stats,worst)
        assert end and worst<1.e-6
