"""Single-factor tests of a trained policy. All use the same nominal mass and one initial state."""
import argparse
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from stable_baselines3 import PPO
import torch
from control.rl.env import MicroDuckWalkEnv
from control.rl.ppo import episode,dump,configuration,digest
ROOT=Path(__file__).resolve().parent
class Trial(MicroDuckWalkEnv):
    def __init__(self, *, lag_ms=0, torque_ratio=1., mu=None, taper=False, **kwargs):
        super().__init__(**kwargs)
        m=self.model
        self.lag=int(round(.001*lag_ms/m.opt.timestep))
        assert 0<=self.lag<=self.substeps
        self.taper=taper;self.ratio=torque_ratio
        if mu is not None:
            m.geom_friction[self.ground,0]=mu
            m.geom_friction[list(self.foot),0]=mu
        m.actuator_forcerange[:]*=torque_ratio
        self.rated=m.actuator_forcerange[:,1].copy()
    def _integrate(self,previous):
        d,m=self.data,self.model
        new=d.ctrl.copy()
        if not self.taper:
            if self.lag:
                d.ctrl[:]=previous
                mj.mj_step(m,d,nstep=self.lag)
                d.ctrl[:]=new
            if self.substeps>self.lag:mj.mj_step(m,d,nstep=self.substeps-self.lag)
            return
        for j in range(self.substeps):
            d.ctrl[:]=previous if j<self.lag else new
            v=d.qvel[self.va]
            # Estimated linear stall-to-no-load upper bound only during motoring.
            mot=np.clip(3*self.rated*(1-np.abs(v)/(np.pi/3/.137)),0,self.rated)
            m.actuator_forcerange[:,0]=np.where(v<0,-mot,-self.rated)
            m.actuator_forcerange[:,1]=np.where(v>0,mot,self.rated)
            mj.mj_step(m,d)
if __name__=='__main__':
    cli=argparse.ArgumentParser()
    cli.add_argument('--policy',type=Path,default=ROOT/'runs/pilot/policy.zip')
    cli.add_argument('--seconds',type=float,default=12.)
    cli.add_argument('--out',type=Path,default=ROOT/'results/sensitivity.json')
    args=cli.parse_args()
    torch.set_num_threads(1)
    agent=PPO.load(args.policy,device='cpu')
    cases={'baseline':{},'delay5':dict(lag_ms=5),'delay10':dict(lag_ms=10),'delay20':dict(lag_ms=20),
           'torque95':dict(torque_ratio=.95),'torque90':dict(torque_ratio=.90),'torque80':dict(torque_ratio=.8),
           'mu_050':dict(mu=.5),'mu_095':dict(mu=.95),'speed_cap':dict(taper=True),'combined':dict(taper=True,torque_ratio=.90,lag_ms=10,mu=.5)}
    res={}
    for k,opts in cases.items():
        e=Trial(randomize=False,seconds=args.seconds,**opts)
        if not res:report=configuration(e)
        r,_=episode(e,lambda obs,rng:agent.predict(obs,deterministic=True)[0],42)
        e.close()
        r.pop('example_footfalls',None)
        res[k]=dict(**r,changes=opts)
        print(k,r['reason'],r['termination_detail'],r['seconds'],round(r['displacement_m'][0],3),flush=True)
    dump(args.out,dict(baseline=report,policy_sha256=digest(args.policy),tests=res))
