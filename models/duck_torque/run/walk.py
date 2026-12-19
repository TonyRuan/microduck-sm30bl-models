"""Residual PPO with per-physics-step load penalties on the 15-DOF SM30BL duck."""
from pathlib import Path
import json, sys, hashlib, argparse, os, time
D=Path(__file__).resolve().parent
TRAIN=D if (D/'control/rl/env.py').is_file() else D.parents[1]/'fit_42/training'
sys.path.insert(0,str(TRAIN))
import numpy as np
import mujoco as mj
import torch
from stable_baselines3 import PPO
from control.rl.env import MicroDuckWalkEnv
from verify_walk import swing_events
from reference import TrimPolicy
torch.set_num_threads(1)
read=lambda p:json.loads(Path(p).read_text())
def save(p,r):Path(p).write_text(json.dumps(r,indent=2,ensure_ascii=False,allow_nan=False)+'\n')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

class TorqueWalk(MicroDuckWalkEnv):
    def __init__(self,scene=D/'scene.xml',parameters=D/'reference.json',box=D/'limits.json',ratio=1.,lag=0,mu=None,log=False,**args):
        cad=args.pop('cad_guard',False)
        super().__init__(scene=scene,parameters=parameters,**args)
        if cad:
            if Path(scene).name=='original.xml':
                from cad_guard import CadGuard
            else:
                sys.path.insert(0,str(D.parent))
                from stance.guard import CadGuard
            self.guard=CadGuard()
            self.guard_order=[[self.model.actuator(i).name for i in range(15)].index(k) for k in self.guard.joint_names]
        m=self.model
        self.ref=TrimPolicy(m,self.parameters)
        self.tags=[m.actuator(i).name for i in range(15)]
        env=read(box)
        self.envelope=np.radians([env[k] for k in self.tags])
        self.ratio=ratio
        assert np.allclose(m.actuator_forcerange[:,1],.980665) and .5<=ratio<=1
        m.actuator_forcerange[:]*=ratio
        self.rating=m.actuator_forcerange[:,1].copy()
        assert self.substeps==20 and 0<=lag<=20
        self.lag=lag
        if mu is not None:
            m.geom_friction[self.ground,0]=mu
            m.geom_friction[list(self.foot),0]=mu
            assert self.ground not in m.pair_geom1 and self.ground not in m.pair_geom2
        assert np.allclose(m.actuator_gear[:,0],1) and np.all(m.actuator_biasprm[:,0]==0)
        self.log=log
        self.tau=np.empty((self.substeps,15))
        self.raw=np.empty_like(self.tau)
        self.q=np.empty_like(self.tau)
        self.vel=np.empty_like(self.tau)
        self.trace=[]
    def reset(self,**kwargs):
        self.trace.clear()
        return super().reset(**kwargs)
    def _integrate(self,previous):
        m,d=self.model,self.data
        if self.lag:
            new=d.ctrl.copy()
            d.ctrl[:]=previous
        for i in range(self.substeps):
            if self.lag and self.lag==i:d.ctrl[:]=new
            mj.mj_step(m,d)
            self.tau[i]=d.actuator_force
            self.raw[i]=d.actuator_length
            self.vel[i]=d.actuator_velocity
            self.q[i]=d.qpos[self.qa]
        if self.lag==self.substeps:d.ctrl[:]=new
        self.raw*=m.actuator_biasprm[:,1]
        self.raw+=self.vel*m.actuator_biasprm[:,2]
        self.raw[:self.lag]+=previous*m.actuator_gainprm[:,0]
        self.raw[self.lag:]+=d.ctrl*m.actuator_gainprm[:,0]
        if self.log:self.trace.append([a.copy() for a in (self.tau,self.raw,self.q,self.vel)])
    def step(self,action):
        obs,r,end,cut,info=super().step(action)
        # Penalize PD demand above the saturation knee as well as actual logged torque.
        # This maintains a gradient in the reward even when commands saturate.
        rel=np.abs(self.raw)/self.rating
        new_terms=dict(demand=-.105*float(np.mean(np.sum(np.maximum(rel-.8,0.)**2,axis=1))),
                       saturation=-.08*float(np.mean(np.sum(rel>=1,axis=1))),
                       torque_sq=-.018*float(np.mean(np.sum((self.tau/self.rating)**2,axis=1))))
        info['reward_terms'].update(new_terms)
        r+=sum(new_terms.values())
        bad=np.any((self.q<self.envelope[:,0])|(self.q>self.envelope[:,1]),axis=0)
        if bad.any() and not end:
            self.reason=info['reason']='substep_envelope'
            self.termination_detail=info['termination_detail']=self.tags[int(bad.argmax())]
            self.ready=False
            r-=4.;end=True;cut=False
        return obs,float(r),bool(end),bool(cut),info

def evaluate(agent=None,save_trace=None,dv=(0,0),**kwargs):
    e=TorqueWalk(log=True,randomize=False,**kwargs)
    obs,info=e.reset(seed=42,options={'initial_velocity_xy':dv})
    log=[info];commands=[];states=[e.data.qpos.copy()];centers=[e.com.copy()]
    while True:
        act=agent.predict(obs,deterministic=True)[0] if agent is not None else np.zeros(15)
        obs,reward,end,cut,info=e.step(act)
        log.append(info);commands.append(e.data.ctrl.copy());states.append(e.data.qpos.copy());centers.append(e.com.copy())
        if end or cut:break
    tau,raw,q,vel=[np.concatenate(tr) for tr in zip(*e.trace)]
    np.testing.assert_allclose(np.clip(raw,-e.rating,e.rating),tau,atol=1.e-10)
    assert not e.data.warning.number.any()
    t,sole,clear,loads,slip,heading,tilt=[np.asarray([v[k] for v in log]) for k in ('time_s','foot_position_m','clearance_m','loads_n','loaded_point_slip_m_s','yaw_rad','tilt_rad')]
    events=swing_events(t,sole,clear,loads)
    fwd=[r for r in events if r['foot_swing_dx_mm']>1.]
    sides=[r['side'] for r in fwd];alt=sum(i!=j for i,j in zip(sides,sides[1:]))
    hit=np.abs(tau)>=e.rating-1e-6
    a={}
    for i,name in enumerate(e.tags):
        edges=np.diff(np.r_[False,hit[:,i],False].astype(int))
        duration=np.where(edges==-1)[0]-np.where(edges==1)[0]
        a[name]=dict(hit_pct=float(100*hit[:,i].mean()),rms_Nm=float(np.sqrt(np.mean(tau[:,i]**2))),
            max_ms=int(max(duration,default=0)),peak_Nm=float(np.abs(tau[:,i]).max()),
            pd_p99_Nm=float(np.quantile(abs(raw[:,i]),.99)),max_speed_rad_s=float(np.max(abs(vel[:,i]))),
            q_deg=np.degrees([q[:,i].min(),q[:,i].max()]).tolist())
    r=dict(seconds=info['time_s'],reason=info['reason'],detail=info['termination_detail'],dv=list(dv),
        ratio=e.ratio,lag_ms=e.lag,mu=float(e.model.geom_friction[e.ground,0]),mass_kg=e.model.body_mass.sum(),
        dx_m=float(e.com[0]-e.origin[0]),dy_m=float(e.com[1]-e.origin[1]),max_lateral_m=float(np.max(np.abs(np.asarray(centers)[:,1]-e.origin[1]))),
        peak_tilt_deg=float(np.degrees(max(tilt))),peak_yaw_deg=float(np.degrees(max(abs(heading)))),
        loaded_slip_mm_s=float(slip[loads>3].mean()*1000) if np.any(loads>3) else None,
        forward=[sides.count(s) for s in ('left','right')],alternations=alt,median_lift_mm=float(np.median([v['fully_clear_mm'] for v in fwd])) if fwd else 0.,
        sum_square_Nm2=float(np.sum(np.mean(tau**2,axis=0))),axis_ms_pct=float(100*hit.mean()),any_axis_hit_pct=float(100*hit.any(1).mean()),
        out_of_bounds_ms=int(np.any((q<e.envelope[:,0])|(q>e.envelope[:,1]),axis=1).sum()),axes=a,
        scene_sha256=sha(e.scene),reference_sha256=sha(e.parameters))
    if save_trace:
        out=Path(save_trace)
        out.parent.mkdir(parents=True,exist_ok=True)
        save(out.with_suffix('.json'),dict(**r,events=events))
        np.savez_compressed(out,t=t,qpos=states,com=centers,clear=clear,loads=loads,sole=sole,ctrl=commands,dt=.02,
                      initial_horizontal_velocity_m_s=dv,lag_ms=e.lag,ratio=e.ratio,mu=r['mu'],torque=tau,requested=raw,angles=q,vel=vel)
    e.close()
    return r

def train(args):
    from stable_baselines3.common.env_checker import check_env
    opts=dict(scene=D/'original.xml',parameters=D/'stock.json') if args.stock else {}
    env=TorqueWalk(seconds=6.,randomize=True,**opts)
    check_env(env,warn=True,skip_render_check=True)
    agent=PPO("MlpPolicy",env,n_steps=128,batch_size=64,n_epochs=5,gamma=.985,gae_lambda=.92,learning_rate=.00018,
              policy_kwargs=dict(net_arch=[48,48],log_std_init=-1.65),seed=args.seed,device='cpu',verbose=0)
    args.out.mkdir(exist_ok=True,parents=True)
    x=next(agent.policy.parameters());w=x.detach().clone()
    chunks=[]
    for i in range(0,args.steps,2048):
        agent.learn(min(args.steps-i,2048),reset_num_timesteps=False)
        f=args.out/f'ppo_{agent.num_timesteps}.zip'
        agent.save(f)
        delta=float(torch.linalg.vector_norm(x.detach()-w));assert delta>0
        chunks.append(dict(seed=args.seed,steps=agent.num_timesteps,policy_sha256=sha(f),weight_change=delta,
            scene_sha256=sha(env.scene),ref_sha256=sha(env.parameters),limits_sha256=sha(D/'limits.json')))
        save(args.out/'training.json',chunks)
        print(f.name,delta,flush=True)
    env.close()
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--train',action='store_true');p.add_argument('--steps',type=int,default=8192)
    p.add_argument('--out',type=Path,default=D/'new_training');p.add_argument('--seed',type=int,default=74)
    p.add_argument('--policy',type=Path);p.add_argument('--seconds',type=float,default=20.)
    p.add_argument('--trace',type=Path);p.add_argument('--ratio',type=float,default=1.);p.add_argument('--lag',type=int,default=0)
    p.add_argument('--mu',type=float);p.add_argument('--delay-preset',action='store_true')
    p.add_argument('--stock',action='store_true')
    a=p.parse_args()
    if a.stock and a.delay_preset:p.error('Choose one mass and its own preset.')
    if a.train and (a.delay_preset or a.lag or a.ratio!=1. or a.mu is not None):p.error('Training CLI uses the nominal actuator and floor. Instantiate TorqueWalk for other conditions.')
    if a.train:train(a)
    else:
        result=evaluate(scene=D/('original.xml' if a.stock else 'scene.xml'),parameters=D/('stock.json' if a.stock else 'delay.json' if a.delay_preset else 'reference.json'),agent=PPO.load(a.policy,device='cpu') if a.policy else None,seconds=a.seconds,save_trace=a.trace,ratio=a.ratio,lag=a.lag,mu=a.mu)
        print(json.dumps(result,indent=2))
