"""Gymnasium interface to the exact same servo-limited transition used in bench.py.
Residual actions are normalized, added to the local gait command before slew and lag.
"""
import argparse,json
import gymnasium as gym
from gymnasium import spaces
import numpy as np
from bench import World,Trial,ROOT,TESTS,INTERVAL,write,sha,steps

class LeggedEnv(gym.Env):
    metadata={'render_modes':[]}
    def __init__(self,kind='quad',seconds=6.,radius_deg=1.,randomize=True,trial=None,strict=True):
        self.kind=kind
        self.strict=strict
        self.world=w=World(kind)
        self.randomize=randomize
        self.default=trial or Trial(seconds=seconds)
        self.radius=np.radians(radius_deg)
        self.n=w.model.nu
        self.action_space=spaces.Box(-1.,1.,(self.n,),dtype=np.float32)
        self.observation_space=spaces.Box(-np.inf,np.inf,(13+4*self.n+len(w.feet),),dtype=np.float32)
    def reset(self,*,seed=None,options=None):
        super().reset(seed=seed)
        case=self.default
        if self.randomize:
            r=self.np_random
            case=Trial(seconds=case.seconds,speed=.08,friction=r.uniform(.6,.85),
                       strength=r.uniform(.90,1.),lag=int(r.integers(0,6)),
                       initial_x=r.uniform(-.02,.02),initial_y=r.uniform(-.02,.02))
        self.case=case
        w=self.world
        w.reset(case)
        self.last_a=np.zeros(self.n)
        self.desired=0.
        self.filtered=np.zeros(2)
        self.previous=w.initial_com.copy()
        self.shot=w.sample()
        self.outside=0
        self.sat=np.zeros(self.n,dtype=int)
        self.rms2=np.zeros(self.n)
        return self._obs(),{}
    def _obs(self):
        w=self.world;d=w.data
        g=d.xmat[w.body].reshape(3,3)[2]
        err=self.shot[1]-self.desired
        cmd=self.case.command(w.step_i*INTERVAL)
        x=np.concatenate((g,d.qvel[3:6]*.2,self.filtered*5,
                         [np.sin(err),np.cos(err),cmd[0]*5,cmd[1]*3,min(1.,w.step_i/60.)],
                         (d.qpos[w.qa]-w.q0)*3,d.qvel[w.va]*.2,
                         (w.last-d.qpos[w.qa])*6,self.last_a,
                         self.shot[3]/(w.mass*9.80665)))
        return x.astype(np.float32)
    def step(self,action):
        w=self.world
        a=np.asarray(action,dtype=float).clip(-1.,1.)
        if a.shape!=(self.n,) or not np.all(np.isfinite(a)):raise ValueError('invalid action')
        tau,v,ctrl,(vx,turn)=w.advance(a*self.radius)
        self.desired+=turn*INTERVAL
        self.shot=w.sample()
        center,yaw,tilt,loads,other,feet=self.shot
        self.filtered=.92*self.filtered+.08*(center[:2]-self.previous[:2])/INTERVAL
        self.previous=center.copy()
        c,s=np.cos(self.desired),np.sin(self.desired)
        fwd,side=np.array([[c,s],[-s,c]])@self.filtered
        err=np.arctan2(np.sin(yaw-self.desired),np.cos(yaw-self.desired))
        limited=(abs(tau)>w.cap-1.e-6)
        self.sat+=limited.sum(0)
        self.rms2+=(tau*tau).sum(0)
        failed=tilt>np.pi/4 or center[2]<w.initial_com[2]*.7 or other>1. or bool(w.data.warning.number.any())
        q=w.data.qpos[w.qa]
        outside=bool(((q<w.limits[:,0])|(q>w.limits[:,1])).any())
        self.outside+=int(outside)
        timeout=w.step_i>=round(self.case.seconds/INTERVAL)
        reward=(.65*np.exp(-((fwd-vx)/.08)**2-(side/.12)**2)
                +.3*np.cos(err)-.5*tilt-.1*((tau/w.cap)**2).mean()
                -.35*limited.mean()-.035*((a-self.last_a)**2).mean()
                -.015*(a*a).mean()-4.*int(failed))
        self.last_a=a
        info={'walk_xy':(center[:2]-w.initial_com[:2]).copy(),'yaw_error_deg':float(np.degrees(err)),
              'outside':outside,'fall':bool(failed),'saturation':float(limited.mean()),'tilt_deg':float(np.degrees(tilt))}
        exit_box=self.strict and outside
        return self._obs(),float(reward-3.*exit_box),bool(failed or exit_box),bool(timeout and not (failed or exit_box)),info

def evaluate(kind,case,model):
    env=LeggedEnv(kind,trial=case,randomize=False)
    obs,_=env.reset(seed=701)
    score=0.;head=0.;w=env.world
    a=[];history=[(0.,*env.shot)]
    while True:
        u=np.zeros(env.n) if model is None else model.predict(obs,deterministic=True)[0]
        obs,r,term,trunc,info=env.step(u)
        a.append(u)
        history.append((w.step_i*INTERVAL,*env.shot))
        head=max(head,abs(info['yaw_error_deg']))
        score+=r
        if term or trunc:break
    h={k:np.asarray(x) for k,x in zip(['t','com','yaw','tilt','loads','other','feet'],zip(*history))}
    ev=steps(h,w.initial_feet)
    counts=[sum(int(i['foot']==idx) for i in ev) for idx in range(len(w.feet))]
    samples=w.step_i*20
    dx,dy=info['walk_xy']
    passes=not term and abs(dx-.08*case.seconds)<=.2*.08*case.seconds and abs(dy)<=.20 and head<=30 and min(counts)>=4
    result=dict(seconds=w.step_i*INTERVAL,dx_m=dx,dy_m=dy,peak_heading_error_deg=head,
                peak_tilt_deg=float(np.rad2deg(np.max(h['tilt']))),max_cap_pct=100*float(env.sat.max())/samples,
                max_rms_Nm=np.sqrt(env.rms2.max()/samples),action_rms_deg=float(np.sqrt(np.mean(np.square(a)))),
                forward_swings=counts,passed=bool(passes),return_sum=float(score),fell=info["fall"],outside_frames=env.outside)
    env.close();return result

def experiment(kind,seed,budget):
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.env_checker import check_env
    torch.set_num_threads(1)
    env=LeggedEnv(kind)
    check_env(env,warn=True)
    path=ROOT/'runs'/kind;path.mkdir(parents=True,exist_ok=True)
    model=PPO('MlpPolicy',env,seed=seed,learning_rate=3e-4,n_steps=512,batch_size=64,n_epochs=5,
              gamma=.985,gae_lambda=.95,device='cpu',policy_kwargs={'net_arch':[64,64],'log_std_init':-.8},verbose=0)
    model.learn(total_timesteps=budget)
    model.save(path/f'ppo_{seed}.zip')
    loaded=PPO.load(path/f'ppo_{seed}.zip',device='cpu')
    data=dict(kind=kind,seed=seed,steps=model.num_timesteps,obs_dim=env.observation_space.shape[0],
              acts=env.n,files={s:sha(ROOT/kind/s) for s in ['pilot.py','scene.xml','gait.json','walk_limits_deg.json'] if (ROOT/kind/s).is_file()},
              weights=sha(path/f'ppo_{seed}.zip'),episodes={})
    for test in ('walk','start0','start1','lag10','weak90','push','push_r','floor'):
        outcome=evaluate(kind,TESTS[test],loaded)
        data['episodes'][test]=outcome
        if seed==7:data.setdefault('zero_action',{})[test]=evaluate(kind,TESTS[test],None)
        print(kind,seed,test,outcome['passed'],round(outcome['dx_m'],3),round(outcome['max_cap_pct'],2),flush=True)
    env.close()
    write(path/f'ppo_{seed}.json',data)
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('kind',choices=['biped','quad'])
    parser.add_argument('--seed',type=int,default=7)
    parser.add_argument('--steps',type=int,default=8192)
    opt=parser.parse_args()
    experiment(opt.kind,opt.seed,opt.steps)
