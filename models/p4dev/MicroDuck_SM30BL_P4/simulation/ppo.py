"""Train a residual on the P4 feedback reference. Outputs are for simulation only."""
from duck_env import *
from stable_baselines3 import PPO
import argparse,torch
if __name__=='__main__':
 p=argparse.ArgumentParser()
 p.add_argument('task',choices=['walk','recover']);p.add_argument('--steps',type=int,default=16384)
 p.add_argument('--out',type=Path,default=D.parent/'replay');args=p.parse_args();args.out.mkdir(exist_ok=True)
 torch.set_num_threads(1)
 env=DuckEnv(args.task);agent=PPO('MlpPolicy',env,device='cpu',n_steps=512,batch_size=128,n_epochs=4,seed=1923,policy_kwargs=dict(log_std_init=-2.3),verbose=0)
 agent.learn(total_timesteps=args.steps)
 agent.save(args.out/args.task)
 tests=[]
 for case in (['ff','fb','prone','back','fl','fr'] if args.task=='recover' else ['stand']):
  for seed in (0,1,2,3):
   for policy in ('base','residual'):
    test=DuckEnv(args.task,randomize=bool(seed),scenario=case)
    obs,info=test.reset(seed=seed);total=0;clip=0;lim=0;x0=test.last_x
    while True:
     act=agent.predict(obs,deterministic=True)[0] if policy=='residual' else np.zeros(15)
     obs,reward,done,end,meta=test.step(act)
     clip+=meta['limit_ms'];lim=max(lim,meta['over_deg']);total+=reward
     if done or end:break
    row=dict(info,seed=seed,controller=policy,steps=test.i,return_sum=total,limit_ms=clip,max_over_deg=lim,dx=meta['x_m']-x0,terminated=done,final_height=meta['height_m'],last_support_N=test.support)
    tests.append(row);print(case,seed,policy,test.i,round(total,2),clip,round(lim,3),flush=True)
 save(args.out/(args.task+'_ppo.json'),dict(steps=agent.num_timesteps,tests=tests))
