"""Optional PPO entry point. Install stable-baselines3 separately."""
from duck_env import DuckEnv,ENTRIES
import argparse
import numpy as np

def main():
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor
    ap=argparse.ArgumentParser()
    ap.add_argument("--task",choices=("walk","getup",*ENTRIES),default="getup")
    ap.add_argument("--steps",type=int,default=256)
    ap.add_argument("--seed",type=int,default=611)
    ap.add_argument("--randomize",action="store_true")
    ap.add_argument("--seat",action="store_true",help=argparse.SUPPRESS)
    ap.add_argument("--direct",action="store_true")
    ap.add_argument("--knee-model",choices=["strict","replay"],default="strict")
    ap.add_argument("--save",help="Optional checkpoint stem")
    args=ap.parse_args()
    if args.steps<1:ap.error("steps must be positive")
    torch.set_num_threads(1)
    env=Monitor(DuckEnv(task=args.task,knee_model=args.knee_model,reference=not args.direct,randomize=args.randomize))
    model=PPO("MlpPolicy",env,n_steps=256,batch_size=64,n_epochs=4,learning_rate=1e-4,
              gamma=.998,policy_kwargs={"log_std_init":-1. if args.direct else -3.},
              seed=args.seed,device="cpu",verbose=1)
    model.learn(total_timesteps=args.steps)
    obs,_=env.reset(seed=args.seed+1)
    action,_=model.predict(obs,deterministic=True)
    assert np.isfinite(action).all() and env.action_space.contains(action)
    print("PPO pipeline OK",model.num_timesteps,"simulation control steps")
    if args.save:model.save(args.save)
    env.close()
if __name__=="__main__":main()
