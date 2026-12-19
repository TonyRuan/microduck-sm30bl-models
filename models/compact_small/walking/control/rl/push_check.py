"""Measure the frozen residual policy under brief lateral forces at the torso COM."""
import argparse
from pathlib import Path
import torch
from stable_baselines3 import PPO
from .env import MicroDuckWalkEnv
from .ppo import configuration, digest, dump, episode


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("--policy",type=Path,required=True)
    p.add_argument("--out",type=Path,required=True)
    p.add_argument("--cad-guard",action="store_true")
    args=p.parse_args()
    torch.set_num_threads(1)
    env=MicroDuckWalkEnv(seconds=12.,randomize=False,cad_guard=args.cad_guard)
    alg=PPO.load(args.policy,device="cpu")
    actor=lambda obs,rng:alg.predict(obs,deterministic=True)[0]
    result=configuration(env)
    result.update(policy_sha256=digest(args.policy),application="world lateral +Y force at torso COM, t=[4.00,4.12) seconds",cases=[])
    for force in (0.,1.5,3.,-3.,5.):
        row,_=episode(env,actor,81,lateral_push_n=force)
        row["force_y_n"]=force
        row["applied_impulse_y_ns"]=round(force*min(.12,max(0.,row["seconds"]-4.)),6)
        result["cases"].append(row)
    dump(args.out,result)
    print([(r["force_y_n"],r["seconds"],round(r["displacement_m"][0],3)) for r in result["cases"]])
    env.close()


if __name__=="__main__":main()
