"""Train a CPU PPO policy or compare zero, random and learned controllers."""
import argparse
import hashlib
import json
from pathlib import Path
from time import perf_counter

import numpy as np

from .env import MicroDuckEnv, SCENE


def make_env(args):
    return MicroDuckEnv(task=args.task, model_path=args.model, episode_seconds=args.seconds,
                        perturbations=not args.quiet, cad_guard=args.cad_guard)


def evaluate(env, actor, seed):
    obs, info = env.reset(seed=seed)
    rng = np.random.default_rng(seed+731)
    total = 0.
    frames = 0
    bilateral = 0
    unilateral = np.zeros(2, dtype=int)
    contact_switches = np.zeros(2, dtype=int)
    previous = None
    max_torque = max_tilt = slip_sum = squared_velocity_error = 0.
    while True:
        action = actor(obs,rng)
        obs,r,terminated,truncated,info = env.step(action)
        total += r
        frames += 1
        contact = info["sole_contact"]
        bilateral += int(contact.all())
        if contact.sum()==1:
            unilateral += contact.astype(int)
        if previous is not None:
            contact_switches += (contact != previous)
        previous=contact.copy()
        max_torque=max(max_torque, info["peak_joint_torque_nm"])
        max_tilt=max(max_tilt, info["torso_tilt_error_deg"])
        squared_velocity_error += (info["com_velocity_world_m_s"][0]-info["command_m_s"])**2
        slip_sum += info["support_slip_m_s"]
        if terminated or truncated:
            break
    duration=frames*env.dt
    dx,dy,dz=info["com_displacement_m"]
    return dict(seed=int(seed), control_steps=frames, seconds=round(duration,4), reached_horizon=bool(truncated),
                reason=info["termination_reason"], cad_contact_pairs=info["cad_contact_pairs"],
                return_sum=round(total,5), reward_per_step=round(total/frames,5),
                com_delta_xyz_m=[round(float(d),5) for d in (dx,dy,dz)], avg_forward_m_s=round(float(dx)/duration,5),
                forward_command_m_s=info["command_m_s"], forward_speed_rmse_m_s=round(np.sqrt(squared_velocity_error/frames),5),
                both_soles_fraction=round(bilateral/frames,4),
                single_sole_fractions=np.round(unilateral/frames,4).tolist(),
                contact_flag_switches=contact_switches.tolist(),
                contact_mean_slip_m_s=round(slip_sum/frames,5), max_tilt_error_deg=round(max_tilt,4),
                peak_actuator_abs_nm=round(max_torque,5))


def environment_info(env):
    import gymnasium
    import mujoco
    import stable_baselines3
    import torch
    return dict(task=env.task, episode_seconds=env.max_steps*env.dt, perturbations=env.perturbations,
                cad_guard=env.guard is not None, action_order=list(env.joint_names),
                obs_size=env.observation_space.shape[0], physics_timestep_s=float(env.model.opt.timestep),
                policy_timestep_s=env.dt,
                model_xml_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest()
                                  for p in sorted(env.model_path.parent.glob("*.xml"))},
                versions=dict(mujoco=mujoco.__version__, gymnasium=gymnasium.__version__,
                              stable_baselines3=stable_baselines3.__version__, torch=torch.__version__))


def write_json(path, value):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(value,ensure_ascii=False,indent=2)+"\n",encoding="utf8")


def train(args):
    from stable_baselines3 import PPO
    from stable_baselines3.common.monitor import Monitor
    from stable_baselines3.common.env_checker import check_env

    env = make_env(args)
    check_env(env,warn=True,skip_render_check=True)
    args.output.mkdir(parents=True,exist_ok=True)
    monitored=Monitor(env)
    try:
        if args.resume:
            model=PPO.load(args.resume,env=monitored,device="cpu")
            model.set_random_seed(args.seed)
        else:
            model=PPO("MlpPolicy", monitored,learning_rate=3e-4, n_steps=128,
                      batch_size=64, n_epochs=5, gamma=.99, gae_lambda=.95, ent_coef=0.,
                      policy_kwargs=dict(net_arch=[64,64],log_std_init=-1.6),
                      seed=args.seed,device="cpu",verbose=0)
        weight_before=next(model.policy.parameters()).detach().cpu().numpy().copy()
        n_before=model.num_timesteps
        epochs_before=model._n_updates
        optimizer_state=model.policy.optimizer.state
        first_param=next(model.policy.parameters())
        gradient_steps_before=int(optimizer_state.get(first_param,{}).get("step",0))
        start=perf_counter()
        model.learn(total_timesteps=args.steps,reset_num_timesteps=not args.resume)
        elapsed=perf_counter()-start
        weight_after=next(model.policy.parameters()).detach().cpu().numpy()
        change=float(np.linalg.norm(weight_after-weight_before))
        model.save(args.output/"policy.zip")
        result=environment_info(env)
        result.update(seed=args.seed,requested_steps=args.steps,actual_steps=int(model.num_timesteps-n_before),
                      total_policy_transitions=int(model.num_timesteps),
                      resumed_policy_sha256=hashlib.sha256(args.resume.read_bytes()).hexdigest() if args.resume else None,
                      ppo_epochs_completed=int(model._n_updates-epochs_before),
                      optimizer_gradient_steps=int(optimizer_state[first_param]["step"])-gradient_steps_before,
                      elapsed_s=round(elapsed,2),
                      parameter_l2_change_first_tensor=round(change,7),
                      rollout_steps=model.n_steps,batch_size=model.batch_size,epochs=model.n_epochs,
                      gamma=model.gamma,gae_lambda=model.gae_lambda)
        write_json(args.output/"training.json",result)
        print(json.dumps(result,indent=2),flush=True)
    finally:
        monitored.close()


def benchmark(args):
    from stable_baselines3 import PPO
    env=make_env(args)
    model=None if args.policy is None else PPO.load(args.policy,device="cpu")
    controllers={"zero":lambda obs,rng:np.zeros(env.action_space.shape,dtype=np.float32),
                 "random":lambda obs,rng:rng.uniform(-1,1,env.action_space.shape).astype(np.float32)}
    if model is not None:
        controllers["ppo"]=lambda obs,rng:model.predict(obs,deterministic=True)[0]
    try:
        result=environment_info(env)
        result["controllers"]={}
        for name,actor in controllers.items():
            records=[evaluate(env,actor,args.seed+i) for i in range(args.episodes)]
            result["controllers"][name]=records
            print(name, "horizons",sum(r["reached_horizon"] for r in records),"/",len(records),
                  "mean return",round(np.mean([r["return_sum"] for r in records]),3),
                  "both soles",round(np.mean([r["both_soles_fraction"] for r in records]),3),flush=True)
        write_json(args.output/"evaluation.json",result)
    finally:
        env.close()


def main():
    import torch
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="job",required=True)
    learning=sub.add_parser("train")
    learning.add_argument("--steps",type=int,default=32768)
    learning.add_argument("--resume",type=Path)
    evaluation=sub.add_parser("evaluate")
    evaluation.add_argument("--policy",type=Path,help="SB3 zip; omit to run only zero/random baselines")
    evaluation.add_argument("--episodes",type=int,default=3)
    for subparser in [learning,evaluation]:
        subparser.add_argument("--task",choices=("balance","track"),default="balance")
        subparser.add_argument("--model",type=Path,default=SCENE)
        subparser.add_argument("--output",type=Path,required=True)
        subparser.add_argument("--seconds",type=float,default=8.)
        subparser.add_argument("--seed",type=int,default=7 if subparser is learning else 91)
        subparser.add_argument("--quiet",action="store_true",help="Disable seeded initial velocity noise and training pushes")
        subparser.add_argument("--cad-guard",action="store_true",help="Check detailed CAD overlaps at every policy tick")
    args=parser.parse_args()
    torch.set_num_threads(1)
    if args.job=="train":
        if args.steps<=0:
            parser.error("--steps must be positive")
        train(args)
    else:
        if args.episodes<=0:
            parser.error("--episodes must be positive")
        benchmark(args)


if __name__=="__main__":
    main()
