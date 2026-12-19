"""Train or evaluate a CPU PPO residual policy on the physical 15-servo periodic gait."""
import argparse
from hashlib import sha256
import json
from pathlib import Path
import time
import numpy as np
from stable_baselines3 import PPO
import torch
from .env import MicroDuckWalkEnv, ROOT
from verify_walk import swing_events


def digest(path):
    return sha256(Path(path).read_bytes()).hexdigest()


def configuration(env):
    import gymnasium, mujoco, stable_baselines3
    return dict(scene_sha256=digest(env.scene),robot_sha256=digest(env.scene.parent/"robot.xml"),
                teacher_sha256=digest(env.parameters),residual_deg=float(np.degrees(env.amp)),
                cad_guard=env.guard is not None,walk_limits=env.walk_limits,walk_limits_sha256=digest(ROOT/"model/walk_limits_deg.json"),episode_s=env.dt*env.horizon,
                speed_command_m_s=env.cmd,physics_dt_s=float(env.model.opt.timestep),
                control_dt_s=env.dt,observation_size=env.observation_space.shape[0],
                action_size=env.action_space.shape[0],mujoco=mujoco.__version__,gymnasium=gymnasium.__version__,
                sb3=stable_baselines3.__version__,torch=torch.__version__)


def make(args, teacher=True):
    return MicroDuckWalkEnv(scene=args.scene,parameters=args.parameters,seconds=args.seconds,
                            speed=args.speed,cad_guard=args.cad_guard,teacher=teacher,
                            residual_deg=args.residual_deg,randomize=not args.quiet)


def dump(path,data):
    path.parent.mkdir(parents=True,exist_ok=True)
    path.write_text(json.dumps(data,indent=2)+"\n")


def train(args):
    from stable_baselines3.common.env_checker import check_env
    env=make(args)
    check_env(env,warn=True,skip_render_check=True)
    alg=(PPO.load(args.resume,env=env,device="cpu") if args.resume else
         PPO("MlpPolicy",env,n_steps=128,batch_size=64,n_epochs=5,gamma=.985,gae_lambda=.92,
             learning_rate=.0002,policy_kwargs=dict(net_arch=[48,48],log_std_init=-1.4),
             seed=args.seed,device="cpu",verbose=0))
    alg.set_random_seed(args.seed)
    n0=alg.num_timesteps
    param=next(alg.policy.parameters())
    before=param.detach().clone()
    optim=alg.policy.optimizer.state
    g0=int(optim.get(param,{}).get("step",0))
    t0=time.perf_counter()
    alg.learn(total_timesteps=args.steps,reset_num_timesteps=not args.resume)
    args.out.mkdir(parents=True,exist_ok=True)
    policy=args.out/"policy.zip";alg.save(policy)
    diff=float(torch.linalg.vector_norm(param.detach()-before))
    gradients=int(optim[param]["step"])-g0
    if not gradients or not diff: raise RuntimeError("Optimizer failed to update network")
    reloaded=PPO.load(policy,device="cpu")
    obs,_=env.reset(seed=391)
    assert np.allclose(reloaded.predict(obs,deterministic=True)[0],alg.predict(obs,deterministic=True)[0])
    record=configuration(env)
    record.update(seed=args.seed,requested_steps=args.steps,actual_steps=alg.num_timesteps-n0,
                  gradient_steps=gradients,weight_l2_change=diff,policy_sha256=digest(policy),
                  resumed_from_sha256=digest(args.resume) if args.resume else None,
                  elapsed_s=round(time.perf_counter()-t0,3),reloaded=True)
    dump(args.out/"training.json",record)
    print("PPO",record["actual_steps"],"transitions",gradients,"gradient steps",flush=True)
    env.close()


def episode(env, actor, seed, lateral_push_n=0.):
    obs,info=env.reset(seed=seed)
    rng=np.random.default_rng(seed+4167)
    rows=[info]; rew=0.; control=[]; max_res=0.
    while True:
        if lateral_push_n:
            during_push=4.-1e-8 <= env.data.time < 4.12-1e-8
            env.data.xfrc_applied[env.torso,1]=lateral_push_n if during_push else 0.
        a=actor(obs,rng)
        max_res=max(max_res,float(np.max(np.abs(a))))
        obs,r,done,to,info=env.step(a);rew+=r;rows.append(info)
        control.append(env.data.ctrl.copy())
        if done or to:break
    data={k:np.asarray([r[k] for r in rows]) for k in
          ("time_s","foot_position_m","clearance_m","loads_n","loaded_point_slip_m_s","tilt_rad","yaw_rad","peak_torque_nm")}
    events=swing_events(data["time_s"],data["foot_position_m"],data["clearance_m"],data["loads_n"])
    completed=[r for r in events if r["foot_swing_dx_mm"]>1.]
    loaded=data["loads_n"]>3.
    alternating=sum(a["side"]!=b["side"] for a,b in zip(completed,completed[1:]))
    record=dict(seed=seed,initial_horizontal_velocity_m_s=env.initial_velocity_xy.tolist(),
                seconds=info["time_s"],return_sum=round(rew,4),reason=info["reason"],
                termination_detail=info["termination_detail"],
                peak_abs_heading_deg=float(np.degrees(np.max(np.abs(data["yaw_rad"])))),
                cad_hits=info["cad_hits"],displacement_m=info["displacement_m"].tolist(),
                peak_tilt_deg=float(np.degrees(data["tilt_rad"]).max()),peak_torque_nm=float(data["peak_torque_nm"].max()),
                load_weighted_contact_point_slip_mean_mm_s=float(data["loaded_point_slip_m_s"][loaded].mean()*1000) if loaded.any() else 0.,
                min_cad_sole_z_mm=(1000*data["clearance_m"].min(0)).tolist(),
                max_cad_sole_z_mm=(1000*data["clearance_m"].max(0)).tolist(),genuine_flights=len(events),
                forward_landings_by_side=[sum(r["side"]==s for r in completed) for s in ("left","right")],
                alternating_adjacent_forward_landings=alternating,example_footfalls=completed[:6],max_abs_normalized_action=max_res,
                max_applied_target_change_deg_s=float(np.degrees(np.max(np.abs(np.diff(np.vstack([env.ref.ctrl_ref,control]),axis=0))))/env.dt))
    return record,np.asarray(control)


def evaluate(args):
    env=make(args);stand=make(args,teacher=False)
    policy=PPO.load(args.policy,device="cpu")
    actors=dict(teacher=lambda o,r:np.zeros(15),ppo=lambda o,r:policy.predict(o,deterministic=True)[0],
                uniform_residual=lambda o,r:r.uniform(-1.,1.,15),standing=lambda o,r:np.zeros(15))
    cfg=configuration(env);cfg.update(policy_sha256=digest(args.policy),controllers={})
    for name in args.controllers.split(","):
        actor=actors[name]; es=[]
        for i in range(args.episodes):
            e,ctrl=episode(stand if name=="standing" else env,actor,args.seed+i)
            if name=="ppo" and i==0 and args.save_stream:
                args.save_stream.parent.mkdir(parents=True,exist_ok=True)
                np.savez_compressed(args.save_stream,ctrl=ctrl,dt=env.dt,
                                    initial_horizontal_velocity_m_s=env.initial_velocity_xy)
            es.append(e)
        cfg["controllers"][name]=es
        print(name,[(round(e["displacement_m"][0],3),e["forward_landings_by_side"],e["reason"]) for e in es],flush=True)
    dump(args.out/"evaluation.json",cfg);env.close();stand.close()


def main():
    from gymnasium.utils.env_checker import check_env
    parser=argparse.ArgumentParser(description=__doc__)
    sub=parser.add_subparsers(dest="action",required=True)
    train_parser=sub.add_parser("train"); train_parser.add_argument("--steps",type=int,default=8192)
    train_parser.add_argument("--resume",type=Path)
    ev=sub.add_parser("evaluate");ev.add_argument("--policy",type=Path,required=True)
    ev.add_argument("--episodes",type=int,default=3);ev.add_argument("--controllers",default="teacher,ppo,uniform_residual,standing")
    ev.add_argument("--save-stream",type=Path)
    for part in (train_parser,ev):
        part.add_argument("--scene",type=Path,default=ROOT/"model/scene.xml")
        part.add_argument("--parameters",type=Path,default=ROOT/"learning/parameters.json")
        part.add_argument("--out",type=Path,required=True);part.add_argument("--seconds",type=float,default=6.)
        part.add_argument("--speed",type=float,default=.08);part.add_argument("--quiet",action="store_true")
        part.add_argument("--cad-guard",action="store_true");part.add_argument("--residual-deg",type=float,default=.65)
        part.add_argument("--seed",type=int,default=7 if part is train_parser else 81)
    args=parser.parse_args();torch.set_num_threads(1)
    if args.action=="train":
        probe=make(args);check_env(probe,skip_render_check=True);probe.close();train(args)
    else:evaluate(args)


if __name__=="__main__":main()
