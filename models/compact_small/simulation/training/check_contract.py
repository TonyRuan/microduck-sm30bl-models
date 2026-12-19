"""Recheck seeded transitions, action bounds, CAD termination and checkpoint reload."""
import argparse
import json
from pathlib import Path

from gymnasium.utils.env_checker import check_env
import mujoco
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env as check_sb3

from .env import MicroDuckEnv
from .ppo import environment_info, write_json


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,default=Path("runs/contract.json"))
    parser.add_argument("--policy",type=Path,default=Path(__file__).parent/"pretrained"/"balance.zip")
    args=parser.parse_args()
    env=MicroDuckEnv(task="balance")
    check_env(env,skip_render_check=True)
    check_sb3(env,warn=True,skip_render_check=True)
    obs,info=env.reset(seed=31)
    assert env.observation_space.contains(obs)
    random_actions=np.random.default_rng(91).uniform(-1,1,size=(32,15))
    trajectories=[]
    for _ in range(2):
        env.reset(seed=31)
        frames=[]
        for action in random_actions:
            old=env.target.copy()
            obs,reward,terminated,truncated,info=env.step(action)
            assert np.max(np.abs(env.target-old))<=env.dt*env.max_target_rate+1e-9
            assert np.all(env.target>=env.ctrl_low-1e-9) and np.all(env.target<=env.ctrl_high+1e-9)
            assert (env.data.actuator_force>=env.model.actuator_forcerange[:,0]-1e-8).all()
            assert (env.data.actuator_force<=env.model.actuator_forcerange[:,1]+1e-8).all()
            assert env.observation_space.contains(obs)
            frames.append(np.r_[obs,reward])
            if terminated or truncated:break
        trajectories.append(np.array(frames))
    np.testing.assert_array_equal(*trajectories)
    result=environment_info(env)
    result.update(gymnasium_env_check=True,sb3_env_check=True,repeated_seed_max_abs_error=0.,
                  actuator_torque_and_slew_steps=len(frames))
    env.close()
    guard_env=MicroDuckEnv(cad_guard=True,perturbations=False)
    guard_env.reset(seed=31)
    refs=json.loads((Path(__file__).resolve().parents[1]/"checks/cad_reference.json").read_text())
    assert list(guard_env.joint_names)==refs["joint_order"]
    found=None
    # Force a known high-excursion initial posture to exercise the environment's
    # actual post-integration termination branch; training always resets at stand.
    for row in refs["combined"]["12"]:
        if not row["cad_pairs"]:continue
        guard_env.reset(seed=31)
        guard_env.data.qpos[guard_env.qadr]=np.deg2rad(row["q_deg"])
        mujoco.mj_forward(guard_env.model,guard_env.data)
        obs,reward,terminated,truncated,info=guard_env.step(np.zeros(15))
        if terminated and info["termination_reason"]=="cad_contact":
            assert info["cad_contact_pairs"] and not truncated
            found=info["cad_contact_pairs"]
            break
    assert found is not None
    result["guard_positive_termination_after_step"]=found
    obs,_=guard_env.reset(seed=31)
    policy=PPO.load(args.policy,device="cpu")
    action,_=policy.predict(obs,deterministic=True)
    assert guard_env.action_space.contains(action)
    obs,reward,end,_,_=guard_env.step(action)
    assert np.isfinite(reward) and not end and guard_env.observation_space.contains(obs)
    guard_env.close()
    result["policy_reload_first_step"]=True
    write_json(args.output,result)
    print(json.dumps(result,indent=2))


if __name__=="__main__":
    main()
