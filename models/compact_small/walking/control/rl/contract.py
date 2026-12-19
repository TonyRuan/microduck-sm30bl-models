"""Check teacher equivalence, training API, seeded resets and physical action limits."""
import argparse
from pathlib import Path
import gymnasium
from gymnasium.utils.env_checker import check_env
import mujoco as mj
import numpy as np
from stable_baselines3.common.env_checker import check_env as sb3_check
from .env import MicroDuckWalkEnv
from .ppo import configuration, dump


def verify(path):
    env=MicroDuckWalkEnv(randomize=False)
    check_env(env,skip_render_check=True)
    sb3_check(env,skip_render_check=True)
    registered=gymnasium.make("MicroDuckResidualWalk-v0",seconds=.1)
    assert registered.reset(seed=125)[0].shape==(80,)
    registered.close()
    model=env.model
    independent=mj.MjData(model)
    mj.mj_resetDataKeyframe(model,independent,model.key("stand").id)
    mj.mj_forward(model,independent)
    from learning.policy import WavePolicy
    teacher=WavePolicy(model,env.parameters);teacher.reset(independent)
    env.reset(seed=125)
    max_cmd=max_state=0.
    for _ in range(140):
        cmd=teacher.act(independent)
        independent.ctrl[:]=cmd
        mj.mj_step(model,independent,nstep=env.substeps)
        _,_,te,tr,_=env.step(np.zeros(15))
        if te or tr:raise RuntimeError("Teacher trial terminated early")
        max_state=max(max_state,float(np.abs(independent.qpos-env.data.qpos).max()))
        max_cmd=max(max_cmd,float(np.abs(cmd-env.data.ctrl).max()))
    if max_cmd>1e-7 or max_state>1e-7:
        raise AssertionError(("Teacher vs zero action disagreement",max_cmd,max_state))
    rand=np.random.default_rng(82)
    actions=rand.uniform(-1,1,(50,15))
    replays=[]
    peak_rate=peak_tau=0.
    guard=MicroDuckWalkEnv(cad_guard=True,randomize=True)
    try:
        for _ in range(2):
            obs,_=guard.reset(seed=77)
            seq=[obs]
            for action in actions:
                last=guard.data.ctrl.copy()
                obs,_,te,tr,info=guard.step(action)
                seq.append(obs)
                peak_rate=max(peak_rate,float(np.max(np.abs(guard.data.ctrl-last)))/guard.dt)
                peak_tau=max(peak_tau,info["peak_torque_nm"])
                if te or tr:break
            replays.append(np.array(seq))
        if not np.array_equal(*replays):raise AssertionError("Identical seeds produced different guarded states")
        if peak_rate>np.radians(120.000001) or peak_tau>np.max(model.actuator_forcerange[:,1])+1e-8:
            raise AssertionError(("Actuator limits",peak_rate,peak_tau))
        report=configuration(env)
        report.update(gym_checked=True,sb3_checked=True,zero_residual_teacher_steps=140,
                      teacher_cmd_max_err_rad=max_cmd,teacher_floating_qpos_max_err=max_state,
                      checked_seeded_guarded_observations=len(replays[0]),
                      seeded_trajectory_error=0.,max_target_speed_deg_s=float(np.degrees(peak_rate)),
                      max_sampled_torque_nm=peak_tau)
        dump(path,report)
        print("Contract passed",len(replays[0]),"guarded control observations")
    finally:
        env.close();guard.close()


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--out",type=Path,required=True)
    verify(p.parse_args().out)
