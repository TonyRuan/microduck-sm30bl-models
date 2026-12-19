"""Gymnasium contract and end-to-end nominal replay. No files written by default."""
from duck_env import DuckEnv,ENTRIES
from gymnasium.utils.env_checker import check_env
import numpy as np
from multiprocessing import Pool
import argparse,json

def rollout(name):
    env=DuckEnv(task=name,knee_model="replay",seconds=8 if name=="walk" else 18.5)
    obs,_=env.reset(seed=617)
    assert env.observation_space.contains(obs)
    zero=np.zeros(15,np.float32)
    total=peak=stop=neck=0.
    phases=[]
    for n in range(env.horizon):
        obs,r,term,trunc,info=env.step(zero)
        assert env.observation_space.contains(obs) and np.isfinite(r)
        total+=r
        peak=max(peak,info["head_N"])
        stop=max(stop,info["stop_Nm"])
        neck=max(neck,info["neck_stop_Nm"])
        if not phases or phases[-1]!=info["phase"]:phases.append(info["phase"])
        if term or trunc:break
    assert abs(env.d.time-.02*(n+1))<1e-8
    result=dict(entry=name,steps=n+1,reward=total,head_peak_N=peak,
                stop_Nm=stop,neck_stop_Nm=neck,secondary_contact=info["secondary_contact"],phases=phases)
    if name=="walk":
        result.update(pass_test=bool(trunc and info["forward_m"]>.20),forward_m=info["forward_m"])
    else:result.update(pass_test=info["success"])
    env.close()
    print(name,result['pass_test'],n+1,phases,flush=True)
    return result

def checks():
    out=[]
    for task,ref,randomize in [('walk',True,False),('getup',True,False),('getup',False,True)]:
        env=DuckEnv(task,reference=ref,randomize=randomize)
        check_env(env,skip_render_check=True)
        out.append(dict(task=task,reference=ref,randomize=randomize,passed=True))
        env.close()
    env=DuckEnv("getup",randomize=True,seconds=.08)
    env.action_space.seed(71)
    actions=[env.action_space.sample() for _ in range(4)]
    trace=[]
    for i in range(2):
        obs,info=env.reset(seed=129,options=dict(entry='left'))
        batch=[obs]
        for a in actions:
            obs,r,term,trunc,_=env.step(a)
            batch.append(np.r_[obs,r])
        assert trunc and not term
        trace.append(np.concatenate(batch))
    assert np.array_equal(*trace)
    print('Gymnasium checks and deterministic randomized replay passed',flush=True)
    return out

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('--jobs',type=int,default=2)
    p.add_argument('--out')
    p.add_argument('--seat',action='store_true',help=argparse.SUPPRESS)
    p.add_argument('--checks-only',action='store_true')
    args=p.parse_args()
    tested=checks()
    rows=[]
    if not args.checks_only:
        with Pool(args.jobs)as pool:rows=pool.map(rollout,('walk',*ENTRIES),chunksize=1)
    if args.out:
        with open(args.out,'w')as f:json.dump(dict(checker=tested,nominal=rows),f,indent=2)
    if not all(y['pass_test'] for y in rows):raise SystemExit('Some nominal reference rollouts failed')
