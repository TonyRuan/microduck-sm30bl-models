"""Exercise Gymnasium through sampled, nonzero actions without training a policy."""
from duck_env import Duck,D,np,json
from multiprocessing import Pool

def run(x):
    degrees,seed=x
    env=Duck(duration=5.)
    obs,_=env.reset(seed=seed)
    rng=np.random.default_rng(seed)
    rewards=[]
    assert obs.shape==(56,) and env.action_space.shape==(15,)
    for i in range(env.horizon):
        a=rng.uniform(-degrees/2,degrees/2,15).astype(np.float32)
        obs,r,done,truncated,info=env.step(a)
        assert env.observation_space.contains(obs) and np.all(np.isfinite(obs)) and np.isfinite(r) and not env.d.warning.number.any()
        rewards.append(r)
        if done or truncated:break
    env.close()
    return dict(seed=seed,uniform_deg=degrees,frames=len(rewards),terminated=done,truncated=truncated,dx=float(info['dx_m']),reward=sum(rewards))

if __name__=='__main__':
    with Pool(4) as p:
        rows=p.map(run,[(s,i)for s in (.05,.25,1.,2.)for i in range(8)])
    for s in sorted({a['uniform_deg'] for a in rows}):
        ok=sum(not a['terminated'] for a in rows if a['uniform_deg']==s)
        print(s,ok,'/8')
    (D.parent/'checks/residual.json').write_text(json.dumps(rows,indent=2,allow_nan=False)+'\n')
