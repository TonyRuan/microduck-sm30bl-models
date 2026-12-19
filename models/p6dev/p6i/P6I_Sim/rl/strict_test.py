"""The nominal controller should pass a walk but must not earn recovery reward by loading virtual stops."""
from duck_env import DuckEnv,ENTRIES
from gymnasium.utils.env_checker import check_env
from multiprocessing import Pool
import numpy as np,json
from pathlib import Path

def run(entry):
    env=DuckEnv(task=entry,knee_model="strict",seconds=8. if entry=="walk" else 18.5)
    env.reset(seed=617)
    for i in range(env.horizon):
        _,r,t,u,info=env.step(np.zeros(15,np.float32))
        assert np.isfinite(r) and info['knee_reaction_Nm']<1.e-9
        if t or u:break
    ans=dict(entry=entry,step=i+1,stand_after_fall=info['success'],knee_violation=info['knee_violation'],
             max_deg=info['knee_overrun_deg'],physical_contact_angle=info['knee_F01_limit_reached'],
             time=env.d.time,advance=info['forward_m'])
    if entry=="walk":assert u and info["forward_m"]>.2
    else:assert not info['success'] and info['knee_violation']
    env.close()
    return ans
if __name__=='__main__':
    for direct in [False,True]:
        env=DuckEnv(task='getup',randomize=True,reference=not direct)
        check_env(env,skip_render_check=True)
        env.close()
    with Pool(2) as p:rows=p.map(run,('walk',*ENTRIES))
    print(rows)
    Path(__file__).with_name('strict_test.json').write_text(json.dumps(rows,indent=2)+'\n')
