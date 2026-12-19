"""Run all eight 15-axis MJCF variants using one reference controller. No actuator I/O."""
import json
from pathlib import Path
import numpy as np
from duck_env import Duck
base=Path(__file__).parent
summary=json.loads((base.parent/'tests/walk.json').read_text())
for tag in ('full','knee','skid','reducer','direct','all15','rockdirect','rocker'):
    env=Duck(tag)
    obs,_=env.reset(seed=42)
    for i in range(1000):
        obs,rew,done,end,info=env.step(np.zeros(15))
        assert np.all(np.isfinite(obs)) and not done, (tag,i)
    assert end
    dx=info['dx_m']
    nominal=next(s for s in summary if s['model']==tag and s['lag_ms']==0 and s['ratio']==1)
    # compare final sample (kinematics before last 1 ms integration vs published roll-up).
    assert abs(dx-nominal['dx_m'])<.002,(tag,dx,nominal['dx_m'])
    print(tag,round(env.m.body_mass.sum(),5),'kg',round(dx,4),'m')
