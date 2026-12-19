"""Independently integrate exported actions, test timestamp alignment, termination and reset."""
from pathlib import Path
import json
import sys
import numpy as np
import mujoco as mj
from stable_baselines3 import PPO

HERE=Path(__file__).resolve().parent
root=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(root))
from control.rl.env import MicroDuckWalkEnv
from verify_walk import replay
from tempfile import TemporaryDirectory

output={}
trained=HERE/'results/trained'; orig=root/'control/rl/pretrained'
for key,policy,controls,random,seed in (
    ('retained',orig/'policy.zip',HERE/'results/retained.npz',False,81),
    ('seed401',trained/'policy.zip',trained/'seed401.npz',True,401)):
    env=MicroDuckWalkEnv(seconds=20.,randomize=random)
    actor=PPO.load(policy,device='cpu')
    with np.load(controls) as stream:
        initial=stream['initial_horizontal_velocity_m_s'].copy()
        cmd=stream['ctrl'].copy()
    with TemporaryDirectory() as tmp:
        out=Path(tmp)/'sample'
        metrics=replay(root/'model/scene.xml',controls,out)
        with np.load(out.with_suffix('.npz')) as trace:
            samples={k:trace[k][env.substeps::env.substeps].copy() for k in ('loads','qpos','clear','com')}
    obs,_=env.reset(seed=seed)
    errors=dict(qpos=0.,load_N=0.,clearance_m=0.,commands=0.)
    assert np.array_equal(env.data.qvel[:2],initial)
    assert len(cmd)==len(samples['qpos'])
    for k,expected in enumerate(cmd):
        obs,r,stop,trunc,info=env.step(actor.predict(obs,deterministic=True)[0])
        for label,x,y in [('qpos',samples['qpos'][k],env.data.qpos),
                          ('load_N',samples['loads'][k],info['loads_n']),
                          ('clearance_m',samples['clear'][k],info['clearance_m']),
                          ('commands',expected,env.data.ctrl)]:
            errors[label]=max(errors[label],float(np.max(np.abs(x-y))))
        assert (stop or trunc)==(k==len(cmd)-1)
    output[key]=dict(ticks=len(cmd),reason=info['reason'],initial_vxy=initial.tolist(),
                     max_abs_error=errors,forward_m=metrics['com_delta_xyz_m'][0])
    assert max(errors.values())<1e-8
    env.close()
env=MicroDuckWalkEnv(seconds=3.,speed=0.,randomize=False)
obs,info=env.reset(seed=402)
while True:
    obs,r,stop,trunc,info=env.step(np.zeros(15))
    if stop or trunc:break
assert trunc and np.linalg.norm(info['displacement_m'])<.001
output['stand_zero_speed']=dict(seconds=info['time_s'],drift_mm=(info['displacement_m']*1000).tolist(),reason=info['reason'])
env.close()
env=MicroDuckWalkEnv(seconds=3.,cad_guard=True,randomize=False)
env.reset(seed=403)
tested=False
ref=env.model.key_qpos[env.key].copy()
for s in (-1.,1.):
    env.reset(seed=403)
    env.data.qpos[env.qa]=np.where(s>0,env.ref.upper,env.ref.lower)
    mj.mj_forward(env.model,env.data)
    _,_,stop,trunc,info=env.step(np.zeros(15))
    if info['reason']=='cad_contact' and stop and not trunc:
        output['synthetic_charge']=dict(reason=info['reason'],sample_pairs=info['cad_hits'][:3],fields_tested='Extreme joint-limit pose, not a walking sample')
        tested=True
        break
assert tested
env.close()
print(json.dumps(output))
(HERE/'results/patched_tests.json').write_text(json.dumps(output,indent=2)+'\n')
