"""Check all pilot file signatures and independently run one guarded policy episode prefix."""
import hashlib,json
from pathlib import Path
import numpy as np
import mujoco as mj
from stable_baselines3 import PPO
from control.rl.env import MicroDuckWalkEnv
ROOT=Path(__file__).resolve().parent
def read(p):return json.loads((ROOT/p).read_text())
def digest(p):return hashlib.sha256((ROOT/p).read_bytes()).hexdigest()
meta=read('model/parameters.json')
guard=read('cad_guard/geometry.json')
verify=read('results/verified.json')
trajectory=read('results/verified_full_cad.json')
run=read('runs/pilot/training.json')
assert run['robot_sha256']==verify['model_sha256']==digest('model/robot.xml')
assert run['scene_sha256']==digest('model/scene.xml')
assert run['walk_limits_sha256']==digest('model/walk_limits_deg.json')
assert run['teacher_sha256']==digest('learning/parameters.json')
assert run['policy_sha256']==digest('runs/pilot/policy.zip')
for f in ['results/starts/evaluation.json','results/guard/evaluation.json','runs/pilot/test/evaluation.json','results/sensitivity.json','results/sensitivity20.json']:
    assert read(f)['policy_sha256']==run['policy_sha256'],f
assert verify['command_sha256']==digest('runs/pilot/commands.npz')
assert trajectory['trace_sha256']==digest('results/verified.npz')
assert trajectory['triangles_sha256']==digest('cad_guard/triangles.npz')
assert not trajectory['samples_with_overlap']
assert guard['reviewed_assets']==meta['reviewed_assets']
for part,h in guard['reviewed_assets'].items():
    assert h==digest('model/assets/'+part+'.stl'),part
assert len(guard['components'])==281
for part,h in meta['assembly_level_proxies'].items():
    assert digest('model/assets/'+part+'.stl')==h,part
assert len(read('results/starts/replay.json'))==5
for entry in read('results/starts/replay.json'):
    assert entry['model_sha256']==run['robot_sha256'] and entry['first_fall_s'] is None
for seed,entry in read('results/training_seeds.json').items():
    assert entry['training.json']['robot_sha256']==run['robot_sha256']
    assert entry['training.json']['policy_sha256']==entry['test/evaluation.json']['policy_sha256']
commands=np.load(ROOT/'runs/pilot/commands.npz')['ctrl']
assert np.array_equal(commands,np.load(ROOT/'results/guard/control.npz')['ctrl'])
q=np.load(ROOT/'results/verified.npz')['qpos']
assert len(q)==trajectory['samples']==len(commands)*20+1
table=read('model/mass_table.json')
env=MicroDuckWalkEnv(cad_guard=True,randomize=False,seconds=20.)
model=env.model
assert abs(model.body_mass.sum()-sum(it['mass_g'] for it in table)*.001)<1e-8
assert sum(it['sliced'] for it in table)==86
assert model.nu==15 and model.nq==22 and model.nv==21
assert np.all(model.body_inertia[1:]>0)
assert not model.neq and np.all(model.body_mocapid<0)
actor=PPO.load(ROOT/'runs/pilot/policy.zip',device='cpu')
obs,info=env.reset(seed=81)
assert np.max(abs(env.com-meta['keyframe']['expected_com_world_m']))<1e-6
for i in range(55):
    obs,rew,end,timeout,info=env.step(actor.predict(obs,deterministic=True)[0])
    assert not end and not timeout and not info['cad_hits']
    if np.max(abs(commands[i]-env.data.ctrl))>1e-5 or np.max(abs(q[(i+1)*20]-env.data.qpos))>1e-4:
        raise RuntimeError('Local numerical trajectory differs. Compare dependencies and solver before reusing the trace.')
print('Pilot hashes agree. Reproduced the first 55 guarded commands and states.')
env.close()
