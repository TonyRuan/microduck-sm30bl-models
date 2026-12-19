"""Repeat the original held-out balance trials with the revised geometry and inertia."""
from pathlib import Path
import json
import shutil
import sys
import tempfile

import numpy as np
from stable_baselines3 import PPO

HERE=Path(__file__).resolve().parent
SIM=HERE.parents[1]/'simulation'
sys.path.insert(0,str(SIM))
from training.env import MicroDuckEnv
from cad_guard import CadGuard
from patch import HipCadGuard,apply_to_model


def run(model_dir,guard,policy,seeds,comparison=None):
    env=MicroDuckEnv(model_path=model_dir/'scene.xml',task='balance',perturbations=True)
    env.guard=guard
    env.guard_order=[env.joint_names.index(j) for j in guard.joint_names]
    results=[]
    for seed in seeds:
        obs,info=env.reset(seed=seed)
        legacy_counter=0
        while True:
            obs,_,t,tr,info=env.step(policy.predict(obs,deterministic=True)[0])
            q=env.data.qpos[env.qadr][env.guard_order]
            if comparison:
                legacy_counter+=bool(comparison.contacts(q))
            if t or tr:
                results.append({'seed':seed,'sim_seconds':float(env.data.time),
                                'reason':info['termination_reason'],'pairs':info['cad_contact_pairs'],
                                'terminal_yaw_deg':{side:float(np.rad2deg(q[guard.joint_names.index(f'{side}_hip_yaw')])) for side in ('left','right')},
                                'old_guard_flags_on_new_path':legacy_counter})
                break
    env.close()
    return results


def main():
    policy=PPO.load(SIM/'training/pretrained/balance.zip',device='cpu')
    with tempfile.TemporaryDirectory() as temporary:
        model_dir=Path(temporary)/'model'
        shutil.copytree(SIM/'model',model_dir)
        apply_to_model(model_dir)
        result={'baseline':run(SIM/'model',CadGuard(),policy,[93]),
                'revised':run(model_dir,HipCadGuard(),policy,[91,92,93],CadGuard())}
    (HERE/'balance_replay.json').write_text(json.dumps(result,indent=2)+'\n')
    print(result,flush=True)


if __name__=='__main__':
    main()
