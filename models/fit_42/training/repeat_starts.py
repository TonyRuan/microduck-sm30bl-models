"""Independent 1 ms evaluation of each perturbed start. Store summaries only."""
import tempfile,json,sys,subprocess
from pathlib import Path
import numpy as np
from verify_walk import replay
root=Path(__file__).resolve().parent
cases=json.loads((root/'results/starts/evaluation.json').read_text())['controllers']['ppo']
results=[]
with tempfile.TemporaryDirectory() as td:
    folder=Path(td)
    for row in cases:
        seed=row['seed']
        p=folder/'commands.npz'
        subprocess.run([sys.executable,'-m','control.rl.ppo','evaluate','--episodes','1','--controllers','ppo','--seed',str(seed),'--seconds','20','--policy','runs/pilot/policy.zip','--out',td,'--save-stream',str(p)],cwd=root,check=True)
        r=replay(root/'model/scene.xml',p,folder/'check',100)
        assert np.allclose(r['com_delta_xyz_m'],row['displacement_m'],atol=1e-6)
        results.append(dict(seed=seed,**{k:v for k,v in r.items() if k!='events'}))
        print(seed,r['counts'],r['alternating_forward_transitions'],r['CAD']['with_overlap'],flush=True)
(root/'results/starts/replay.json').write_text(json.dumps(results,indent=2)+'\n')
