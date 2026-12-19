"""Independently sweep same-module internal pairs omitted by the walking package's coarse grouping."""
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parent
SCENE = ROOT.parents[1] / 'compact_small' / 'walking'
sys.path.insert(0,str(SCENE))
from cad_guard import CadGuard

guard = CadGuard()
cfg = json.loads((SCENE/'cad_guard/geometry.json').read_text())
parts=cfg['components']
guard.pairs=np.asarray([(i,j) for i,a in enumerate(parts) for j,b in enumerate(parts)
                        if j>i and a['module'] is not None and a['module']==b['module']
                        and a['motion']!=b['motion']],dtype=int)
model=mj.MjModel.from_xml_path(str(SCENE/'model/scene.xml'))
limits=np.degrees(np.vstack([model.jnt_range[model.joint(n).id] for n in guard.joint_names]))
hits={}
for i in range(-173,174):
    joint_angles=np.clip(np.full(15,i*.5),limits[:,0],limits[:,1])
    for a,b in guard.contacts(np.radians(joint_angles)):
        joint=a.split('/')[0]
        angle=float(joint_angles[guard.joint_names.index(joint)])
        hits.setdefault(a+' / '+b,set()).add(angle)
summary={k:dict(min_deg=min(v),max_deg=max(v),samples_with_hits=len(v),includes_zero=0. in v) for k,v in hits.items()}
print('Pairs',len(guard.pairs),'intersections',len(hits),flush=True)
print(list(summary.items())[:8])
(ROOT/'results/internal_pairs.json').write_text(json.dumps(dict(pair_count=len(guard.pairs),increment_deg=.5,limits_deg=dict(zip(guard.joint_names,limits.tolist())),hits=summary),indent=2)+'\n')
