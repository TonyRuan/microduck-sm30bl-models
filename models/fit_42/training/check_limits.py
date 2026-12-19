"""Probe a walking-only termination region separately from the mechanical axis spans."""
from pathlib import Path
import numpy as np
import json
from cad_guard import CadGuard
from collections import Counter
HERE=Path(__file__).resolve().parent
limits=json.loads((HERE/'model/walk_limits_deg.json').read_text())
g=CadGuard()
L=np.array([limits[k] for k in g.joint_names])
rng=np.random.default_rng(714)
rows={}
for label,Q in [('interior',rng.uniform(*L.T,(512,15))),('corners',np.where(rng.integers(2,size=(512,15)),L[:,0],L[:,1]))]:
    hits=0;freq=Counter();first=None
    for q in Q:
        h=g.contacts(np.radians(q))
        if h:
            hits+=1;freq.update(' + '.join(pair) for pair in h)
            if first is None:first=dict(angles_deg=q.tolist(),pairs=h)
    rows[label]=dict(tested=len(Q),samples_with_overlap=hits,pairs=freq,first=first)
    print(label,hits,freq.most_common(4),flush=True)
(HERE/'results/walk_limits_check.json').write_text(json.dumps(dict(limits_deg=limits,seed=714,sample=rows),indent=2)+'\n')
