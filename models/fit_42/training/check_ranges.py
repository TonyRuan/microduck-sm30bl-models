"""Exercise the triangle guard with one joint at a time and combined poses. No floor."""
from pathlib import Path
import numpy as np
import json
from cad_guard import CadGuard
from collections import Counter
HERE=Path(__file__).resolve().parent
meta=json.loads((HERE/'model/parameters.json').read_text())
g=CadGuard()
L=np.array([meta['joints'][k]['joint_range_deg'] for k in g.joint_names])
def test(seq):
    count=0;binary=0;first=None;frequency=Counter()
    for q in seq:
        hits=g.contacts(np.radians(q))
        count+=1
        if not hits:continue
        binary+=1
        frequency.update(' + '.join(pair) for pair in hits)
        if first is None:first=dict(angles_deg=q.tolist(),pairs=hits)
    return dict(n=count,hits=binary,first=first,pairs=dict(frequency.most_common(12)))
rows={}
for i,k in enumerate(g.joint_names):
    a,b=L[i]
    rows[k]=test(np.eye(15)[i]*x for x in np.arange(a,b+.1,1.))
    print(k,rows[k]['hits'],rows[k]['n'],flush=True)
rng=np.random.default_rng(7860)
combined=test(rng.uniform(*L.T,size=(256,15)))
report=dict(order=g.joint_names,interval_deg=1,one_at_a_time=rows,
          single_samples=sum(r['n'] for r in rows.values()),single_hits=sum(r['hits'] for r in rows.values()),
          seed=7860,combined=combined,scope='Uniform in joint coordinates, independent of gravity and control. External moving pairs only. No continuous guarantee.')
print('combined',combined['hits'],combined['n'])
(HERE/'results/angle_checks.json').write_text(json.dumps(report,indent=2)+'\n')
