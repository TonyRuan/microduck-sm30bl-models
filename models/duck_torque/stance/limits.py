"""Probe the original walking ranges extended in leg pitch only. No RL limit changes."""
import json,numpy as np
from pathlib import Path
from collections import Counter
from guard import CadGuard,TRAIN
D=Path(__file__).resolve().parent

def extend(h,k,a):
    p=json.loads((TRAIN/'model/walk_limits_deg.json').read_text())
    for j,v in [('hip_pitch',h),('knee',k),('ankle',a)]:
        p['left_'+j][0]+=v
        p['right_'+j][1]-=v
    return p
def sweep(guard,box,n,seed):
    rng=np.random.default_rng(seed)
    L=np.array([box[k] for k in guard.joint_names])
    stats={}
    for tag,q in [('random',rng.uniform(*L.T,(n,15))),('corners',np.where(rng.integers(2,size=(n,15)),L[:,0],L[:,1]))]:
        first=None;count=0;pairs=Counter()
        for a in q:
            issues=guard.contacts(np.deg2rad(a))
            if issues:
                if first is None:first=dict(q_deg=a.tolist(),pairs=issues)
                count+=1;pairs.update([' + '.join(z) for z in issues])
        stats[tag]=dict(count=n,hit_poses=count,issues=pairs,first=first)
        print(tag,n,count,pairs.most_common(3),flush=True)
    return dict(box_deg=box,seed=seed,stats=stats)
if __name__=='__main__':
    guard=CadGuard()
    results={}
    for desc,offset in [('extended',(-10,-20,-10)),('medium',(-6,-12,-6))]:
        print(desc,offset,flush=True)
        r=sweep(guard,extend(*offset),512,714)
        results[desc]=r
        (D/'limits.json').write_text(json.dumps(results,indent=2)+'\n')
        if all(s['hit_poses']==0 for s in r['stats'].values()):break
