"""Retain 15 complete servo packages at uniformly relocated centers, no custom links.

Test two hypotheses: center spacing scaled in all directions, or scaled only
along the side-view XZ plane while side clearances along Y remain unchanged.
All surviving heads assume the same fastener stack. No cosmetic mesh included.
"""
from pathlib import Path
import sys,json,itertools
sys.dont_write_bytecode=True
import numpy as np
import fcl
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parents[1]/'print/audit'))
from penetration import BooleanStation,OUT,read

st=BooleanStation()
layout=read(OUT/'frame/placement.json')
joints=layout['joints']
labels=st.names
centers={k:np.array(v['center']) for k,v in joints.items()}
ids={k:np.array([i for i,name in enumerate(labels) if name.startswith(k+'/')]) for k in joints}
for i in np.concatenate(list(ids.values())):
    mesh=st.mesh(i);st.low[i],st.high[i]=mesh.bounds

def check(a,b,d):
    A=ids[a];B=ids[b]
    possible=np.all(np.minimum(st.high[A,None,:]+d,st.high[B])-np.maximum(st.low[A,None,:]+d,st.low[B])>.00003,axis=2)
    hits=[]
    for u,v in zip(*np.where(possible)):
        i,j=A[u],B[v]
        obj=st.solids[i];obj.setTranslation(d)
        hit=fcl.collide(obj,st.solids[j],fcl.CollisionRequest(),fcl.CollisionResult())
        obj.setTranslation(np.zeros(3))
        if not hit:continue
        vol=(st.body(i).translate(d)^st.body(j)).volume()
        if vol>1e-4:hits.append(dict(pair=[labels[i],labels[j]],volume_mm3=round(vol,6)))
    return sorted(hits,key=lambda r:-r['volume_mm3'])
def evaluate(scale,mode):
    factors=np.array([1,1 if mode=='XYZ' else 0,1])
    pairs=[]
    for a,b in itertools.combinations(joints,2):
        d=(centers[b]-centers[a])*factors*(1.-scale)
        contacts=check(a,b,d)
        if contacts:pairs.append(dict(joints=[a,b],contacts=contacts))
    outcomes=dict(mode=mode,scale=scale,hit_joint_pairs=len(pairs),hit_part_pairs=sum(len(p['contacts']) for p in pairs),pairs=pairs)
    print(mode,scale,len(pairs),[p['joints'] for p in pairs],flush=True)
    return outcomes
if __name__=='__main__':
    results=[evaluate(s,mode) for mode in ['XYZ','XZ'] for s in [1.,.99,.98,.97,.96,.95,.90,.85]]
    (HERE/'proportions.json').write_text(json.dumps(results,indent=2)+'\n')
