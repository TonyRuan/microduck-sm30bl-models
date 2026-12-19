"""Identify straight lateral assembly obstructions at four SM30BL shell mounts."""
from pathlib import Path
import sys, json
import numpy as np
HERE=Path(__file__).resolve().parent
AUDIT=HERE.parents[1]/'print/audit'
sys.path.insert(0,str(AUDIT))
from penetration import BooleanStation,read
from join import gather
from open_heads import pin,solid,as_mesh,REVISIONS,MODEL,ports
from bolt_access import OUT
from verify import transform_for
import manifold3d as md
import trimesh

def case(seq):
    return next(k for k in read(AUDIT/'joint_translation.json') if k['seq']==seq)

def direction(seq,x=.01,z=.01):
    sign=1 if seq in [32,36] else -1
    return np.array([x,sign,z])

if __name__=='__main__':
 st=BooleanStation()
 for seq in [32,33,35,36]:
    row=case(seq)
    row['direction']=direction(seq).tolist()
    q=gather(st,row['moving'])[0]
    print('seq',seq,st.names[q],st.low[q],st.high[q],flush=True)
    for step in [.2,1.,3.,6.,10.,15.,22.,32.,44.,56.,65.,75.]:
        hits=st.inspect(row,step)
        if hits:
            print(step,round(sum(t['mm3'] for t in hits),1),[(k['b'],round(k['mm3'],2),np.round(k['bbox_mm'],2).tolist()) for k in hits[:3]],flush=True)
