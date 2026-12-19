"""The narrow leg-pitch boxes follow each stand, without changing original files."""
from guard import CadGuard,TRAIN
from limits import D,sweep
import json,numpy as np
def box(f):
    q=json.loads((TRAIN/'model/walk_limits_deg.json').read_text())
    for s,sign in [('left',-1),('right',1)]:
        for j,w in [('hip_pitch',1),('knee',2),('ankle',1)]:
            k=s+'_'+j
            q[k]=(np.array(q[k])+sign*w*f).tolist()
    return q
if __name__=='__main__':
    g=CadGuard()
    out={}
    for f in [6,10,14]:
        label='stand'+str(f)
        print(label,flush=True)
        out[label]=sweep(g,box(f),512,714)
        (D/'shifted.json').write_text(json.dumps(out,indent=2)+'\n')
