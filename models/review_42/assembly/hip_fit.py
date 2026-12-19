"""Hip fit diagnostic. All distances mm. No edits to meshes."""
from pathlib import Path
import sys,json
import numpy as np
BASE=Path(__file__).resolve().parent
sys.path.insert(0,str(BASE.parent/'print/audit'))
from penetration import BooleanStation
from join import clashes,gather,HERE
from bolt_access import ports,read
from routes import directions
from scipy.spatial.transform import Rotation
import fcl

def test(st):
    trials=read(HERE/'routes.json')
    records=[]
    for seq in (16,17,18,19,25,26,27,28):
        t=next(k for k in trials if k['seq']==seq)
        a,b=t['blocked']['pair']
        n=np.array(t['direction'])
        joint=b.split('/')[0]
        target=joint+('/F01_fixed_saddle' if 'F01' in b else '/F02_moving_fork')
        A=np.array([st.names.index(a)])
        for name in dict.fromkeys([target,b,joint]):
            B=np.array([st.names.index(name)]) if '/' in name else gather(st,[name])
            probes=list(directions(n))
            scores=[]
            for d in probes:
                step=0
                for step in [.05,.1,.25,.5,1.,2.,4.,8.,12.,16.,24.,32.,48.,64.,90.]:
                    if clashes(st,A,B,d*step):break
                else: step=999.
                scores.append(step)
            row=dict(seq=seq,bridge=a,against=name,directions=len(probes),pass_1mm=sum(k>1. for k in scores),first_hit_best_mm=max(scores),best_direction=probes[np.argmax(scores)].tolist())
            print(row,flush=True)
            records.append(row)
    (BASE/'hip_fit.json').write_text(json.dumps(records,indent=2)+'\n')
if __name__=='__main__':test(BooleanStation())
