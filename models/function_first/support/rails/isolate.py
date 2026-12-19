from pathlib import Path
import sys,json,numpy as np
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from support import *
res=json.loads((HERE/'sweep.json').read_text())
g=audit.CadGuard()
i=g.names.index('trunk')
g.pairs=g.pairs[(g.pairs==i).any(axis=1)]
for j,k in enumerate(g.names):
 if k.split('/')[-1] in audit.files:
    q=k.replace('skin/','').replace('/','__')
    audit.replace(g,j,audit.files[k.split('/')[-1]],np.array(audit.parts[q]['matrix']))
audit.replace(g,i,audit.R/"fit_42/revisions/trunk.stl",np.eye(4))
out={}
for label in ('left_leg','right_leg','neck'):
    extra=[];missing=[];count=0
    old={}
    for key,a,hit in res[label]['hits']:
        q=np.zeros(15);q[g.joint_names.index(key)]=np.radians(a)
        prior=g.contacts(q)
        if set(tuple(sorted(t)) for t in prior)!=set(tuple(sorted(t)) for t in hit):extra.append([key,a,prior,hit])
        for l,r in hit:old.setdefault(r,[]).append(a)
        count+=1
    out[label]=dict(samples_with_hits=count,same_as_prior=(not extra),new_hits=extra,by_name=old)
    print(label,count,'changes',extra,old)
save(HERE/'prior.json',out)
