import numpy as np,sys,json
from pathlib import Path
from collections import Counter
P=Path(__file__).resolve().parents[2]/'p4dev/MicroDuck_SM30BL_P4'
sys.path.insert(0,str(P/'geom'))
from cadcheck import Guard
g=Guard()
for f in sys.argv[1:]:
 q=np.load(f)
 c=Counter();ix={}
 for i,u in enumerate(q[::10]):
  for p in g.contacts(u):
   c[p]+=1;ix.setdefault(p,[]).append(i)
 for p,n in c.most_common():print(n,min(ix[p]),max(ix[p]),p,flush=True)
 print(f,'contacts',sum(c.values()),flush=True)
