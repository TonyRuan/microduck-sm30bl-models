from pathlib import Path
import sys
K=Path('P6')
sys.path.insert(0,'P6/geom')
from cadcheck import *
g=Guard(K/'simulation/balance.xml')
print('anchor', g.anchors[5],g.axes[5])
for a,i,v,f in g.raw:
 if i in [0,6] and (i==6 or 'neck_'in a or '/'not in a):
  print(a,i,np.round(v.min(0),1),np.round(v.max(0),1))
