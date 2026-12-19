from pathlib import Path
import numpy as np,trimesh as tm,sys,math,itertools,json
D=Path(__file__).resolve().parent
P=D.parent/'P6'
sys.path.insert(0,str(P/'geom'))
from cadcheck import Guard, dump, fcl, Rotation
g=Guard(P/'simulation/balance.xml',exact=True)
def mesh(n):
 a,j,v,f=g.raw[g.names.index(n)]
 return tm.Trimesh(v,f)
if __name__=='__main__':
 for n,j,v,f in g.raw:
  if j in [0,6] and ('neck' in n or j==6 or n in ['trunk','body_L','body_R','electronics','battery']):
   print(n,j,np.round(v.min(0),1),np.round(v.max(0),1))
   if 'heads' in n:
    for m in mesh(n).split():print(' ',np.round(m.centroid,2),np.round(m.extents,2))
 print(g.anchors[:12]);print(g.axes[:12])
