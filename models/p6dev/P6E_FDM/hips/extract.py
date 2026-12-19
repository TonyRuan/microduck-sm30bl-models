"""Optional regeneration of the compact P5 validation reference set."""
import sys
from build import *
p5=Path(sys.argv[1]) if len(sys.argv)>1 else root.parents[1]/'p5dev/MicroDuck_P5';sys.path.insert(0,str(p5/'geom'))
from cadcheck import Guard
g=Guard(p5/'simulation/balance.xml',exact=True)
out={}
for side,j in [('left',2),('right',12)]:
 c=g.anchors[j]
 assert np.max(abs(c[[0,2]]-center[[0,2]]))<1e-6
 assert np.allclose(g.axes[j],[0,1 if j==2 else -1,0])
 for k,node,v,f in g.raw:
  if k==side+'_roll_pitch':
   a=load_stock(k)
   assert cKDTree(v).query(a.vertices)[0].max()<1e-6
  if node==j+1:
   m=tm.Trimesh(v,f)
   print(k,node,m.bounds.round(2).tolist())
   out[k+'_v']=np.asarray(m.vertices)
   out[k+'_f']=np.asarray(m.faces,dtype='i4')
out['source_sig']=g.surface_sig
np.savez_compressed(root/'stock/targets.npz',**out)
