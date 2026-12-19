from engine import *
sys.path.insert(0,str(D.parent))
import place
from scipy.spatial.transform import Rotation
def setup():
 a=Part(keys[2]);gm=place.setup({keys[2]:D/'cad'/f'{keys[2]}.stl'})
 k=gm.names.index('head_roll/'+keys[2]);j=gm.names.index('head_yaw_roll')
 vv=place.stl(D/'cad'/f'{keys[2]}.stl')[0];q=gm.raw[k][2]
 T,_,e=tm.registration.procrustes(q,vv,scale=False,reflection=False)
 assert e<.0001
 b=solid(tm.Trimesh(*gm.raw[j][2:]).apply_transform(T))
 return a,b,gm,k,j,T
if __name__=='__main__':
 a,b,g,k,j,T=setup()
 print(g.node[k],g.node[j],T)
 for n,o in [('stock',solid(a.stock)),('old',solid(a.old)),('trial',solid(tm.load(D/'cad'/f'{keys[2]}.stl')))]:
  print(n,[(round(p.volume(),4),np.array(p.bounding_box()).round(3)) for p in (o^b).decompose() if p.volume()>1e-4][:12])
