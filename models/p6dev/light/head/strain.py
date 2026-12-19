from build import *
from shapely import Polygon,contains_xy
def inclusions(c,pts):
 b=np.array(c.bounding_box()).reshape(2,3)
 axis=np.argmax(np.abs(np.asarray(mesh(c).facets_normal)[np.argmax(mesh(c).facets_area)]))
 # For a simple prism choose its extrusion axis through the orientation of nonparallel normals.
 ns=mesh(c).face_normals
 axis=np.argmin(np.sum((np.abs(ns)>.001)&(np.abs(ns)<.999),axis=0))
 poly=mesh(c).vertices[:,[i for i in range(3)if i!=axis]]
 poly=Polygon(poly[ConvexHull(poly).vertices])
 return ((pts>b[0])&(pts<b[1])).all(axis=1)&contains_xy(poly,*np.delete(pts,axis,axis=1).T)
def analyze(s,dx):
 p=D.parent/'struct'/f'strain_{s}_{dx}.npz'
 npz=np.load(p);v=npz['v'];e=npz['e']
 W=windows(s)
 acc=np.zeros(e.shape[1])
 for k,c in W.items():
  use=inclusions(c,v)
  data=e[use].sum(0)*100.
  acc+=data
  print(s,k,int(use.sum()*dx**3),data.round(3))
 print('overall',acc.round(2))
if __name__=='__main__':
 for dx in [1.5,1.,.9]:
  for s in 'LR':
   if (D.parent/'struct'/f'strain_{s}_{dx}.npz').exists():analyze(s,dx)
