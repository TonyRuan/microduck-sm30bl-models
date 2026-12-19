from stop import *
from scipy.spatial import ConvexHull,cKDTree
import json,hashlib
def shape(m):
 return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
def mesh(b):
 a=b.to_mesh64();return tm.Trimesh(vertices=a.vert_properties[:,:3],faces=a.tri_verts)
def pad(key):
 a=config[key][0];r=Rotation.from_euler('y',-a,degrees=True).as_matrix()
 z0=.45 if key=='neck_front' else -.50
 foot=np.array([[10.01,0.,-20.30],[10.01,0.,-23.00],[11.6,0.,-23.0]])@r.T
 top=[[20.15,0.,z0+.25],[22.95,0.,z0+.25],[24.3,0.,z0-.7],[20.15,0.,-1.5]]
 pts=np.vstack([foot,top])
 p=np.vstack([pts+[0.,y,0.] for y in [-11.,3.]])
 return md.Manifold.hull_points(p)
def oriented(m,d):
 return m.copy().apply_transform(tm.transformations.rotation_matrix(np.radians(d),[0,1,0]))
def check(k):
 a=mesh(pad(k));c=local(k);d=config[k][0]
 print(k,'pad',a.bounds,'vol',a.volume,'as fixed',oriented(a,d).bounds)
 for other in ['neck_pitch__F02_moving_fork','neck_pitch__F01_fixed_saddle','neck_pitch__REF_SM30BL_case','neck_pitch__fixed_positive_port_heads','neck_pitch__moving_hardware','trunk']:
  if k!='neck_front' and other=='trunk':continue
  b=local('neck_front',other+'.stl')
  B=make(b.vertices,b.faces);A=make(a.vertices,a.faces)
  vals=[]
  for u in np.r_[np.arange(-86 if k!='neck_front' else -17,d,1),d-.2,d,d+.05,d+.5]:
   if any(q in other for q in ['moving','trunk']):A.setTransform(fcl.Transform(Rotation.from_euler('y',u,degrees=True).as_matrix()))
   vals.append(fcl.distance(A,B,fcl.DistanceRequest(),fcl.DistanceResult()))
  print(other,np.round([min(vals[:-4]),*vals[-4:]],5))
 b=shape(c)+pad(k);print('sum',b.volume()-c.volume,b.genus(),c.euler_number,mesh(b).is_volume)
if __name__=='__main__':
 for k in list(config)[:2]:check(k)
