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
