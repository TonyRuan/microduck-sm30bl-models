from common import *
import numpy as np,trimesh as tm, math
def section(m,h=.1):
 pp=m.section(plane_origin=[0,0,h],plane_normal=[0,0,1])
 if pp is None:return -1
 return sum([np.sum(np.cross(q[:-1],q[1:])[:,2])/2 for q in pp.discrete])
def angle(k,a):
 m=tm.load(source(k));m.apply_transform(tm.transformations.rotation_matrix(np.radians(a),[1,0,0]));m.apply_translation(-m.bounds[0]);return m
def get(k,ang):
 m=angle(k,ang);A=abs(section(m));support=np.sum(m.area_faces*(m.face_normals[:,2]<-.645)*m.triangles_center[:,2]);return (*m.extents,A,support)
if __name__=='__main__':
 for k in ['head_L','head_R','body_L','body_R']:
  print(k)
  for a in [0,43.8,44,45,-44,-45,90,-90,180,135,-135]:
   print(a,np.round(get(k,a),2))
