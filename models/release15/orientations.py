from common import *
import numpy as np,trimesh as tm
for k in ['head_L','head_R','left_yaw_roll','right_yaw_roll','head_carrier','head_pitch_yaw']:
 m=tm.load(out(k))
 print(k,m.bounds,m.volume)
 print('area/surface bottom intersect')
 for f in sorted(m.facets,key=lambda f:-m.area_faces[f].sum())[:10]:
  n=m.face_normals[f[0]];v=m.triangles[f[0],0]
  a=np.array((m.vertices-v)@n)
  print(round(m.area_faces[f].sum()),n.round(4),round(a.max(),3),(m.vertices@tm.geometry.align_vectors(n,[0,0,-1])[:3,:3].T).max(0).round(3))
