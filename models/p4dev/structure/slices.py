from plots import *
import manifold3d as md
from scipy.spatial.transform import Rotation
fig,ax=plt.subplots(5,3,figsize=(15,17),dpi=85)
for i,(k,axis,pts) in enumerate([('trunk','y',[0,9,18]),('trunk','z',[211,205,197]),('left_yaw_roll','y',[12,22,33]),('right_yaw_roll','z',[136,168,185]),('left_roll_pitch','z',[144,155,163])]):
 m=tm.load(P/'simulation/assets'/f'{k}.stl')
 if axis=='y':m.apply_transform(tm.transformations.rotation_matrix(-np.pi/2,[1,0,0]))
 solid=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
 for a,t in zip(ax[i],pts):
  for curve in solid.slice(t if axis=='z' else -t).to_polygons():
   a.plot(*np.r_[curve,curve[:1]].T,'-g',lw=.85)
  a.set_xlim(m.bounds[0,0]-1,m.bounds[1,0]+1);a.set_ylim(m.bounds[0,1]-1,m.bounds[1,1]+1)
  a.set_title(k+axis+str(t));a.set_aspect('equal');a.grid(alpha=.3)
fig.tight_layout();fig.savefig(D/'slices.png')
