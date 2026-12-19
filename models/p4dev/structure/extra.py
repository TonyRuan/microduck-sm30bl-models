from plots import *
import manifold3d as md
from scipy.spatial.transform import Rotation
fig,ax=plt.subplots(5,3,figsize=(15,17),dpi=85)
for i,(k,axis,pts) in enumerate([('trunk','x',[-34,-24,50]),('left_yaw_roll','x',[-26,4,24]),('left_yaw_roll','z',[150,168,185]),('right_yaw_roll','x',[-26,4,24]),('left_roll_pitch','x',[20,30,39])]):
 m=tm.load(P/'simulation/assets'/f'{k}.stl')
 if axis=='x':m.apply_transform(np.array([[0.,1.,0,0],[0,0,1.,0],[1.,0,0,0],[0,0,0,1.]]))
 if axis=='y':m.apply_transform(tm.transformations.rotation_matrix(-np.pi/2,[1,0,0]))
 solid=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
 for a,t in zip(ax[i],pts):
  for curve in solid.slice(t if axis!='y' else -t).to_polygons():
   a.plot(*np.r_[curve,curve[:1]].T,'-g',lw=.85)
  a.set_xlim(m.bounds[0,0]-1,m.bounds[1,0]+1);a.set_ylim(m.bounds[0,1]-1,m.bounds[1,1]+1)
  a.set_title(k+axis+str(t));a.set_aspect('equal');a.grid(alpha=.3)
fig.tight_layout();fig.savefig(D/'extra.png')
