"""P6B head perforation. Geometry-only screen, mm, no change to the P6B print bed placement."""
from pathlib import Path
import numpy as np, manifold3d as md, trimesh as tr, json, hashlib
from scipy.spatial import cKDTree,ConvexHull
from scipy.spatial.transform import Rotation
from io import BytesIO
D=Path(__file__).resolve().parent
P=D.parents[1];K=P/'P6B_FDM/print';V=P/'P6C/P6/simulation/assets';H=P/'head_review';O=D.parent/'models'
def solid(m):
 o=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices,dtype='float64').copy(), np.ascontiguousarray(m.faces,dtype='uint64').copy()))
 assert o.status()==md.Error.NoError
 return o
def mesh(o):
 q=o.to_mesh64()
 return tr.Trimesh(np.asarray(q.vert_properties[:,:3]),np.asarray(q.tri_verts))
def windows(s,shrink=0.):
 """Smooth tapered openings, oriented in assembly coordinates. One screened surface at a time."""
 W={}
 def add(name,plane,points,r,fr,to):
  pts=np.asarray(points,dtype=float)
  base=md.CrossSection(pts[ConvexHull(pts).vertices])
  rc=base.offset(-r,md.JoinType.Miter).offset(r-shrink,md.JoinType.Round,quality=48)
  assert rc.area()>2,name
  bar=rc.extrude(to-fr).translate([0,0,fr])
  if plane=='side':bar=bar.transform(np.array([[1.,0.,0.,0.],[0.,0.,1.,0.],[0.,1.,0.,0.]]))
  if s=='R':bar=bar.scale((1.,-1.,1.))
  W[name]=bar
 # Front cheek lower expansion stops at the first internal face-panel gusset.
 add('fore_cheek','side',[(77,355.5),(114,355.5),(114,383),(85,379),(77,376)],5,52,86)
 # Crown in front of vents, leaving circumferential rib at X=127.
 add('brow','roof',[(103,8),(121.5,8),(121.5,42),(112.5,42),(103,33)],4,397,440)
 # Lower rear port is smaller on the left due to the mouth drive, shifted forward on right.
 if s=='L':
  add('aft_cheek','side',[(-13,361),(8.5,361),(10.5,384.5),(-4,378),(-13,372)],4.3,35,75)
 else:
  add('aft_cheek','side',[(7,361),(22,361),(23,386.5),(4,381)],4.3,35,75)
 # Two cheek ducts are separated by the boss of the lower seam.
 add('lower_aft','side',[(10,335.5),(22,335.5),(22,344.5),(10,344.5)],3.8,50,75)
 # Keep centerline seam and both groups of screw mounts.
 add('rear_crown','roof',[(1,7.5),(13.5,7.5),(13.5,25),(1,25)],4,395,430)
 add('central_crown','roof',[(22,28.5),(39,27),(58,20),(58,30),(22,34)],3.6,390,430)
 if s=='R':
  add('far_crown','roof',[(22,39),(58,34.5),(58,50),(31,51),(22,46)],4.5,380,430)
  add('mid_cheek','side',[(21.5,389),(40,381.5),(59,382.5),(59,389),(42,392.2),(22,389.5)],3.,50,75)
 # Underside webs remain distinct from both the rear indexing feature and the lead-out.
 add('belly','roof',[(-35,8),(-22,8),(-21,29),(-28,29)],3.4,319,333)
 if s=='R':add('belly_in','roof',[(-15,24),(5,28),(14,44),(-11,42)],4.,319,333)
 return W

def layout(s):
 p=K/f'head_{s}.stl';v=V/p.name
 a=tr.load_mesh(p,process=False);b=tr.load_mesh(v,process=False)
 X,_,err=tr.registration.procrustes(a.vertices,b.vertices,scale=False,reflection=False)
 assert err<1e-8
 return tr.load_mesh(p),X
def run(s,u=0.):
 a,X=layout(s);A=solid(a);Y=np.linalg.inv(X)
 W=windows(s,u)
 cut=md.Manifold.batch_boolean(list(W.values()),md.OpType.Add).transform(Y[:3])
 parts=(A-cut).decompose()
 print(s,u,len(parts),[round(o.volume(),3) for o in parts])
 B=max(parts,key=lambda r:r.volume())
 b=mesh(B); b.export(D/f'test{s}.stl');b=tr.load_mesh(D/f'test{s}.stl')
 print('result',b.euler_number-a.euler_number,-len(W)*2,b.is_volume,b.body_count,'v',a.volume-b.volume,b.bounds-a.bounds)
 print({k:round((A^c.transform(Y[:3])).volume(),1) for k,c in W.items()})
 M=b.copy().apply_transform(X);A_=a.copy().apply_transform(X)
 from inspectgeo import plot
 plot(s,M,D/f'mod{s}.png')
 npz=np.load(H/f'head_{s}.npz')
 v=npz['v'][npz['gap'].min(0)<=.5]
 print('gap vertices',cKDTree(M.vertices).query(v)[0].max())
if __name__=='__main__':
 for s in 'LR':run(s)
