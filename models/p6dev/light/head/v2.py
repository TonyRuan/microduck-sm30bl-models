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
 add('fore_cheek','side',[(75,355.2),(115.8,355.2),(115.8,384.8),(85,379),(75,376.2)],5,52,86)
 # Crown in front of vents, leaving circumferential rib at X=127.
 add('brow','roof',[(103.5,6.8),(122.4,6.8),(122.4,45.2),(113,45.2),(103.5,25)],4,397,440)
 # Lower rear port is smaller on the left due to the mouth drive, shifted forward on right.
 if s=='L':
  add('aft_cheek','side',[(-13,361),(8.5,361),(10.5,384.5),(-4,378),(-13,372)],4.3,35,75)
 else:
  add('aft_cheek','side',[(8.7,355.6),(21.6,355.6),(23,386.5),(4,381)],4.3,35,75)
 # Two cheek ducts are separated by the boss of the lower seam.
 add('lower_aft','side',[(10,335.5),(22,335.5),(22,344.5),(10,344.5)],3.8,50,75)
 # Keep centerline seam and both groups of screw mounts.
 add('rear_crown','roof',[(0.8,6.3),(13.7,6.3),(13.7,25.6),(0.8,25.6)],4,395,430)
 add('central_crown','roof',[(22.3,29.5),(39,28),(59.4,19.6),(59.4,30),(22.3,35)],3.6,390,430)
 if s=='R':
  add('far_crown','roof',[(22,39),(58,34.5),(58,50),(31,51),(22,46)],4.5,380,430)
  add('mid_cheek','side',[(21.5,389),(40,381.5),(59,382.5),(59,389),(42,392.2),(22,389.5)],3.,50,75)
 # Underside webs remain distinct from both the rear indexing feature and the lead-out.
 if s=='L':add('belly','roof',[(-35,8),(-21.5,8),(-19.5,36),(-26,36)],3.2,319,333)
 else:add('belly','roof',[(-34,20),(-20,20),(-18,38),(-25,38)],3.,319,333)
 if s=='R':add('belly_in','roof',[(-13.8,23),(3,28),(12,44),(-10,41)],4.,319,333)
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
