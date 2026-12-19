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
  if plane=='back':bar=bar.transform(np.array([[0.,0.,1.,0.],[1.,0.,0.,0.],[0.,1.,0.,0.]]))
  if s=='R':bar=bar.scale((1.,-1.,1.))
  W[name]=bar
 # Front cheek lower expansion stops at the first internal face-panel gusset.
 add('fore_cheek','side',[(76.8,354.2),(116.8,354.2),(116.8,358.8),(104.9,375.8),(104,383.6),(85,379.4),(76.8,377.5)],5,52,86)
 # Crown in front of vents, leaving circumferential rib at X=127.
 add('brow','roof',[(104,5.9),(123.6,5.9),(123.6,46.2),(114,46.2),(104,22)],4,397,440)
 # Lower rear port is smaller on the left due to the mouth drive, shifted forward on right.
 if s=='L':
  add('aft_cheek','side',[(-11.2,359),(8.5,359),(11.6,385.3),(-4,379.7),(-11.2,375)],4.3,35,75)
 else:
  add('aft_cheek','side',[(9.3,354.2),(21.6,354.2),(23,386.6),(2.8,381.8)],4.3,35,75)
 # Two cheek ducts are separated by the boss of the lower seam.
 add('lower_aft','side',[(10,335.5),(22,335.5),(22,344.5),(10,344.5)],3.8,50,75)
 # Keep centerline seam and both groups of screw mounts.
 add('rear_crown','roof',[(0.8,6.3),(13.7,6.3),(13.7,25.6),(0.8,25.6)],4,395,430)
 add('central_crown','roof',[(22.3,30.3),(40,28.7),(60.6,19.2),(60.8,30),(22.3,35)],3.6,390,430)
 if s=='R':
  add('far_crown','roof',[(21,39),(60.8,34.5),(60.8,50.1),(31,51.2),(21,47.7)],4.5,380,430)
  add('mid_cheek','side',[(21.5,389),(40,381.5),(59,382.5),(59,389),(42,392.2),(22,389.5)],3.,50,75)
 # Underside webs remain distinct from both the rear indexing feature and the lead-out.
 if s=='L':add('belly','roof',[(-35,8),(-21.5,8),(-19.5,36),(-26,36)],3.2,319,333)
 else:add('belly','roof',[(-34,20),(-20,20),(-18,38),(-25,38)],3.,319,333)
 if s=='R':add('belly_in','roof',[(-13.8,23),(3,28),(12,44),(-10,41)],4.,319,333)
 # Curved lower skirt of the rear. Stay away from rear edge and end of existing side opening.
 if s=='L':
  add('rear_dorsal','side',[(-12,334.5),(1,334.5),(1,344),(-12,344)],3.8,48,75)
 if s=='L':
  add('rear_duct','back',[(28.6,355),(36.8,355),(35,383),(26.5,383)],3.5,-55,-21)
 else:
  add('rear_duct','back',[(30,355),(36.8,355),(35.6,378),(30.3,378)],2.5,-55,-21)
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
