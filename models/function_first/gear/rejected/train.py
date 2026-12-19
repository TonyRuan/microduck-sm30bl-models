"""Packaging and nominal tooth profiles only. XZ reference, sweep around -Y, CAD millimetres."""
from inspect_loop import *
import manifold3d as md
M=md.Manifold;C=md.CrossSection
O=np.zeros(2);mod=1.2;na=24;nb=32;r=nb/na;ratio=r*r;ca=mod*(na+nb)/2
def ang(t):return np.array([np.cos(t),np.sin(t)])
phi=np.deg2rad(38);P=ca*ang(phi)
def circle(p,r,n=80):return C.circle(r,n).translate(p)
def box(x,z,X,Z):return C.square((X-x,Z-z)).translate((x,z))
def vol(c,a,b):return c.extrude(b-a).transform([[1,0,0,0],[0,0,1,a],[0,1,0,0]])
def cyl(p,r,a,b):return vol(circle(p,r),a,b)
def thru(p,a,b,cs=False):
 s=cyl(p,1.72,a-1,b+1)
 if cs:s+=M.cylinder(1.54,1.72,3.26,72).transform([[1,0,0,p[0]],[0,0,1,b-1.54],[0,1,0,p[1]]])
 return s
def tri(s):
 assert s.status()==md.Error.NoError,s.status()
 m=s.to_mesh()
 a=tm.Trimesh(m.vert_properties[:,:3],m.tri_verts)
 if not a.is_volume:print('BAD',a)
 assert a.is_volume
 return a
def gear(n,phase,back=.115):
 ra=mod*(n/2+1);rp=mod*n/2;rf=rp-mod*1.25
 alpha=np.deg2rad(20);rb=rp*np.cos(alpha)
 def flank(t):
  h=np.arccos(min(1.,rb/t))
  return np.pi/(2*n)+(np.tan(alpha)-alpha)-(np.tan(h)-h)-back/(2*rp)
 f=flank(rf)
 points=[]
 for i in range(n):
  center=phase+i*2*np.pi/n
  for s in np.linspace(-2*np.pi/n+f,-f,5)[1:]:points.append(rf*ang(center+s))
  ts=np.linspace(max(rf,rb),ra,10)
  for t in ts:points.append(t*ang(center-flank(t)))
  for s in np.linspace(-flank(ra),flank(ra),5)[1:-1]:points.append(ra*ang(center+s))
  for t in ts[::-1]:points.append(t*ang(center+flank(t)))
 return C([np.array(points)])
def shapes():
 A=(vol(gear(na,phi),29.5,36.4)+cyl(O,11.5,26.9,30))-thru(O,26.9,36.4)
 for p in [[8.25,0],[0,8.25],[-8.25,0],[0,-8.25]]:A-=thru(p,26.9,36.4,True)
 B=vol(gear(nb,phi+np.pi+np.pi/nb).translate(P),27.1,36.2)
 K=vol(gear(na,phi+np.pi).translate(P),37.55,46.65)
 B+=K+cyl(P,10,35,39)
 B-=cyl(P,3.1,26,48)+cyl(P,5.075,26,31.2)+cyl(P,5.075,42.55,48)
 sec=C([np.array([O]+[30*ang(t)for t in np.deg2rad(np.arange(-40,84))])])
 ring=(gear(nb,phi+np.pi/nb)^sec)+circle(O,11.6)
 arm=(circle(O,10)+box(-10,-24,10,-17)).hull()
 Dn=vol(arm+ring,37.4,46.9)+vol(box(-10,-24,10,-16.55),26.9,40)
 for p in [[-5,-19],[5,-19]]:Dn-=thru(p,26.9,46.9,True)
 Dn-=cyl(O,3.35,36,48)+cyl(O,5.075,40.4,48)+cyl(O,5.5,44.45,48)
 # bearing pilot in D, journal in A is preloaded by a longer M3 bolt. B+C rotate on two outer bearings.
 root=read('neck_front')
 car=M(md.Mesh(np.asarray(root.vertices,np.float32),np.asarray(root.faces,np.uint32)))
 pad=(circle(P,6.7)+box(20.55,19.75,23.1,32)).hull()
 rib=(circle(P,6.7)+box(20.55,19.75,23.1,32)).hull() ^ box(19.95,19.55,34,36)
 car+=vol(rib,0,9)+vol(pad,7.15,25.7)+cyl(P,4.6,25,26.8)
 car-=cyl(P,1.72,-3,28)+vol(circle(P,5.85/np.sqrt(3),6),-2,15.1)
 return {'A':tri(A),'BC':tri(B),'D':tri(Dn),'neck_front':tri(car)}
def global_mesh(mesh):return mesh.copy().apply_translation(off)
def rot(a):return np.array([[np.cos(a),0,-np.sin(a)],[0,1,0],[np.sin(a),0,np.cos(a)]])
def trans(k,q):
 V=np.r_[P[0],0,P[1]]
 a={'A':1-ratio,'BC':1+r,'D':0,'neck_front':1}[k]
 R=rot(a*q);t=rot(q)@V-R@V if k=='BC' else np.zeros(3)
 T=np.eye(4);T[:3,:3]=R;T[:3,3]=t;return T
if __name__=='__main__':
 print('P',P)
 for k,m in shapes().items():
  out=D/'cad'/(k+'.stl');global_mesh(m).export(out)
  b=tm.load(out)
  print(k,m.volume*.00127,b.is_volume,b.body_count,b.bounds)
  assert b.is_volume and b.body_count==1
