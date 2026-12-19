from inspect_l import *
import shapely as sh
from shapely import box,Polygon,contains_xy
import json,hashlib,sys
def norm(name):
 p,w,T,e=get(name)
 assert e<1e-6
 if name.startswith('right'):
  T=np.diag([1.,-1.,1.,1.])@T; w.apply_scale([1,-1,1])
 return p,w,T
def sheet(m,axis,val,uv):
 out=Polygon()
 for line in m.section(np.eye(3)[axis],np.eye(3)[axis]*val).discrete:
  out=out.symmetric_difference(Polygon(line[:,uv]).buffer(0))
 return out
class Domain:
 def __init__(self,name):
  self.name=name;self.kind=kind=name.split('_')[1];self.p,self.w,self.T=norm(name)
  self.uv=(0,2) if kind=='thigh' else (0,1)
  if kind=='thigh':
   # Back plate, interconnects, shaft view ports, rim and anchors retained
   q=sheet(self.w,1,126.6,self.uv)
   self.free=q.buffer(-2.05).difference(sheet(self.w,1,125.51,self.uv).buffer(3.25))
   self.region=(125.545,130.)
  elif kind=='foot':
   # Leave contact band intact including the ramp break at the heel edges
   q=sheet(self.w,2,13.5,self.uv)
   self.free=q.buffer(-5.35).difference(box(-61,65.9,-36.9,91.9).buffer(1))
   self.region=(7.,18.)
  elif kind=='shin':
   # Bracket top load plate along print direction; leave both entire fixing blocks protected
   q=sheet(self.w,2,85.45,self.uv)
   self.free=q.buffer(-2.7).difference(box(-70,79.85,-47.,104).buffer(1.7)).difference(box(-32.,52,-10,85.).buffer(1.5))
   self.region=(39.,88.)
 def select(self,xyz):
  u,v=xyz[:,self.uv].T;a=xyz[:,3-sum(self.uv)]
  return contains_xy(self.free,u,v)&(a>=self.region[0])&(a<=self.region[1])
 def bc(self,xyz,h):
  x,y,z=xyz.T;loads=[];patches=[]
  if self.kind=='foot':
   fixed=(abs(x+48.96)<9)&(abs(y-78.9)<10)&(z>14.1)
   for k,anchor in enumerate([(-75,61),(-75,94),(-46,52),(-46,105),(-1.5,64),(-1.5,94),(-75.5,78),(-.4,78)]):
    patch=(np.hypot(x-anchor[0],y-anchor[1])<4.1)&(z<10.75)
    patches.append(patch.sum())
    for i in ([0,1,2] if k>5 else [2]):
     f=np.zeros_like(xyz);f[patch,i]=1./patch.sum(); loads.append(f)
  else:
   if self.kind=='thigh':
    fixed=(abs(z-120)<2.23)&(abs(x+2.56)<9.1)&(abs(y-92)<9.1)
    centers=[[-37,y0,z0]for y0 in (86,98)for z0 in (114.648,126.648)]
   else:
    fixed=(abs(x+57.96)<8.7)&(abs(y-92)<9.8)&(z>83.9)
    centers=[[-28.,y0,z0]for y0 in (62.9,74.9)for z0 in (44.048,56.048)]
   P=[]
   for c in centers:
    patch=(abs(x-c[0])<1.88)&(np.hypot(y-c[1],z-c[2])<3.58)
    patches.append(patch.sum());P.append(patch/patch.sum())
   for i in range(3):
    V=np.eye(3)[i]
    loads.append(np.mean(P,0)[:,None]*V)
   cs=np.array(centers);rel=cs-cs.mean(0)
   for i in range(3):
    v=np.cross(np.eye(3)[i],rel)
    loads.append(np.array(P).T@v/np.linalg.norm(v,axis=1).sum())
   for k in (0,3):loads.append(P[k][:,None]*np.array([1,0,0]))
  assert min(patches)>3 and fixed.sum()>10,(patches,fixed.sum())
  return np.flatnonzero(~np.repeat(fixed,3)),np.array(loads).reshape(len(loads),-1).T.copy(),[int(fixed.sum()),*map(int,patches)]
