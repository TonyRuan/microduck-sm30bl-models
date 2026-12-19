"""Nodding head option, dimensions in assembly mm. Four original front port screws retained."""
from pathlib import Path
import json,shutil
import numpy as np, trimesh as tm, manifold3d as md
D=Path(__file__).resolve().parent
F=D.parents[1]/'weight_review'/'surface'
X=75.859020
M=md.Manifold
C=md.CrossSection
def poly(a):return C([np.array(a,float)]).hull()
def rect(u,v,x,y):return C.square((x-u,y-v)).translate((u,v))
def rnd(shape,r):return shape.offset(-r).offset(r,quality=48)
def circ(u,v,r,n=64):return C.circle(r,n).translate((u,v))
def ext(c,h,l=0):return c.extrude(h-l).translate((0,0,l))
def conv(s):
 a=s.to_mesh()
 return tm.Trimesh(a.vert_properties[:,:3],a.tri_verts)
def save(m,n,T=np.eye(4)):
 print(m.is_volume,m.body_count,m.euler_number,[(a.volume,a.bounds) for a in m.split(only_watertight=False)][:5]); assert m.is_volume and m.body_count==1
 w=m.copy().apply_transform(T)
 w.export(D/'cad'/(n+'.stl'))
 m.copy().apply_translation(-m.bounds[0]).export(D/'print'/(n+'.stl'))
 for p in ['print','cad']:
  r=tm.load(D/p/(n+'.stl'))
  assert r.is_volume and r.body_count==1,(p,n,r.is_volume,r.body_count)
 print(n,w.bounds,w.volume*.00127)
B=np.array([[0,0,-1,X],[1,0,0,0],[0,1,0,0],[0,0,0,1.]])
face=tm.load(F/'face_low.stl')
dx,dy,_=json.loads((F/'check.json').read_text())['bed_offset']
face.apply_translation([dx,291,0])
T=B.copy();T[0,2]=1
save(face,'pod_face',T)
shutil.copyfile(F/'face_low.stl',D/'print/pod_face.stl')
sf=M(md.Mesh(np.array(face.vertices,np.float32),np.array(face.faces,np.uint32)))
edge=max(sf.slice(.85).to_polygons(),key=lambda a:np.prod(np.ptp(a,axis=0)))
outer=rnd((poly(edge).offset(3.6)+rect(-61,274,61,306)).hull(),10)
# Rounded side silhouette, built from the flat front towards the open back
sx=rnd(rect(274,-36,364,111),32)
# extrude (Z,depth,Y) to (Y,Z,depth)
limit=ext(sx,90,-90).transform([[0,0,1,0],[1,0,0,0],[0,1,0,0]])
hood=ext(outer-outer.offset(-1.25),115)^limit
stem=rnd(poly([(-14,218.85),(8,218.85),(8,239),(28,277),(-34,277),(-14,239)]),4)
web=ext(stem,3.5)
# Arch and radial braces in the plane under the front panel
panel=ext(outer,1.8)
for u in [-1,1]:
 panel-=ext(rnd(poly([(u*5,298),(u*36,298),(u*36,346),(u*5,350)]),10),4,-1)
# Carry the neck above the original actuator envelope. Ribs run along the print direction.
for y in [-11.5,5.5]:web+=ext(rect(y-1,258,y+1,277),12)
pins=[(y,z) for y in [-49.6,49.6] for z in [369.642624-dy+291,392.842624-dy+291]]+[(-37,283),(37,283)]
mount=[(y,z) for y in [-9,3] for z in [222.247952,234.247952]]
s=panel+web+hood
for y,z in pins:
 s+=ext(circ(y,z,5.5),5.4)
 s-=ext(circ(y,z,5.85/3**.5,6),6,2)
for y,z in pins+mount:s-=ext(circ(y,z,1.7),7,-1)
save(conv(s),'pod_hood',B)
# fixed beak, flat bed. Screw heads and driver are above the shallow lip.
plan=rnd(poly([(X,-57),(X+14,-57),(X+37,-45),(X+46,-18),(X+46,18),(X+37,45),(X+14,57),(X,57)]),10)
flange=rnd(rect(X,-48,X+3.4,48),1.5)
bill=ext(plan,276.8,275)+ext(plan-plan.offset(-1.65),278,276.5)+ext(flange,289,275)
for y in [-37,37]:
 bill-=ext(circ(y,283,1.7),X+5,X-1).transform([[0,0,1,0],[1,0,0,0],[0,1,0,0]])
save(conv(bill),'pod_bill')
# Travel and interference verification uses conservative fastener envelopes
hw=[]
for i,(y,z) in enumerate(pins):
 t=3.36 if i<4 else 3.4
 h=ext(circ(y,z,2.85),-t,-t-1.65)+ext(circ(y,z,1.5),10-t,-t)+ext(circ(y,z,5.5/3**.5,6),4.4,2)
 hw.append(conv(h).apply_transform(B))
tm.util.concatenate(hw).export(D/'cad/pod_hardware.stl')
(D/'layout.json').write_text(json.dumps(dict(X=X,pins=pins,mount=mount),indent=2))
