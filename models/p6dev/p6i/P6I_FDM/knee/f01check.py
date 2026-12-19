"""Sweep both exported shins against adjacent hip F01, preserving its real seating pose."""
from geom import *
from mixed import mix
from math import sin,radians
cfg=mix()
g=setup(cfg)
report={}
for side,j,sgn in [('left',3,1),('right',13,-1)]:
 idx=g.names.index(side+'_hip_pitch/F01_fixed_saddle')
 n,b,v,f=g.raw[idx];F=tr.Trimesh(v,f)
 assert b==j
 if side=='left':np.savez_compressed(D/'saddle.npz',v=F.vertices,f=F.faces)
 label=side+'_shin';orig=tr.load(basefiles[label]);part=tr.load(D/f'cad/{label}.stl')
 mat=np.array(read(L/'summary.json')[label]['print_to_assembly'])
 prt=tr.load(D/f'print/{label}.stl').apply_transform(mat)
 seq=np.linspace(-86.,50.,6801)
 q=np.zeros((len(seq),15));q[:,j]=sgn*np.deg2rad(seq)
 rr,tt=g.fk(q);req=fcl.DistanceRequest()
 records={}
 for nm,obj in [('vol3',orig),('cad',part),('print',prt)]:
  x=make(obj.vertices,obj.faces);a=[]
  for r,t in zip(rr[:,j+1],tt[:,j+1]):
   x.setTransform(fcl.Transform(r,t))
   a.append(fcl.distance(x,g.objects[idx],req,fcl.DistanceResult()))
  radius=np.linalg.norm((obj.vertices-g.anchors[j])[:,[0,2]],axis=1).max()
  margin=2*radius*sin(radians(.005))+1.e-5
  records[nm]=dict(sampled_min_mm=min(a),at_deg=sgn*seq[np.argmin(a)],radius_mm=radius,margin_mm=margin,lower_bound_mm=min(a)-margin)
  if nm!='vol3':assert min(a)-margin>1.0
  print(label,nm,records[nm],flush=True)
 report[side]=records;save(D/'f01check.json',report)
