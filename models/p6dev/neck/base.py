from pathlib import Path
import numpy as np,sys, json, trimesh as tm, manifold3d as md, fcl
D=Path(__file__).resolve().parent
P4=D.parents[1]/'p4dev/MicroDuck_SM30BL_P4'
P5=D.parents[1]/'p5dev/MicroDuck_P5'
sys.path.insert(0,str(P5/'geom'))
from cadcheck import Guard,make,sha,dump
A=P5/'simulation/assets/body_R.stl'
B=P4/'print/body_R.stl'
g=Guard(P5/'simulation/balance.xml',exact=True)
def body(n):
 name,node,v,f=g.raw[g.names.index(n)]
 return tm.Trimesh(v.copy(),f.copy())
if __name__=='__main__':
 m,p=tm.load(A),tm.load(B)
 for x in [m,p,body('body_R'),body('neck_pitch/rear_plugs')]:
  print(x.bounds,x.volume,x.is_volume,x.euler_number,x.body_count)
 print('anchor',g.anchors[5],g.axes[5])
 print(g.names[g.names.index('body_R')])
 print('transform')
 print(tm.registration.procrustes(m.triangles_center,p.triangles_center,reflection=False,scale=False)[0:1])
 print('errors')
 for n,j,v,f in g.raw:
  if j in (0,6,7,8,9,10):
   print(n,j,len(v))
