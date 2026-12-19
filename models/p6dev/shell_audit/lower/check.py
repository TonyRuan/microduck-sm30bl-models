from pathlib import Path
import sys, json, numpy as np, trimesh as tr, manifold3d as md, shapely as s
D=Path(__file__).resolve().parent
A=D.parents[2]
sys.path.insert(0,str(A/'compact_small/skin'))
from common import *
def geo(side):
 return manifold(tr.load_mesh(A/f'p6dev/P6C/P6/simulation/assets/head_{side}.stl'))
def sl(g,height):
 p=s.Polygon()
 for r in g.slice(height).to_polygons():
  a=s.Polygon(r).buffer(0)
  p=p.symmetric_difference(a)
 return p
def slots(g,height):
 p=sl(g,height)
 a=p.intersection(s.box(79,-64,101,64))
 for region in s.get_parts(a):
  for q in region.interiors:
   p=s.Polygon(q)
   print(round(p.area,1),[round(v,3)for v in p.bounds])
 return a
if __name__=='__main__':
 for g in (world(src('bottom_head_shell')),geo('L'),geo('R')):
  for h in [347]:
   p=slots(g,h)
   for q in s.get_parts(p):print('base',q.bounds,q.area)
  for x in [85,90,95,99]:
   print(x)
   for y in [0,5,15.5,28,39,50]:
    print('  ',y,[round(t.position[2],3)for t in g.ray_cast([x,y,332],[x,y,360])])
