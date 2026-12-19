"""Trace projected hip lightening windows and through-hole candidates."""
from optimize import *
import shapely as sh
from shapely.geometry import Point
def loops(m):
 yz=m.transform(np.eye(3,4)[[1,2,0]]).project()
 n=Polygon()
 for b in yz.to_polygons():
  if len(b)>=3:n=n.symmetric_difference(Polygon(b).buffer(0))
 return [Polygon(r) for t in sh.get_parts(n)for r in t.interiors if Polygon(r).area>.005]
def trace():
 out={}
 for k in ['left_yaw_roll','right_yaw_roll']:
  sy=1 if k.startswith('left')else -1
  opts=dict(prefit=root/f'compact_small/reference/hip_prefit/{k}.stl',compact=root/f'compact_small/outputs/frame/STL/{k}.stl',p4=root/f'p4dev/structure/final/cad/{k}.stl',p6f=S/f'{k}.stl',p6g=refpath(k))
  out[k]={}
  for tag,p in opts.items():
   if not p.is_file():continue
   chart=loops(solid(tm.load(p)));q=[]
   for b in chart:
    r=[(b.centroid.distance(Point(sy*(8.+col*19.+(row%2)*9.5),112+row*19*.8660254)),row,col)for row in range(-1,10)for col in range(-4,5)]
    d,row,col=min(r)
    q.append(dict(area_mm2=b.area,centroid=list(b.centroid.coords)[0],bounds=b.bounds,nearest_hex_axis_mm=d,grid_rc=[row,col]))
   print(k,tag,len(q),[(round(z['area_mm2'],3),[round(v,2)for v in z['centroid']],round(z['nearest_hex_axis_mm'],3))for z in q[:9]])
   out[k][tag]=dict(mesh_sha256=sha(p),holes=q)
 put(here/'data/hip_windows.json',out)
if __name__=='__main__':trace()
