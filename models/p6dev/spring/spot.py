from data import *
for n in ['body_R','body_L','neck_rear','trunk']:
 m=mesh(n)
 for y in [-9,3]:
  if n=='body_L' and y<0 or n=='body_R' and y>0:continue
  s=m.section([0,1,0],[0,y,0]); print(n,y)
  if not s:continue
  for ln in s.discrete:
   from shapely.geometry import LineString
   pts=np.array(LineString(ln[:,::2]).simplify(.35).coords)
   pts=pts[pts[:,1]>215]
   if len(pts):print(' '.join('%.1f/%.1f'%tuple(p) for p in pts)[:470])
