from train import *
from shapely.geometry import Polygon,Point,box as rect, MultiPoint,LineString
from shapely.affinity import rotate
n=read('skin/lower_bill')
n=tm.load(D.parents[1]/'agile_hardware/head/cad/lower_bill.stl').apply_translation(-off)
origin=[-7.9865324,83.04122]
Mouth=[-7.9865324,148.7288]
def project(m,y1,y2):
 a=m.slice_plane([0,y1,0],[0,1,0]).slice_plane([0,y2,0],[0,-1,0])
 return MultiPoint(a.vertices[:,[0,2]]).convex_hull
def plan(x):
 return [rotate(rotate(x,-b,Mouth),-h,origin)for b in np.arange(0,31,2) for h in np.arange(15,56,2) if (b==30 and h<=37)or (b==28 and h<=43) or (b==26 and h<=47)or(b==24 and h<=51)or b<=22]
L=plan(project(n,27,36.4));L2=plan(project(n,37,47))
base=rect(-10,-24,10,-15.6)
table=[]
for dist in [33.6,32,30,28,27,26,25,24]:
 for degree in np.arange(0,41,1):
  p=dist*ang(np.deg2rad(degree));rad=dist*4/7+dist/28;sr=dist*3/7+dist/28
  # distance to support plate, distance to lower bill
  z=Point(dist*ang(np.deg2rad(degree-55)))
  a=z.distance(base)-rad
  if a<0 and degree:continue
  t=Point(p);g=min(v.distance(t)for v in L)-rad;g2=min(v.distance(t)for v in L2)-sr
  print(dist,degree,'A radius',round(sr,1),'anchor',round(a,2),'bill',round(g,2),round(g2,2))
  if degree:break
