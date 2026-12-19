from build import *
from shapely.geometry import box as b2
from shapely.geometry.polygon import orient
from scipy.spatial import ConvexHull
def shape_xz(profile,y1,y2):
 p=orient(profile);ls=[np.asarray(r.coords)[:-1] for r in [p.exterior,*p.interiors]]
 return M.extrude(md.CrossSection(ls),y2-y1).rotate([90,0,0]).translate([0,y2,0])
def paper(n):return wrap(tm.load_mesh(n+'.stl'))
def bands():
 # The two 9 mm tapes follow the installed rack and the removable foam strips.
 line=b2(-109.21,126.25,-42.,213.75)
 x=shape_xz(line.buffer(0.79,quad_segs=12)-line.buffer(0.09,quad_segs=12),10.7,19.7)
 return mirror(x+box(-111.0,-109.99,10.7,19.7,152.,188.))
def pads():
 def repeat(a,b,c,d,e,f):return mirror(box(a,b,c,d,e,f))
 bot=repeat(-84.,-47.,10.,20.,129.,130.5)+repeat(-106.,-89.,10.,20.,129.,132.5)
 ends=repeat(-45.5,-44.5,0.8,8.0,135.,205.)+repeat(-88.5,-85.5,8,20,135.,205.)+repeat(-109.3,-106.5,10.,20.,136.,204.)
 sides=repeat(-83.5,-80.,21.5,22.9,134.,206.)+repeat(-48.,-46.,21.5,22.9,134.,206.)+repeat(-105.,-91.,21.,22.9,136.,139.)+repeat(-105.,-91.,21.,22.9,200.,203.)
 return bot+bot.mirror([0,0,1]).translate([0,0,340])+sides+ends
def check():
 u={'bands':bands(),'pads':pads(),'exit':box(-75,-56,-7,7,116,130.5)}
 for n in u:
  a=u[n];s=mesh(a)
  print(n,s.volume,s.bounds,s.is_volume)
  for tag in ['rear_tray','battery','controller','_body_L','_body_R','_trunk']:
   v=(a^paper(tag)).volume()
   if v>1.e-5:print(n,tag,v)
  s.export(n+'.stl')
 print('pairwise bands/pad overlap', (u['bands']^u['pads']).volume())
if __name__=='__main__':check()
