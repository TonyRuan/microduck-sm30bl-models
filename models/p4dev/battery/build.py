"""P4 battery basket. All CAD coordinates in mm."""
from base import *
import manifold3d as md
from shapely.geometry import LineString,Point
from shapely.ops import unary_union
M=md.Manifold
def box(x0,x1,y0,y1,z0,z1):return M.cube([x1-x0,y1-y0,z1-z0]).translate((x0,y0,z0))
def wrap(x):return M(md.Mesh(np.array(x.vertices,np.float32),np.array(x.faces,np.uint32)))
def mesh(x):
 a=x.to_mesh()
 return tm.Trimesh(a.vert_properties[:,:3],a.tri_verts)
def solid(n):return wrap(tm.load_mesh(D/('_'+n+'.stl')))
def rail(points,r,a,b):
 section=unary_union([LineString(p).buffer(r,quad_segs=10)for p in points]).simplify(.015)
 from shapely.geometry.polygon import orient;section=orient(section)
 loops=[np.asarray(line.coords)[:-1]for line in [section.exterior,*section.interiors]]
 u=md.CrossSection(loops)
 return M.extrude(u,b-a).rotate([90,0,0]).translate([0,b,0])
def mirror(x):return x+x.mirror([0,1,0])
def get():
 ears=solid('rear_tray') ^ box(-76,-26,29.9,42,150,220)
 # Preserve old attachment ears, extend only toward the center plane.
 attach=box(-70.8,-62.8,23.2,30.86,157.5,164.3)+box(-62.8,-56.4,23.3,30.9,181.8,189.5)
 front=rail([[(-45,129),(-45,211),(-82,211),(-82,129),(-45,129)],[(-45,129),(-62,161),(-82,191),(-61,211)],[(-45,175),(-82,150)],[(-45,194),(-82,183)]],3.0,23.0,26.05)
 back=rail([[(-79,129),(-105,129),(-109,138),(-112,155),(-112,185),(-109,202),(-105,211),(-79,211)],[(-82,129),(-112,155),(-82,180),(-109,202)],[(-82,180),(-82,129)]],3.0,26.35,29.4)
 bridge=box(-84.85,-79.15,24,28,126.5,213.5)
 # front strips and frame, battery sits between -44.5 and -85.5
 cells=[mirror(ears+attach+front+back+bridge),box(-44.5,-41.9,-25,25,126.5,213.5)]
 for y in [-14.,14.]:
  cells[1]-=box(-45,-41,y-5.85,y+5.85,125.,215.)
 # Ledges leave central access for wiring.
 for z in [126.1,211.]:
  shelf=box(-106.5,-42,-27,27,z,z+2.9)
  shelf-=box(-100,-49,-7,7,z-.5,z+3.5)
  cells.append(shelf)
 frame=M.batch_boolean(cells,md.OpType.Add).simplify(.002)
 frame-=box(-110,-44.5,-22.9,22.9,129,211)
 frame-=box(-120,-85.6,-26.25,26.25,129,211)
 frame-=box(-43.1,-25,-24,24,125,215) ^ box(-42,-25,-19,19,125,215)
 return {'rear_tray':frame,'battery':box(-85.5,-45.5,-21.5,21.5,130.5,209.5),'controller':box(-105,-89,-25,25,132.5,207.5)}
def export(u):
 for name,part in u.items():
  t=mesh(part);print(name,'mass_solid',round(t.volume*.00127,1),'vol',t.is_volume,'single',len(t.split(only_watertight=False)),t.bounds.round(2),t.center_mass.round(2))
  t.export(D/(name+'.stl'))
  for n in ('body_L','body_R','cargo_and_nuts','tray_bolts','trunk'):
   w=solid(n)
   if n=='cargo_and_nuts':w-=box(-73,-42,-30,30,104,197)
   v=(w^part).volume()
   if v>1.e-5:print('    HITS',n,v)
if __name__=='__main__':export(get())
