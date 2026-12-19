from design import *
from shapely.geometry import box,Polygon
from shapely.ops import unary_union
from cadcheck import Guard
def flat(m,axis,position,sign):
 mask=(np.max(abs(m.triangles[:,:,axis]-position),axis=1)<.00010)&(m.face_normals[:,axis]*sign>.99999)
 return unary_union([Polygon(v[:,[i for i in range(3) if i!=axis]]) for v in m.triangles[mask]])
if __name__=='__main__':
 g=Guard(P/'simulation/balance.xml',exact=True)
 checks={}
 for k,(ang,R,c,j) in config.items():
  _,_,v,f=g.raw[g.names.index(j+'/F02_moving_fork')]
  m=tm.Trimesh(v,f).apply_transform(np.linalg.inv(transform(k)))
  new=local(k,root/f'cad/{k}.stl')
  at_limit=oriented(new,ang)
  x=np.linalg.inv(transform(k));old=local(k)
  shoulder=flat(m,0,10,1);face=flat(at_limit,0,10.01,-1)
  spec=box(-11,-23,3,-20.3)
  assert shoulder.intersection(spec).area>37.799 and face.intersection(spec).area>37.799
  # Portion available at 3.15 mm shaft diameter is unchanged by the additive feature.
  padsolid=pad(k)
  clear=[]
  for z in (4.,16.):
   for y in (-9.,3.):
    pin=md.Manifold.cylinder(18,1.8,1.8,64).rotate([0,90,0]).translate([16,y,z])
    head=md.Manifold.cylinder(72,2.85,2.85,64).rotate([0,90,0]).translate([23,y,z])
    clear.append(dict(y=y,z=z,shaft_add_mm3=(padsolid^pin).volume(),head_add_mm3=(padsolid^head).volume()))
    assert (padsolid^pin).num_tri()==0 and (padsolid^head).num_tri()==0
  # Nominal resultant and direct force/stress sensitivity to a smaller contact area.
  cases=[]
  for T in [1.2,2.4]:
   for width in [2.7,1.35]:
    r=23-width/2;force=T*1000/r
    cases.append(dict(torque_Nm=T,contact_span_mm=width,arm_mm=r,force_N=force,mean_pressure_MPa=force/(14*width)))
  checks[k]=dict(common_area_mm2=shoulder.intersection(face).intersection(spec).area,gauge=clear,cases=cases)
 (report/'contact.json').write_text(json.dumps(checks,indent=2))
