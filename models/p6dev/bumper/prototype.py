"""Two experimental C-springs. Geometry mm, q in degrees, restoring torque in N m."""
from pathlib import Path
import numpy as np, trimesh as tm, json, hashlib, csv
from scipy.spatial.transform import Rotation
from shapely.geometry import LineString
import manifold3d as md
from scipy.optimize import root
from elastica import geom,solve
D=Path(__file__).resolve().parent
C=np.array([52.85902,0,218.247952])
B=5.5
samples={'A60':(6.,3.7),'B66':(6.6,4.)}
def rot(v,theta):
 M=Rotation.from_euler('y',-theta,degrees=True).as_matrix()
 return (v-C)@M.T+C
def asmesh(s):
 m=s.to_mesh64()
 return tm.Trimesh(m.vert_properties[:,:3],m.tri_verts)
def fork(p,h):
 poly=LineString(p).buffer(h/2,quad_segs=10)
 assert poly.is_valid and not poly.interiors
 sec=md.CrossSection([np.array(poly.exterior.coords[:-1])[::-1].copy()])
 return sec.extrude(B).rotate([90,0,0]).translate([0,B/2-3,0])
def plate():
 b=md.Manifold.cube([4,19,7]).translate([23,-12.5,.5])
 for y in [-9,3]:
  b-=md.Manifold.cylinder(8,1.8,1.8,64).rotate([0,90,0]).translate([21,y,4])
 return b
def bumper(p,h,angle=0):
 b=asmesh(plate()+fork(p,h))
 b.vertices=rot(b.vertices+C,angle)
 return b
def fit(y):
 a,b,c=y
 return [a*b+c-48.4,a*(1-np.exp(-.5*b))+.5*c-8.3,a*(1-np.exp(-b))+c-10.5]
res=root(fit,[6.,7.,4.]);assert res.success
models={'linear':{},'soft':dict(E=30),'firm':dict(E=65),'TDS_fit':dict(model=res.x)}
def rest(k):
 h,Z=samples[k]
 return geom(8.1,5.2,Z,7,1,h)
def sequence(k,model):
 u=None;p=rest(k);h,Z=samples[k]
 for q in range(17,-56,-1):
  u,t=solve(p,q,u,h=h,B=B,**models[model])
  yield q,t
def run():
 for dr in ['cad','trial_print','checks']:(D/dr).mkdir(exist_ok=True)
 for k,(h,Z) in samples.items():
  z0=bumper(rest(k),h)
  file=f'neck_trial_{k}.stl';z0.export(D/'cad'/file)
  z1=z0.copy();T=np.eye(4)
  T[:3,:3]=[[1,0,0],[0,0,-1],[0,1,0]]
  T[:3,3]=-z1.copy().apply_transform(T).bounds[0]
  z1.apply_transform(T).export(D/'trial_print'/file)
  paths=[D/r/file for r in ('cad','trial_print')]
  for path in paths:
   m=tm.load(path);assert m.is_volume and m.body_count==1
  meta=dict(name=k,thickness=h,shaft_diam=3.6,plate_thickness=4.,cad_to_print=T.tolist(),volume_mm3=z0.volume,cad_center=z0.center_mass.tolist(),nominal_g=1.149e-3*z0.volume,print_box=z1.extents.tolist(),sha256=[hashlib.sha256(p.read_bytes()).hexdigest() for p in paths])
  (D/f'checks/{k}.json').write_text(json.dumps(meta,indent=2)+'\n')
 with (D/'checks/torque.csv').open('w') as f:
  w=csv.writer(f);w.writerow(['trial','model','q_deg','Nm','contact_N','lever_mm','peak_strain','toe_x_mm','toe_z_mm','energy_mJ','tip_slip_mm_per_radian','return_mu015_Nm','return_mu035_Nm'])
  for label,kwargs in models.items():
   for k,(h,Z) in samples.items():
    block=[];angles=[]
    for q,t in sequence(k,label):
     a=np.column_stack((t[2][:,0],np.full(len(t[2]),-3),t[2][:,1]))+C
     arr=rot(a,q);x,y,z=arr[-1]
     v=arr[-1]-arr[-2];angles.append(np.arctan2(v[2],v[0]))
     block.append([k,label,q,t[0],t[3][1][0],C[2]-z,t[-1],x,z,t[1]])
    # Estimate sliding work from toe material point velocity along the wall.
    # Friction changes equilibrium, so this is a first-order diagnostic only.
    V=np.gradient(np.array([r[8] for r in block])-.5*h*np.unwrap(angles),-np.pi/180.)
    for vals,v in zip(block,V):
     v=abs(v) if vals[4]>0 else 0.
     loss=v*vals[4]*1e-3
     w.writerow(vals+[v,vals[3]-.15*loss,vals[3]-.35*loss])
     if vals[2] in (-45,-49,-53):print(k,label,vals[2],round(vals[3],3),round(vals[3]-.15*loss,3),round(vals[3]-.35*loss,3))
if __name__=='__main__':run()
