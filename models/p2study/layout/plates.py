"""Build printable alternatives to P1 feet. CAD mm in P1 coordinates. Use project CAD python."""
from geometry import *
import xml.etree.ElementTree as ET,manifold3d as md
import hashlib,subprocess
from scipy.spatial import ConvexHull
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
def original(s):
 root=ET.parse(P/'simulation/balance.xml')
 return np.asarray([[float(n) for n in root.find(".//geom[@name='%s_sole_%02d']"%(s,i)).get('pos').split()] for i in range(48)])*1e3
POWER=2
def heel(x,edge,up):
 return (np.maximum(-np.asarray(x)-edge,0)/(28.53-edge))**POWER*up
def make(label,s='left',height=31.5,edge=15.,up=0.,inset=0.):
 master=D/label
 for folder in ['print','cad','check']: (master/folder).mkdir(exist_ok=True,parents=True)
 name=s+'_foot';c=center('ankle',s);y0=-29.1 if s=='left' else 29.1
 points=original(s);q=points[:,:2];q[:,1]-=inset*(1 if s=='left'else -1);assert len(ConvexHull(q).vertices)==48
 low=np.column_stack([q,np.full(len(q),-height)])
 top=low.copy();top[:,2]=-24.000003
 # Prism built from the original 48 measured XY points.
 prism=md.Manifold.hull_points(np.r_[low,top])
 m=prism
 if up:
  xs=np.unique(np.r_[-40,np.arange(-29,-edge,.5),q[:,0],-edge,60]);shape=[(x,float(-height+heel(x,edge,up)))for x in xs]
  assert max(y for x,y in shape)<-22
  p=md.Manifold.hull_points(np.array([[x,y,z]for x,z in shape+[(-40,-20),(60,-20)]for y in (-80,80)]))
  m=m^p
 for x,y in itertools.product([-5.,5.],[-6,6]):
  # 3.5 mm unmodified land. 6.6 mm relief for Ø5.7 button-head fastener.
  m-=md.Manifold.cylinder(30.,1.70,1.70,64).translate([x,y+y0,-45.])
  m-=md.Manifold.cylinder(17.500003,3.30,3.30,96).translate([x,y+y0,-45.])
 assert m.status()==md.Error.NoError and len(m.decompose())==1
 mm=m.to_mesh64();b=tm.Trimesh(mm.vert_properties[:,:3],mm.tri_verts).apply_translation(c)
 for k in ('cad','print'):
  a=b.copy()
  if k=='print':a.apply_transform(np.diag([1.,-1.,-1.,1.]));a.apply_translation(-a.bounds[0])
  dest=master/k/(name+'.stl');a.export(dest)
  m2=tm.load(dest);assert m2.is_volume and m2.body_count==1 and abs(m2.volume-b.volume)<.02
 base=tm.load(master/'cad'/(name+'.stl'))
 profile=low.copy();profile[:,2]+=heel(q[:,0],edge,up)
 dist=np.min(np.linalg.norm((base.vertices-c)[:,None]-profile,axis=2),0)
 assert max(dist)<1.e-4,(max(dist),profile[dist.argmax()])
 report=dict(name=name,side=s,inset=inset,height=height,edge=edge,up=up,power=POWER,com_cad_mm=base.center_mass,unit_inertia_m2=base.moment_inertia/base.volume*1.e-6,volume_mm3=base.volume,sha256=sha(dest),cad_sha256=sha(master/'cad'/(name+'.stl')),bottom_mm=profile,max_projection_error_mm=max(dist),bounds_mm=base.bounds-c,fastener_clearance_mm=height-29.15)
 engine=Path('/tmp/microduck-slicer-cj4j/wasm'); path=master/'check'/(name+'_slice.json')
 if not path.exists() or load(path)['sha256']!=sha(dest):
  raw=subprocess.check_output(['node',str(R/'release15/slice.mjs'),str(engine/'package/dist'),str(engine/'defs'),'frame',name,'flat25',str(master/'print')])
  path.write_bytes(raw)
 trial=load(path);assert not trial['skips'] and trial['sha256']==sha(dest)
 report['mass_g']=trial['mass']
 save(str(path.parent/(name+'.json')),report)
 print(label,name,round(trial['mass'],3),round(base.volume),round(max(dist),6),flush=True)
 return report
if __name__=='__main__':
 if len(sys.argv)>5:POWER=float(sys.argv.pop(5))
 for s in ['left','right']:
  make(sys.argv[1],s,*[float(x) for x in sys.argv[2:]])
