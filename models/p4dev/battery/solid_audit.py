from accessories import *
from itertools import combinations
import hashlib
from audit import hit,sep,makeobj,fcl

def getrail(folder):
 r=D.parent/'rails'/folder
 return [*sorted((r/'cad').glob('rocker*.stl')),*sorted(r.glob('bolts*.stl'))]
def check(folder='c'):
 mats={n:tm.load_mesh(n+'.stl')for n in ('rear_tray','battery','controller','bands','pads','exit','_body_L','_body_R')}
 mats.update(trunk=tm.load_mesh('../structure/final/cad/trunk.stl'))
 for p in getrail(folder):mats[p.stem]=tm.load_mesh(p)
 for n,pred in [('_cargo_and_nuts',lambda c:c.volume<100.),('_tray_bolts',lambda c:c.center_mass[2]<180.)]:
  mats[n]=tm.util.concatenate([t for t in tm.load_mesh(n+'.stl').split() if pred(t)])
 main=['rear_tray','battery','controller','bands','pads','exit']
 obj={n:wrap(t)for n,t in mats.items()}
 for n,t in obj.items():
  if t.status()!=md.Error.NoError:print(n,t.status())
 out=dict(rails=folder,trunk='P4',volumes_mm3={},measurements_mm={},insertions={},hashes={p.name:hashlib.sha256(p.read_bytes()).hexdigest()for p in getrail(folder)})
 shapes={n:makeobj(t)for n,t in mats.items()}
 for n,m in combinations(mats,2):
  if n not in main:continue
  a,b=obj[n],obj[m];v=(a^b).volume()
  out['volumes_mm3'][n+'+'+m]=round(float(v),6)
  if v>1.e-3:print('OVERLAP',n,m,v)
 for n,m in [('bands','trunk'),('bands','_body_R'),('bands','_body_L'),('exit','trunk'),('rear_tray','trunk')]:
  out['measurements_mm'][n+'+'+m]=sep(shapes[n],shapes[m])
 for n in ('battery','controller','exit'):
  o=shapes[n]
  targets={m:shapes[m]for m in mats if m not in ('controller','bands','exit','pads','battery')}
  if n=='controller':targets['battery']=shapes['battery']
  d={}
  for i in np.arange(0.,150.01,.1):
   o.setTransform(fcl.Transform(np.array([-i,0.,0.])))
   for m,t in targets.items():
    if hit(o,t):d.setdefault(m,[]).append(round(float(i),1))
  if d:print('INSERT',n,[(k,len(z),min(z),max(z))for k,z in d.items()])
  out['insertions'][n]=d
  o.setTransform(fcl.Transform())
 print('clearance',out['measurements_mm'])
 v=tm.load_mesh('print/rear_tray.stl');u=mats['rear_tray']
 out['cad_to_print_mm']=(-u.bounds[0]).tolist()
 out['print_mesh_max_vertex_error_mm']=float(np.max(abs((u.vertices-u.bounds[0])-v.vertices)))
 out['watertight']=v.is_volume
 out['connected_parts']=int(len(v.split(only_watertight=False)))
 print('print check',out['print_mesh_max_vertex_error_mm'],out['watertight'],out['connected_parts'])
 dump(D/'solid_audit.json',out)
if __name__=='__main__':check(sys.argv[1] if len(sys.argv)>1 else 'c')
