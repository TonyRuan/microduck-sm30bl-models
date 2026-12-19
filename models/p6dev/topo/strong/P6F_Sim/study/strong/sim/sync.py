"""Construct both revised simulator variants from matching Cura part masses & printed meshes."""
from pathlib import Path
import json,sys,hashlib,copy
import numpy as np,xml.etree.ElementTree as ET
D=Path(__file__).resolve().parents[1]
S=D/'P6F_Sim/P6/simulation';O=D.parents[1]/'P6C/P6/simulation';P=D/'P6F_FDM';A=D.parents[1]/'P6B_FDM'
keys='body_L body_R face head_L head_R lower_bill'.split()
def read(p):return json.loads(p.read_text())
def save(p,j):p.write_text(json.dumps(j,ensure_ascii=False,indent=1,allow_nan=False,default=lambda v:v.tolist())+'\n')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def mesh_data():
 import trimesh as tm,manifold3d as md
 def solid(m):
  s=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)))
  assert s.status()==md.Error.NoError
  return s
 info={}
 for k in keys:
  orig=A/'print'/(k+'.stl');art=O/'assets'/orig.name;f=P/'print'/orig.name;dest=S/'assets'/orig.name
  data=read(P/'checks/slicing'/(k+'.json'));old=read(A/'checks/slicing'/(k+'.json'))
  assert data['sha256']==sha(f) and old['sha256']==sha(orig) and data['settings']==old['settings']
  a=tm.load(orig,process=False);b=tm.load(art,process=False)
  T,shifted,err=tm.registration.procrustes(a.vertices,b.vertices,scale=False,reflection=False)
  error=np.max(np.linalg.norm(shifted-b.vertices,axis=1));assert error<.0001
  x=tm.load(f); stock=tm.load(orig)
  assert x.is_volume and x.body_count==1 and x.is_watertight and np.max(abs(x.bounds-stock.bounds))<.01
  add=(solid(x)-solid(stock)).volume();assert abs(add)<.15,(k,add)
  m=x.copy().apply_transform(T); m.export(dest)
  new=tm.load(dest)
  assert new.is_volume and new.body_count==1
  g=read(O/'seat.mass.json');src=next(q for q in g if q['key']==k)
  assert abs(src['mass_g']-old['mass'])<.001
  info[k]=dict(mass_g=data['mass'],before_g=old['mass'],save_g=old['mass']-data['mass'],com_cad_mm=new.center_mass,unit_inertia_m2=new.moment_inertia/new.mass*1e-6,print_to_cad=T,max_error_mm=error,outside_old_mm3=add,volume_removed_mm3=stock.volume-x.volume,windows=int(stock.euler_number-x.euler_number)//2,sha256=sha(f),assembly_sha256=sha(dest))
  print(k,round(data['mass'],3),round(old['mass']-data['mass'],3),add,info[k]['windows'],flush=True)
 save(P/'checks/change.json',info)
def sync():
 sys.path.insert(0,str(S));from rebuild import preload,change
 import mujoco as mj
 rows=read(P/'checks/change.json')
 for stem in ['seat','balance']:
  base=ET.parse(O/(stem+'.xml'));l=read(O/(stem+'.mass.json'));after=copy.deepcopy(l)
  for k in keys:
   r=[a for a in after if a['key']==k];assert len(r)==1
   for p in ('mass_g','com_cad_mm','unit_inertia_m2'):r[0][p]=rows[k][p]
  change(base,after,l);base.getroot().set('model','MicroDuck_P6F_'+stem)
  f=S/(stem+'.xml');base.write(f,encoding='utf-8',xml_declaration=True)
  save(S/(stem+'.mass.json'),after);preload(f)
  m=mj.MjModel.from_xml_path(str(f));d=mj.MjData(m)
  mj.mj_resetDataKeyframe(m,d,0);mj.mj_forward(m,d)
  assert abs(m.body_mass.sum()*1000-sum(a['mass_g']for a in after))<.002
  if stem=='seat':
   save(P/'simulation/seat.mass.json',after)
   print('old_g',sum(a['mass_g']for a in l),'new_g',sum(a['mass_g']for a in after))
if __name__=='__main__':(mesh_data if 'geom' in sys.argv else sync)()
