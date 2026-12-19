from pathlib import Path
import sys,hashlib,json,copy,shutil
import numpy as np
from xml.etree import ElementTree as ET
D=Path(__file__).resolve().parent; base=D.parent/'topo/strong'
P=D/'P6G_FDM'; R=D/'P6G_Sim';S=R/'P6/simulation'
O=base/'P6F_Sim/P6/simulation';A=base/'P6F_FDM'
read=lambda f:json.loads(f.read_text())
save=lambda f,v:f.write_text(json.dumps(v,indent=1,ensure_ascii=False,allow_nan=False,default=lambda x:x.tolist())+'\n')
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
def getfile(x,k):
 return Path(x.find('.//asset/mesh[@name="'+k+'"]').get('file'))
def process():
 import trimesh as tm,manifold3d as md
 from slicecheck import data
 from scipy.spatial.transform import Rotation
 def solid(m):
  s=md.Manifold(md.Mesh64(np.ascontiguousarray(m.vertices),np.ascontiguousarray(m.faces,dtype=np.uint64)));assert s.status()==md.Error.NoError;return s
 doc=ET.parse(O/'seat.xml')
 bal=ET.parse(O/'balance.xml')
 rows=read(O/'seat.mass.json')
 infos={};parts=[];entries={}
 pose={}
 def visit(b,q):
  loc=q+np.fromstring(b.get('pos'),sep=' ')*1000
  for geom in b.findall('geom[@class="art"]'):
   n=geom.get('name')[4:]
   mat=Rotation.from_quat(np.roll(np.fromstring(geom.get('quat'),sep=' '),-1)).as_matrix()
   pose[n]=(mat,loc+1000*np.fromstring(geom.get('pos'),sep=' '))
  for j in b.findall('body'):visit(j,loc)
 visit(doc.find('.//body'),np.zeros(3))
 for group in ['joint','leg','core','neck']:
  defs=read(D/group/'summary.json')
  for k,x in defs.items():
   f=D/group/'print'/(k+'.stl');o=A/'print'/f.name;new=P/'print'/f.name
   pf=getfile(doc,k);st=S/pf
   orig=read(A/'checks/slicing'/(k+'.json'));assert orig['sha256']==sha(o)
   record=data(f)
   dc=orig['mass']-record['mass']
   count=sum(1 for w in rows if w['key']==k)
   accept=bool(x['min_ratio']>=.95 and (dc*count>=.15 or (k=='head_yaw_roll' and dc>=-3.0)) and k!='F03_drive_cheek' and not record['skips'])
   if k in sys.argv:accept=False
   src=f if accept else o
   shutil.copyfile(src,new)
   save(P/'checks/slicing'/(k+'.json'),record if accept else orig)
   if not accept:shutil.copyfile(O/pf,st)
   info=dict(group=group,adopt=accept,n=count,min_ratio=x['min_ratio'],before=orig['mass'],trial=record['mass'],saving=dc*count if accept else 0.,mesh_sha256=sha(f),source_sha256=sha(o),final_sha256=sha(new),file=str(pf),iterations=x['iterations'])
   infos[k]=info
   if not accept:continue
   raw=tm.load(o,process=False);art=tm.load(O/pf,process=False)
   T,match,err=tm.registration.procrustes(raw.vertices,art.vertices,scale=False,reflection=False)
   pe=np.max(np.linalg.norm(match-art.vertices,axis=1));assert pe<.0001,(k,pe)
   y=tm.load(new)
   assert y.is_volume and y.is_watertight and y.body_count==1 and abs(y.bounds[0,2])<.001,(k,y.bounds)
   if group=='neck':
    X=np.array(x['print_to_assembly']);assert abs(T-X).max()<2
    assert sha(f)==x['print_sha256']
    T=X
   m=y.copy().apply_transform(T)
   # Assembly mesh and print can have different vertex orders, keep native CAD coordinates where checked
   src_cad=D/group/'cad'/f.name
   if src_cad.exists():
    u=tm.load(src_cad)
    if u.is_volume and np.max(abs(m.bounds-u.bounds))<.00015 and abs(m.volume-u.volume)<.02:
     from scipy.spatial import cKDTree
     if cKDTree(u.vertices).query(m.vertices)[0].max()<.00015:shutil.copyfile(src_cad,st)
     else:m.export(st)
    else:m.export(st)
   elif group=='neck':
    st=S/'assets/P6G'/f.name;st.parent.mkdir(exist_ok=True);shutil.copyfile(f,st);info['asset']='assets/P6G/'+f.name
   elif group=='joint':shutil.copyfile(D/'joint/trials'/x['tag']/f.name,st)
   else:m.export(st)
   before=tm.load(O/pf);candidate=m if group=='neck' else tm.load(st)
   assert candidate.is_volume and candidate.body_count==1,(k,candidate.is_volume)
   diff=(solid(candidate)-solid(before)).volume();lost=(solid(before)-solid(candidate)).volume()
   info.update(max_alignment_error_mm=pe,added_mm3=diff,removed_mm3=lost,assembly_sha256=sha(st),print_to_mesh=T)
   assert abs(diff-lost+before.volume-candidate.volume)<.01
   print('verified',k,round(diff,2),round(lost,2),flush=True)
   for a in rows:
    if a['key']!=k:continue
    name=a['name'];rot,t=pose[name]
    def props(mesh):
     return rot@mesh.center_mass+t,rot@mesh.moment_inertia@rot.T/mesh.volume*1.e-6
    b0,b1=props(before)
    assert np.linalg.norm(b0-a['com_cad_mm'])<.005,(k,b0,a['com_cad_mm'])
    assert np.max(abs(b1-a['unit_inertia_m2']))<1.e-7,(k,b1)
    b0,b1=props(candidate)
    entries[name]=dict(mass_g=record['mass'],com_cad_mm=b0,unit_inertia_m2=b1,key=k)
 save(D/'changes.json',infos);save(D/'rows.json',entries);save(P/'checks/change.json',infos)
 print('net g',sum(q['saving']for q in infos.values()),'changed',len(entries))
def refresh():
 import mujoco as mj
 sys.path.insert(0,str(S));from rebuild import preload,change
 entries=read(D/'rows.json');infos=read(D/'changes.json')
 for stem in ['seat','balance']:
  doc=ET.parse(O/(stem+'.xml'));rows=read(O/(stem+'.mass.json'));new=copy.deepcopy(rows)
  for row in new:
   if row['name'] not in entries:continue
   k=row['key']
   if str(getfile(doc,k))!=infos[k]['file']:continue
   row.update(entries[row['name']])
  def rotmat(q):
   m=np.empty(9);mj.mju_quat2Mat(m,q);return m.reshape(3,3)
  def quat(m):
   q=np.empty(4);mj.mju_mat2Quat(q,m.ravel());return q
  for k,inf in infos.items():
   if 'asset' not in inf:continue
   X=np.array(inf['print_to_mesh']);doc.find('.//asset/mesh[@name="'+k+'"]').set('file',inf['asset'])
   for g0 in doc.findall('.//geom[@mesh="'+k+'"]'):
    assert g0.get('class')=='art'
    rot=rotmat(np.fromstring(g0.get('quat'),sep=' '))
    t=np.fromstring(g0.get('pos'),sep=' ')
    g0.set('pos',' '.join(map(str,t+rot@X[:3,3]*.001)))
    g0.set('quat',' '.join(map(str,quat(rot@X[:3,:3]))))
  change(doc,new,rows);doc.getroot().set('model','MicroDuck_P6G_'+stem)
  path=S/(stem+'.xml');doc.write(path,encoding='utf-8',xml_declaration=True);save(S/(stem+'.mass.json'),new);preload(path)
  m=mj.MjModel.from_xml_path(str(path));g=sum(a['mass_g']for a in new)
  assert abs(m.body_mass.sum()*1000-g)<.002
  if stem=='seat':
   assert abs(sum(a['mass_g']for a in rows)-g-sum(q['saving']for q in infos.values()))<.002
   save(P/'simulation/seat.mass.json',new);print('weight',g)
if __name__=='__main__':(process if 'geom'in sys.argv else refresh)()
