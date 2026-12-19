from prepare import *
import sys,os,numpy as np,trimesh as tm
import xml.etree.ElementTree as et
from scipy.spatial.transform import Rotation as Rot
from scipy.spatial import cKDTree,ConvexHull
S=H/'P6/simulation';O=G/'P6/simulation'
sys.path.insert(0,str(S));sys.path.insert(0,str(S.parent/'geom'))
from rebuild import massprops,change
from cadcheck import Guard
arr=lambda a:np.fromstring(a,sep=' ')
vec=lambda v:' '.join(map(str,v))
def asset(doc,k):return doc.find(f'.//asset/mesh[@name="{k}"]')
def trans(g,base):
 M=np.eye(4);M[:3,:3]=Rot.from_quat(np.roll(arr(g.get('quat')),-1)).as_matrix()
 M[:3,3]=base+1000*arr(g.get('pos'))
 return M
def locate(doc):
 res={}
 def visit(b,p0):
  origin=p0+1000*arr(b.get('pos'))
  for f in b.findall('geom[@class="art"]'):
   n=f.get('name')[4:];res[n]=(origin,f,trans(f,origin))
  for c in b.findall('body'):visit(c,origin)
 visit(doc.find('.//body'),np.zeros(3));return res
def entries():
 return {x['id']:x for x in read(V/'results.json')['parts']}
def partdata():
 doc=et.parse(O/'seat.xml');db={}
 for k,x in entries().items():
  fname=k+'.stl';org=asset(doc,k).get('file');art=O/org;src=F/'print'/fname
  data=read(F/f'slicing/{k}.json')
  assert data['sha256']==sha(src)
  a=tm.load(src)
  if x['selected']:
   cand=next(V/b for b in ['limbs','core','upper','skin/alt','skin'] if (V/b/'cad'/fname).exists())
   u=read(cand/'summary.json')[k];cad=cand/'cad'/fname
   if k in ['left_shin','right_shin','left_thigh','right_thigh']:cad=D/'knee/cad'/fname
   else:assert sha(cad)==x['cad']and sha(src)==x['sha']
   if cand.name=='core':T=np.linalg.inv(u['print_transform'])
   elif 'print_to_assembly'in u:T=np.asarray(u['print_to_assembly'])
   else:T=np.asarray(u['geometry']['print_to_cad'])
  else:
   cad=art
   T=tm.registration.procrustes(tm.load(src,process=False).vertices,tm.load(cad,process=False).vertices,scale=False,reflection=False)[0]
  dest=org
  # The three earlier bridge files are in print frames. For a changed one, undo that local frame.
  correction=np.eye(4)
  if 'P6G/' in org and x['selected']:
   correction=np.linalg.inv(read(P/'alltop/neck/summary.json')[k]['print_to_assembly'])
   dest='assets/P6I/'+fname
  if 'P6G/' in dest:dest=dest.replace('P6G/','P6I/')
  (S/dest).parent.mkdir(exist_ok=True,parents=True);shutil.copyfile(cad,S/dest)
  b=tm.load(S/dest)
  aa=a.copy().apply_transform(T)
  err=max(cKDTree(aa.vertices).query(b.vertices)[0].max(),cKDTree(b.vertices).query(aa.vertices)[0].max())
  assert err<.0002 and aa.is_volume and b.is_volume and np.linalg.det(T[:3,:3])>.99999,(k,err)
  m=data['moments']
  C=T[:3,:3]@m['centroid_mm']+T[:3,3]
  I=T[:3,:3]@m['unit_inertia_m2']@T[:3,:3].T
  dif=np.linalg.norm(C-b.center_mass)
  print(k,'dCOM',round(dif,4),'err',round(err,6),flush=True)
  assert np.all((C>b.bounds[0])&(C<b.bounds[1])) and np.linalg.eigvalsh(I).min()>0
  db[k]=dict(mass_g=data['mass'],print_to_mesh=T,correction=correction,centroid_mm=C,unit_inertia_m2=I,print_sha=sha(src),cad_sha=sha(S/dest),dest=dest,registration_mm=err,uniform_shift_mm=dif)
 save(H/'data/parts.json',db)
 return db
def convert():
 db=partdata()
 doc=et.parse(O/'seat.xml')
 old=read(O/'seat.mass.json');new=read(O/'seat.mass.json')
 loc=locate(doc);assert len({a['key'] for a in old if a['sliced']})==27
 for k,item in db.items():asset(doc,k).set('file',item['dest'])
 for row in new:
  if not row['sliced']:continue
  k=row['key'];info=db[k];origin,g,mt=loc[row['name']];assert g.get('mesh')==k
  X=mt@info['correction'];R=X[:3,:3]
  if not np.allclose(X,mt):
   g.set('pos',vec((X[:3,3]-origin)*.001));g.set('quat',vec(np.roll(Rot.from_matrix(R).as_quat(),1)))
  row.update(mass_g=info['mass_g'],com_cad_mm=(R@info['centroid_mm']+X[:3,3]).tolist(),unit_inertia_m2=(R@info['unit_inertia_m2']@R.T).tolist())
 change(doc,new,old)
 doc.write(S/'seat.xml')
 guard=Guard(S/'seat.xml',exact=True)
 # Link-wise contact convex hulls. Preserve sole contacts as independent ground probes.
 hulls={}
 for j,name in enumerate(['torso']+[n+'_link'for n in guard.joints]):
  v=np.vstack([guard.surf[i]for i,n in enumerate(guard.names)if guard.node[i]==j and n not in ['left_foot','right_foot']])
  off=guard.origin if not j else guard.anchors[j-1]
  v=np.unique(np.round(v-off,6),axis=0)
  pts=v[ConvexHull(v).vertices];node=asset(doc,'floor_'+name)
  assert node.get('scale')=='1 1 1'
  orig=arr(node.get('vertex')).reshape(-1,3)*1e3
  hulls[name]=dict(n=len(pts),old_n=len(orig),limits=[pts.min(0),pts.max(0)],prev=[orig.min(0),orig.max(0)])
  node.set('vertex',vec(np.round(pts*.001,9).ravel()))
 save(H/'data/floor.json',hulls)
 agg={}
 for name in [b.get('name') for b in doc.findall('.//body')]:
  def report(items):
   m,c,I=massprops([a for a in items if a['body']==name]);return dict(mass_g=m*1e3,com_cad_mm=c*1000,inertia_kg_m2=I)
  agg[name]={'P6G':report(old),'P6I':report(new)}
 save(H/'data/links.json',agg)
 for stem in ['seat','balance']:
  doc.getroot().set('model','MicroDuck_P6I_'+stem)
  doc.write(S/(stem+'.xml'),encoding='utf-8',xml_declaration=True)
  save(S/(stem+'.mass.json'),new)
 print('total',sum(r['mass_g']for r in new),'prints',sum(r['mass_g']for r in new if r['sliced']))
if __name__=='__main__':convert()
