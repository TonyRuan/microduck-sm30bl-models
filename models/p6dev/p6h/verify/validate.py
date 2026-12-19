"""Reconcile 193 rows, the 83 deposited parts, 16 MJCF body tensors and assembly meshes.
Use the CAD Python interpreter. The compiled MjModel check uses independent verify/compiled.py."""
import hashlib,json,sys,itertools
from pathlib import Path
from collections import Counter
from xml.etree import ElementTree as ET
import numpy as np,trimesh as tm
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from scipy.spatial import ConvexHull
here=Path(__file__).resolve().parent
D=here.parent; V=D.parent/'vol3'; A=D.parent/'alltop'
H=D/'P6H_Sim/P6/simulation';G=A/'P6G_Sim/P6/simulation'; F=D/'P6H_FDM'
read=lambda f:json.loads(f.read_text())
sha=lambda f:hashlib.sha256(f.read_bytes()).hexdigest()
def save(f,d):f.write_text(json.dumps(d,indent=2,allow_nan=False,default=lambda a:a.tolist(),ensure_ascii=False))
def arr(g,a):return np.fromstring(g.get(a),sep=' ')
def pts(m,p):return p@m[:3,:3].T+m[:3,3]
def manifest(base,t):
 xml=ET.parse(base/(t+'.xml'))
 assets={a.get('name'):base/a.get('file')for a in xml.findall('.//asset/mesh')if a.get('file')}
 geoms={};bodies={}
 def visit(b,offset):
  body=b.get('name');p=offset+1000*arr(b,'pos');bodies[body]=(b,p)
  assert b.get('quat','1 0 0 0')=='1 0 0 0'
  for g in b.findall('geom[@class="art"]'):
   k=g.get('mesh');n=g.get('name').removeprefix('vis_');X=np.eye(4)
   X[:3,:3]=Rotation.from_quat(np.roll(arr(g,'quat'),-1)).as_matrix();X[:3,3]=p+arr(g,'pos')*1.e3
   geoms[n]=(body,k,X)
  for child in b.findall('body'):visit(child,p)
 visit(xml.find('worldbody/body'),np.zeros(3))
 return xml,assets,geoms,bodies
def old_transform(k,of):
 orig=A/'P6G_FDM/print'/of.name
 if 'P6G/' in str(of):
  assert sha(of)==sha(orig)
  return np.eye(4)
 x,y=[tm.load(z,process=False).vertices for z in (orig,of)]
 assert x.shape==y.shape,(k,orig,x.shape,y.shape)
 Q,match,e=tm.registration.procrustes(x,y,scale=False,reflection=False)
 assert np.linalg.norm(match-y,axis=1).max()<.0002,(k,e)
 return Q
def source(k,of,raw,selected):
 T=np.eye(4)
 if not selected:
  assert sha(raw)==sha(A/'P6G_FDM/print'/raw.name)
  return old_transform(k,of)
 src={f.stem:f for sub in ['limbs','core','skin','upper','skin/alt'] for f in (V/sub/'cad').glob('*.stl')}[k]
 if k in ('left_thigh','right_thigh','left_shin','right_shin'):src=D/'knee/cad'/raw.name
 assert sha(src.parent.parent/'print'/raw.name)==sha(raw),k
 rec=read((V/'limbs' if src.parent.parent.name=='knee' else src.parent.parent)/'summary.json')[k]
 if 'print_to_assembly' in rec:T=np.array(rec['print_to_assembly'])
 elif 'print_transform' in rec:T=np.linalg.inv(rec['print_transform'])
 else:T=np.array(rec['geometry']['print_to_cad'])
 if 'P6G/' in str(of):T=np.linalg.inv(read(A/'neck/summary.json')[k]['print_to_assembly']) @ T
 return T
def valid_inertia(I):
 assert np.allclose(I,I.T,atol=1e-15)
 e=np.linalg.eigvalsh(I)
 assert e[0]>0 and e[-1]<=np.sum(e[:2])+1e-11,e
 return e
def props(items):
 # Covariance via uncentered second moments; convert back to polar inertia
 ms=np.array([v[0]for v in items])/1000
 c=np.array([v[1]for v in items])/1000
 I=np.array([v[2]for v in items])
 C=np.eye(3)*np.trace(I,axis1=1,axis2=2)[:,None,None]*.5-I
 M=ms.sum();mu=ms@c/M
 S=np.einsum('i,ijk->jk',ms,C)+np.einsum('i,ij,ik->jk',ms,c,c)-M*np.outer(mu,mu)
 return M,mu,np.eye(3)*np.trace(S)-S
def sampling_errors(a,b):
 return max(cKDTree(a).query(b)[0].max(),cKDTree(b).query(a)[0].max())
def sample(f):
 s=read(F/'slicing'/f.with_suffix('.json').name);assert sha(f)==s['sha256'] and not s['skips']
 info=s['moments'];m=tm.load(f)
 assert m.is_volume and m.body_count==1
 assert np.allclose(m.bounds,info['box'],atol=1.e-6)
 assert s['settings']==read(V/'MicroDuck_SM30BL_fit/slicing'/f.with_suffix('.json').name)['settings']
 mass=sum(w for t,w in s['lengths'].items()if t in ['WALL-INNER','WALL-OUTER','SKIN','FILL','GAP-FILL','IRONING'])*np.pi/4*s['settings']['material_diameter']**2*1.27e-3
 assert abs(mass-s['mass'])<1e-8
 assert abs(mass-info['filament_mm']*np.pi/4*1.75**2*1.27e-3)<1.e-6
 c=np.array(info['centroid_mm']);I=np.array(info['unit_inertia_m2'])
 assert (c>=m.bounds[0]).all()and(c<=m.bounds[1]).all()
 valid_inertia(I)
 return m,mass,c,I
def audit(t):
 xml,assets,geoms,bodies=manifest(H,t)
 _,oldfiles,poses,oldb=manifest(G,'seat')
 prior={a['name']:a for a in read(G/'seat.mass.json')}
 rows=read(H/(t+'.mass.json'));assert set(prior)==set(r['name']for r in rows)and len(rows)==len(prior)==193
 report={x['id']:x for x in read(V/'results.json')['parts']}
 printed={k:sample(F/'print'/(k+'.stl'))for k in report}
 counts=Counter();md={};calc={};errs=[];caches={};to_bed={}
 for a in rows:
  n=a['name'];k=a['key'];body=a['body'];b=prior[n]
  assert b['body']==body and b['key']==k
  if k not in printed:
   assert b==a,(n,a,b)
   calc[n]=[b['mass_g'],np.array(b['com_cad_mm']),np.array(b['unit_inertia_m2'])]
   continue
  counts[k]+=1
  assert (body,k)==poses[n][:2]==geoms[n][:2]
  raw,mass,cent,I=printed[k];T=poses[n][2]
  if k not in caches:
   P=source(k,oldfiles[k],F/'print'/(k+'.stl'),report[k]['selected'])
   U=tm.load(assets[k]);assert U.is_volume and U.body_count==1
   local=pts(P,raw.vertices);caches[k]=(P,local,U.vertices)
   md[k]=dict(sliced_g=mass,print_sha256=sha(F/'print'/(k+'.stl')),mesh_sha256=sha(assets[k]),cad_max_error_mm=0,print_centroid_mm=cent,uniform_center_offset_mm=np.linalg.norm(cent-raw.center_mass))
  P,local,u=caches[k];X=T@P;r=X[:3,:3];assert abs(np.linalg.det(r)-1)<1e-6
  Y=np.linalg.inv(geoms[n][2])@T
  key=(k,tuple(Y[:3].round(6).ravel()))
  if key not in to_bed:to_bed[key]=sampling_errors(pts(Y,local),u)
  e=to_bed[key]
  assert e<.0002,(k,e)
  md[k]['cad_max_error_mm']=max(md[k]['cad_max_error_mm'],e)
  c=pts(X,cent);J=r@I@r.T
  errs.append([abs(mass-a['mass_g']),np.linalg.norm(c-a['com_cad_mm']),np.max(np.abs(J-a['unit_inertia_m2']))])
  assert np.all(np.array(errs[-1])<[1.e-6,.0002,5.e-10]),(n,errs[-1])
  calc[n]=[mass,c,J]
 assert dict(counts)=={k:r['n']for k,r in report.items()}and sum(counts.values())==83
 details={}
 for b,(body,p)in bodies.items():
  parts=[calc[a['name']]for a in rows if a['body']==b];M,C,J=props(parts);eig=valid_inertia(J);i=body.find('inertial')
  tensor=arr(i,'fullinertia');wt=J[(0,1,2,0,0,1),(0,1,2,1,2,2)]
  err=[abs(M-float(i.get('mass')))*1000,np.linalg.norm(C*1.e3-p-arr(i,'pos')*1.e3),np.max(abs(tensor-wt))]
  assert np.all(np.array(err)<[1.e-6,.0001,5.e-10]),(b,err)
  details[b]=dict(mass_g=M*1000,com_mm=C*1000,tensor_kg_m2=J,principal_kg_m2=eig,absolute_error_g_mm_kgm2=err)
 M,C,J=props(list(calc.values()))
 printed_g=sum(md[k]['sliced_g']*c for k,c in counts.items())
 out=dict(model=t,xml_sha256=sha(H/(t+'.xml')),print_instances=sum(counts.values()),printed_types=len(counts),n_bodies=len(details),printed_g=printed_g,other_g=M*1000-printed_g,total_g=M*1000,reference_com_mm=C*1000,reference_inertia_kgm2=J,part_max_error_g_mm_m2=np.max(errs,axis=0),body_max_error_g_mm_kgm2=np.max([d['absolute_error_g_mm_kgm2']for d in details.values()],axis=0),max_cad_error_mm=max(to_bed.values()),parts=md,links=details)
 save(here/(t+'_assets.json'),out)
 print(t,{k:v for k,v in out.items()if k not in ('links','parts','reference_inertia_kgm2')})
 return out
if __name__=='__main__':
 if 'pre' in sys.argv:
  _,files,_,_=manifest(G,'seat')
  rows={x['id']:x for x in read(V/'results.json')['parts']}
  for k,r in rows.items():
   f=F/'print'/(k+'.stl')
   try:
    P=source(k,files[k],f,r['selected'])
    if (F/'slicing'/(k+'.json')).exists():sample(f)
    print('ok',k)
   except Exception as e:print('fail',k,repr(e))
 else:
  u,v=[audit(t) for t in ('seat','balance')]
  np.testing.assert_allclose(u['reference_inertia_kgm2'],v['reference_inertia_kgm2'],atol=1e-10)
