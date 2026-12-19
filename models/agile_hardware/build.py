"""Reweigh the printed BOM, transform local CAD inertias to world axes, rebuild model variants."""
import json,os
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np,trimesh as tm
D=Path(__file__).resolve().parent
R=D.parent
T=R/'fit_42/training/model'
O=D/'model'
load=lambda p:json.loads(p.read_text())
dump=lambda p,x:p.write_text(json.dumps(x,ensure_ascii=False,indent=2))
fmt=lambda a:' '.join('%.13g'%v for v in a)
base=load(T/'mass_table.json')
param=load(T/'parameters.json')
parts={p['name']:p for p in load(R/'fit_42/assembly/parts.json')}
grams=load(R/'weight_review/evaluation/one_face_grams.json')['one_face_keep_hips']
replacements={}
for f in ('head','joint','frame'):
 for k,g in load(D/f/'mass.json').items():
  grams[k]=g;replacements[k]=D/f/'cad'/(k+'.stl')
f=R/'weight_review/surface'
p=load(f/'check.json')
a,b,c=p['bed_offset']
face=tm.load(f/'face_low.stl').apply_transform([[0,0,1,130],[1,0,0,a],[0,1,0,b],[0,0,0,1]])
np.testing.assert_allclose(face.center_mass,p['com_cad_mm'],atol=1e-4)
replacements['face']=O/'face.stl';face.export(replacements['face'])
grams['face']=load(D/'pod/pod_face.json')['mass']
for k in ['pod_face','pod_hood','pod_bill','pod_hardware']:
 replacements[k]=D/'pod/cad'/(k+'.stl')
 grams[k]=load(D/('pod/'+k+'.json'))['mass'] if k!='pod_hardware' else 6*1.15
new={k:tm.load(v) for k,v in replacements.items()}
anchor=lambda b:np.asarray(param['joints'][b[:-5]]['anchor_CAD_mm'] if b!='torso' else param['neutral_root_cad_mm'])*.001
def props(mesh):
 return dict(com_cad_mm=mesh.center_mass.tolist(),unit_inertia_m2=(mesh.moment_inertia/mesh.volume*1e-6).tolist())
def group(tab,body):
 rows=[x for x in tab if x['body']==body]
 w=np.array([x['mass_g']*.001 for x in rows])
 p=np.array([x['com_cad_mm'] for x in rows])*.001
 com=w@p/w.sum()
 I=sum(m*(np.array(a['unit_inertia_m2'])+np.eye(3)*(u@u)-np.outer(u,u)) for m,u,a in zip(w,p-com,rows))
 return w.sum(),com,I
def table(pod):
 out=[]
 for src in base:
  r=src.copy();n,k=r['name'],r['key']
  if k in ['eye_ring','lamp_blank','camera_blank']: continue
  if pod and (n.startswith(('head_pitch__','head_yaw__','head_roll__','mouth__')) or r['body'] in ['head_roll_link','head_pitch_link','head_yaw_link','mouth_link'] or k in ['neck_front','neck_rear']):continue
  if r['sliced']:
   r['mass_g']=grams[k]
   if k in new:r.update(props(new[k].copy().apply_transform(parts[n]['matrix'])))
  if pod and n=='neck_pitch__fasteners_fixed':
   # Remove only the unused negative port group. Its original lumped rotational inertia is an estimate.
   x=3.638336696318007;w=r['mass_g'];r['mass_g']-=x
   r['com_cad_mm']=((np.array(r['com_cad_mm'])*w-x*np.array([33.35902,-3,228.247952]))/(w-x)).tolist()
  out.append(r)
 if pod:
  for k in new:
   if k.startswith('pod_'):out.append(dict(name=k,body='neck_pitch_link',key=k,sliced=k!='pod_hardware',mass_g=grams[k],**props(new[k])))
 return out
def build(label,pod):
 tab=table(pod);dump(O/(label+'.json'),tab)
 doc=ET.parse(R/'duck_torque/run/original.xml');root=doc.getroot()
 root.set('model','SM30BL_'+label)
 valid={x['name'] for x in tab}
 neck=doc.find('.//body[@name="neck_pitch_link"]')
 if pod:
  neck.remove(neck.find('body'))
  for a in list(doc.find('actuator'))[6:10]:doc.find('actuator').remove(a)
  key=doc.find('.//key')
  for k,n in [('ctrl',6),('qpos',13)]:
   w=key.get(k).split();key.set(k,' '.join(w[:n]+w[n+4:]))
  for k,color in zip(['pod_hood','pod_face','pod_bill','pod_hardware'],['.86 .84 .78 1','.03 .135 .166 1','.99 .39 .03 1','.22 .25 .27 1']):
   ET.SubElement(doc.find('asset'),'mesh',name=k,scale='.001 .001 .001',maxhullvert='96')
   ET.SubElement(neck,'geom',{'name':'vis_'+k,'mesh':k,'class':'art','rgba':color,'pos':fmt(-anchor('neck_pitch_link'))})
  for name,x,size in [('hood',[20.36,0,318.7],[55.5,73.6,44.7]),('bill',[98.86,0,282],[23.1,57,7]),('plate',[74.1,-3,246],[1.75,11,28.25]),('face',[77.66,0,325.4],[1.8,70.2,34.4])]:
   ET.SubElement(neck,'geom',{'class':'proxy','name':'col_pod_'+name,'type':'box','size':fmt(np.array(size)*.001),'pos':fmt(np.array(x)*.001-anchor('neck_pitch_link'))})
 for body in doc.findall('.//body'):
  name=body.get('name')
  if body.find('inertial') is None: continue
  m,c,I=group(tab,name)
  assert min(np.linalg.eigvalsh(I))>0
  node=body.find('inertial');node.attrib.clear()
  node.attrib.update(mass=fmt([m]),pos=fmt(c-anchor(name)),fullinertia=fmt(I[[0,1,2,0,0,1],[0,1,2,1,2,2]]))
  for g in body.findall('geom'):
   s=g.get('name','')
   if (s.startswith('vis_') and s[4:] not in valid) or (pod and s in ['case_head_pitch','col_neck_rear','col_neck_front']):body.remove(g)
 used={g.get('mesh') for g in doc.findall('.//geom')}
 for a in doc.findall('asset/mesh'):
  k=a.get('name')
  if k not in used:doc.find('asset').remove(a)
  elif k in new:a.set('file',os.path.relpath(replacements[k],O))
 gs={g.get('name') for g in doc.findall('.//geom')}
 pairs=doc.find('contact')
 for a in list(pairs):
  if a.get('geom1') not in gs or a.get('geom2') not in gs:pairs.remove(a)
 if pod:
  for g in sorted(gs-{None}):
   if not g.startswith(('col_','case_')) or g.startswith(('col_pod_','case_neck_pitch')):continue
   for n in ['hood','face','bill','plate']:
    a=ET.SubElement(pairs,'pair',dict(pairs[0].attrib));a.set('geom1',g);a.set('geom2','col_pod_'+n)
 ET.indent(root);doc.write(O/(label+'.xml'),encoding='utf-8',xml_declaration=True)
 print(label,len(tab),sum(x['mass_g'] for x in tab),sum(x['mass_g'] for x in tab if x['sliced']),sum(x['sliced'] for x in tab),len(used),len(pairs))
for b,v in param['rigid_bodies'].items():
 m,c,I=group(base,b)
 np.testing.assert_allclose(c,v['com_cad_m'],atol=2e-7)
 np.testing.assert_allclose(I,v['inertia_about_com_kg_m2'],atol=1e-7)
build('full',False);build('pod',True)
