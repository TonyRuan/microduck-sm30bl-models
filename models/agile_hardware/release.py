"""Collect the two manufacturing candidates, separate from CAD poses and MuJoCo assets."""
from pathlib import Path
import numpy as np, trimesh as tm, manifold3d as md
import json,zipfile,csv,shutil,hashlib,xml.etree.ElementTree as ET
from collections import Counter
D=Path(__file__).resolve().parent;R=D.parent;B=R/'fit_42/print';O=D/'kit'
load=lambda p:json.loads(p.read_text())
def cp(src,dst):
 dst.parent.mkdir(parents=True,exist_ok=True);shutil.copyfile(src,dst)
def csvwrite(p,lines):
 with p.open('w',encoding='utf-8-sig',newline='') as o:csv.writer(o).writerows(lines)
def table(p):return list(csv.reader(p.open(encoding='utf-8-sig')))
prints={p.stem:p for p in (B/'STL').glob('*/*.stl')}
for group in ('joint','frame','head','pod'):
 for p in (D/group/'print').glob('*.stl'):prints[p.stem]=p
prints['face']=R/'weight_review/surface/face_low.stl'
profiles={p[1]:p[11] for p in table(R/'weight_review/slice/parts.csv')[1:]}
def settings(k):
 if k in ['lower_bill','head_R','head_L']:return [2,3,'12%','50° 全域，10 圈 brim']
 if 'foot' in k or k=='face' or k.startswith('pod_'):return [4,4,'25%','关']
 if k.startswith('body_'):return [4,4,'15%','50° 全域，10 圈 brim']
 return [5,4,'约 66.7%' if k.endswith(('yaw_roll','roll_pitch')) and k.startswith(('left','right')) else '35%','50° 全域，10 圈 brim']
parts={};wg={};meshes={}
for key in ['full','pod']:
 data=load(D/'model'/(key+'.json'))
 parts[key]=Counter(a['key']for a in data if a['sliced'])
 wg.update({a['key']:a['mass_g']for a in data if a['sliced']})
 doc=ET.parse(D/'model'/(key+'.xml'))
 for a in doc.findall('asset/mesh'):
  src=(D/'model'/a.get('file')).resolve()
  dst=O/'simulation/assets'/src.name
  if dst.name in meshes:assert meshes[dst.name]==src
  meshes[dst.name]=src
  cp(src,dst);a.set('file','assets/'+dst.name)
 doc.write(O/'simulation'/(key+'.xml'),encoding='utf-8',xml_declaration=True)
 cp(D/'model'/(key+'.json'),O/'simulation'/(key+'_masses.json'))
 cp(D/('forward' if key=='full' else 'diagnostic')/(key+'.npz'),O/'simulation'/(key+'.npz'))
 cp(D/('forward' if key=='full' else 'diagnostic')/(key+'.json'),O/'simulation'/(key+'_walk.json'))
lines=[['打印文件','15轴数量','11轴数量','预估单件净重g','墙数','顶底各层','网格填充','支撑','落床包围盒mm','SHA256']]
for k in sorted(wg):
 a,b=parts['full'][k],parts['pod'][k]
 cat='common' if a and b else ('full15' if a else 'pod11')
 fn=O/'print'/cat/(k+'.stl');cp(prints[k],fn)
 v=tm.load(fn);assert v.is_volume and v.body_count==1 and abs(v.bounds[0,2])<.002,(k,v.is_volume,v.body_count,v.bounds)
 lines.append([str(fn.relative_to(O)),a,b,round(wg[k],4),*settings(k),' × '.join('%.2f'%e for e in v.extents),hashlib.sha256(fn.read_bytes()).hexdigest()])
csvwrite(O/'打印件清单.csv',lines)
for i,label in enumerate(['full','pod']):
 assert sum(p[1+i]for p in lines[1:])==(83,61)[i]
 print(label,len(parts[label]),sum(p[1+i]*p[3]for p in lines[1:]))
rows=[['项目','规格','15轴','11轴','单位']]
v11=[11]*6+[15,96,44,44,22,22,161,22,22,0,2]
for x,count in zip([x for x in table(B/'整机BOM.csv') if x[0] in ('成品件','紧固件','布线及固定')],v11):rows.append([x[1],x[2],x[4],count,x[5]])
rows.extend([['M3×10 低圆头','头径≤5.7，厚≤1.65，用于轻头面板和喙',0,6,'颗'],['电控、电池及连接','两版均预留250g，另含每个舵机的线束估算，需实配实称',1,1,'套']])
csvwrite(O/'五金清单.csv',rows)
sm=table(B/'接口装配次序.csv')
for label in ['full15','pod11']:
 use=[row[:8]for row in sm if row[0] not in ('38','39','40') and (label=='full15' or row[0] in [str(i)for i in range(12,35)]+['31A',sm[0][0]])]
 if label=='pod11':
  use[1:1]=[['P1','', 'pod_face + pod_bill','pod_hood','',0,'1 0 0','背侧装六枚六角螺母，正面装六枚 M3×10'],['P2','11','pod_hood','neck_pitch','fixed+',4,'1 0 0','低圆头，先在正侧 F01 预置四枚螺母，负侧不装外接板及螺钉']]
 assert sum(int(p[5]) for p in use[1:])==(144 if label=='full15' else 96)
 csvwrite(O/('装配顺序_'+label+'.csv'),use)
for p in (R/'fit_42/training/licenses').glob('*'):cp(p,O/'licenses'/p.name)
# A bed containing both the common parts of one left ankle and gauges. The mounting witness is a section of the actual part.
for p in (B/'fit').glob('*.stl'):cp(p,O/'gauges'/p.name);prints[p.stem]=p
hood=tm.load(prints['pod_hood'])
h=md.Manifold(md.Mesh(np.asarray(hood.vertices,np.float32),np.asarray(hood.faces,np.uint32)))
r=(h^md.Manifold.cube([180,24,5]).translate([-1,-.01,-.01])).to_mesh()
gauge=tm.Trimesh(r.vert_properties[:,:3],r.tri_verts);gauge.apply_translation(-gauge.bounds[0]);assert gauge.is_volume
prints['P4_neck_test']=O/'gauges/P4_neck_test.stl';gauge.export(prints['P4_neck_test'])
coords=[('left_foot',12,12),('F01_fixed_saddle',111,12),('F02_moving_fork',164,12),('left_shin',12,91),('F03_drive_cheek',78,91),('F04_bearing_cover',116,91),('G1_ear_spacing',155,91),('G2_horn_PCD',116,119),('FIT_coupon',12,143),('P4_neck_test',155,161)]
scene=tm.Scene();bb=[];weights=[];masses=[];lookup={}
for key,x,y in coords:
 obj=tm.load(prints[key]);assert obj.is_volume
 obj.apply_translation(-obj.bounds[0]+[x+8,y+10,0]);bb.append(obj.bounds[:,:2]);weights.append(obj.volume)
 if key in wg:masses.append(wg[key])
 scene.add_geometry(obj,node_name=key,geom_name=key)
 lookup[key]=obj
gaps=[np.max(np.maximum(a[0]-b[1],b[0]-a[1]))for i,a in enumerate(bb)for b in bb[i+1:]]
assert min(gaps)>10 and np.min(bb)>10 and np.max(bb)<210
path=O/'left_ankle_and_gauges.3mf'
scene.export(path)
# Supply object names in core XML, even when a slicer ignores the scene graph.
with zipfile.ZipFile(path) as z:a={f:z.read(f)for f in z.namelist()}
file=next(f for f in a if f.lower().endswith('.model'))
doc=ET.fromstring(a[file]);ns=doc.tag.split('}')[0][1:];ET.register_namespace('',ns)
obs=[o for o in doc.findall('.//{*}object') if o.find('{*}mesh') is not None]
assert len(obs)==len(coords)
for o,(key,*_) in zip(obs,coords):
 assert len(o.find('{*}mesh/{*}triangles'))==len(lookup[key].faces)
 o.set('name',key)
a[file]=ET.tostring(doc,encoding='utf-8',xml_declaration=True)
with zipfile.ZipFile(path,'w',compression=zipfile.ZIP_DEFLATED)as z:
 for f,b in a.items():z.writestr(f,b)
s=tm.load_scene(path)
reloaded=s.dump()
assert len(reloaded)==10 and all(v.is_volume for v in reloaded)
np.testing.assert_allclose(sorted(weights),sorted(v.volume for v in reloaded),rtol=2e-5)
for k,v in lookup.items():assert min(np.max(abs(p.bounds-v.bounds)) for p in reloaded)<.001
print('plate',s.bounds,min(gaps),sum(masses),'meshes',len(meshes))
