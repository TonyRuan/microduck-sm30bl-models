from common import *
import numpy as np, zipfile, trimesh as tm, collections
from functools import lru_cache
from slice import sliceone,ThreadPoolExecutor
from xml.sax.saxutils import escape
@lru_cache(None)
def mesh(k):
 v=tm.load(out(k));assert v.is_volume and v.body_count==1 and abs(v.bounds[0,2])<.001
 return v
f1,f2,f3,f4=[k for k in num if k.startswith('F0')]
# Y increases toward back of print bed. All coordinates in mm.
def group(n):
 offset=0 if n==4 else 0
 return [(f1,j*52,0)for j in range(n)]+[(f2,j*39,69)for j in range(n)]+[(f3,j*37.5,144.5)for j in range(n)]+[(f4,39*n,69+i*28)for i in range(n//2)]+[(f4,n*37.5+28*j,144.5,True)for j in range(n//2)]
plates={
 '00_fit':(1,'量规',[(gauge[0],0,0),(gauge[1],95,0),(gauge[2],0,32)]),
 '01_ankle':(1,'单轴与左小腿',[(f1,0,0),(f2,52,0),(f3,91,0),(f4,91,49),('left_shin',128,0)]),
 '02_feet':(1,'左右脚掌与面板',[('left_foot',0,0),('right_foot',100,0),('face',23.2,80)]),
 '03_hips':(1,'左右髋桥',[('left_yaw_roll',0,0),('right_yaw_roll',0,100),('left_roll_pitch',126,0),('right_roll_pitch',126,95)]),
 '04_core':(1,'腰梁与后托',[('trunk',0,0),('rear_tray',0,116)]),
 '05_joints4':(3,'四套单轴件',group(4)),
 '06_joints2':(1,'两套单轴件',group(2)),
 '07_legs':(1,'大腿与右小腿',[('left_thigh',0,0),('right_thigh',105,0),('right_shin',0,84)]),
 '08_neck':(1,'头部内架与颈杆',[('head_carrier',0,0),('head_pitch_yaw',103,26.51),('head_yaw_roll',23.128,98.346),('neck_front',0,160),('neck_rear',103.2,164.32)]),
 '09_body':(1,'躯壳',[('body_L',0,0),('body_R',0,83)]),
 '10_bill':(1,'活动下喙',[('lower_bill',0,0)]),
 '11_head_L':(1,'左头壳',[('head_L',0,0)]),
 '12_head_R':(1,'右头壳',[('head_R',0,0)])}
profiles={'face15':'3墙 · 3层 · 15% · 无支撑','thin15':'3墙 · 4层 · 15% · 支撑','fit35':'5墙 · 4层 · 35% · 无支撑','grid35':'5墙 · 4层 · 35% · 支撑','hip67':'5墙 · 4层 · 66.7% · 支撑','flat25':'4墙 · 4层 · 25% · 无支撑','skin15':'4墙 · 4层 · 15% · 支撑','shell12':'2墙 · 3层 · 12% · 支撑'}
def mf(file,things):
 # Core geometry with named items and absolute bed coordinates, no slicer project metadata.
 keys=sorted(set(k for k,v in things))
 with zipfile.ZipFile(file,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=3)as z:
  z.writestr('[Content_Types].xml','''<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>''')
  z.writestr('_rels/.rels','''<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>''')
  with z.open('3D/3dmodel.model','w')as f:
   def put(x):f.write(x.encode())
   put('<?xml version="1.0" encoding="UTF-8"?>\n<model unit="millimeter" xml:lang="zh-CN" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02"><metadata name="Title">SM30BL P6 / '+file.stem+'</metadata><resources>\n')
   for i,(k,v)in enumerate(things,1):
    label=k+'_'+str(i)
    put(f'<object id="{i}" type="model" name="{label}"><mesh><vertices>\n')
    put(''.join('<vertex x="%.9f" y="%.9f" z="%.9f"/>\n'%tuple(a)for a in v.vertices))
    put('</vertices><triangles>\n')
    put(''.join('<triangle v1="%d" v2="%d" v3="%d"/>\n'%tuple(a)for a in v.faces))
    put('</triangles></mesh></object>\n')
   put('</resources><build>'+''.join(f'<item objectid="{i}"/>'for i in range(1,len(things)+1))+'</build></model>')
def make(k):
 count,cn,layout=plates[k];objects=[]
 for name,x,y,*turn in layout:
  v=mesh(name).copy()
  if turn:v.apply_transform(np.array([[0,-1,0,0],[1,0,0,0],[0,0,1,0],[0,0,0,1]]))
  v.apply_translation([x,y,0]-v.bounds[0]);objects.append((name,v))
 upper=np.max([v.bounds[1,:2]for _,v in objects],0)
 adj=110-upper/2;assert min(adj)>7.8,(k,adj)
 for _,v in objects:v.apply_translation([*adj,0])
 pf=set(profile(z) for z,_ in objects);assert len(pf)==1
 bounds=[v.bounds[:,:2]for _,v in objects]
 gap=min([np.max(np.maximum(a[0]-b[1],b[0]-a[1]))for i,a in enumerate(bounds)for b in bounds[i+1:]],default=None)
 assert gap is None or gap>=12,(k,gap)
 file=L/(k+'.3mf')
 identifiers=[dict(type=name,bounds=v.bounds.tolist(),sha256=sha(out(name)),triangles=len(v.faces))for name,v in objects]
 rec=dict(id=k,label=cn,count=count,objects=identifiers,gap=gap,margin=min(adj),profile=pf.pop())
 stat=D/'bed'/(k+'.json')
 if stat.exists() and file.is_file() and read(stat)['objects']==identifiers and read(stat)['sha256']==sha(file):return read(stat)
 mf(file,objects)
 bed=tm.util.concatenate([v for _,v in objects]);bed.export(D/'bed/print'/(k+'.stl'))
 rec['sha256']=sha(file)
 write(stat,rec);print('made',k,len(objects),min(adj),gap,flush=True)
 return rec
def verify(k):
 p=read(D/'bed'/(k+'.json'));fn=L/(k+'.3mf')
 assert sha(fn)==p['sha256']
 from xml.etree import ElementTree as ET
 with zipfile.ZipFile(fn) as z:
  assert z.testzip() is None
  root=ET.fromstring(z.read('3D/3dmodel.model'));assert root.attrib['unit']=='millimeter'
  ids=[i.attrib['objectid'] for i in root.findall('{*}build/{*}item')]
  assert len(ids)==len(p['objects']) and len(set(ids))==len(ids)
  allparts=[]
  for o in root.findall('{*}resources/{*}object'):
   assert o.attrib['id'] in ids
   verts=np.array([[float(v.attrib[q]) for q in 'xyz'] for v in o.findall('{*}mesh/{*}vertices/{*}vertex')])
   faces=np.array([[int(v.attrib['v'+q]) for q in '123'] for v in o.findall('{*}mesh/{*}triangles/{*}triangle')])
   allparts.append(tm.Trimesh(verts,faces,process=False))
  assert len(allparts)==len(p['objects'])
 for row in p['objects']:
  match=next(v for v in allparts if np.max(np.abs(v.bounds-row['bounds']))<.0001)
  assert match.body_count==1 and match.is_volume and len(match.faces)==row['triangles']
  m=mesh(row['type'])
  # Each object must match the released STL after a bed translation and optional 90 degree rotation.
  assert abs(match.volume/m.volume-1)<2.e-5
  vv=m.triangles-m.bounds[0]
  if np.max(abs(match.extents-m.extents))>.001:
   vv=vv[:,:,[1,0,2]].copy();vv[:,:,0]=m.extents[1]-vv[:,:,0]
  np.testing.assert_allclose(match.triangles-match.bounds[0],vv,atol=.00005)
 print('checked',k,flush=True)
def generate():
 stats=[make(x)for x in plates]
 q=collections.Counter(a['type']for p in stats[1:]for a in p['objects']for _ in range(p['count']))
 assert q==num and sum(q.values())==83
 write(E/'plates.json',stats)
if __name__=='__main__':
 if 'verify'in sys.argv:
  for k in plates:verify(k)
 elif 'slice'in sys.argv:
  with ThreadPoolExecutor(2)as w:list(w.map(sliceone,plates))
 else:generate()
