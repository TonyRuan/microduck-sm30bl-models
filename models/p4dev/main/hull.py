import numpy as np,sys, json
from pathlib import Path
import trimesh as t
from scipy.spatial import ConvexHull
import xml.etree.ElementTree as ET
D=Path(__file__).resolve().parent;K=D.parent/'MicroDuck_SM30BL_P4'
S=D.parents[1]/'MicroDuck_P3_Sim_R1';sys.path.insert(0,str(K/'geom'))
import cadcheck as cc
def hardware():
 z=dict(np.load(S/'geom'/'hardware.npz'))
 meta=json.loads(str(z['meta']));i=132
 p=t.Trimesh(z['v132'],z['f132'])
 nuts=t.util.concatenate([x for x in p.split(only_watertight=False)if x.volume<1000])
 assert len(nuts.faces)==2048
 z['v132']=nuts.vertices;z['f132']=nuts.faces;meta[i][0]='tray_nuts';z['meta']=json.dumps(meta)
 np.savez_compressed(K/'geom/hardware.npz',**z)
def ground(xml):
 g=cc.Guard(xml)
 y=ET.parse(xml);t0=y.find('.//body');parents={c:p for p in y.iter()for c in p};verts=[]
 for geom in y.findall('.//geom'):
  if geom.get('name','').startswith('pack_'):parents[geom].remove(geom)
 for j in range(16):
  b=list(t0.iter('body'))[j];name='floor_'+b.get('name')
  m=y.find(".//asset/mesh[@name='"+name+"']")
  v=np.vstack([vv for k,n,vv,f in g.raw if n==j and not k.startswith('rail_')])
  h=ConvexHull(v);v=np.unique(v[h.vertices],axis=0)
  v=(v-(g.origin if j==0 else g.anchors[j-1]))*.001
  m.set('scale','1 1 1');m.set('vertex',' '.join(str(float(x))for x in v.round(8).ravel()));m.attrib.pop('face',None)
  m.set('maxhullvert',str(len(v)));verts.append(len(v))
  assert b.find("geom[@name='"+name+"']") is not None
 y.write(xml,encoding='utf-8',xml_declaration=True)
 print('Hull',verts,g.n)
if __name__=='__main__':hardware();ground(K/'simulation/balance.xml')
