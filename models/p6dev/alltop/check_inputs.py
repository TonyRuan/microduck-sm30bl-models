from pathlib import Path
import numpy as np,trimesh as tm,json,xml.etree.ElementTree as et
S=Path('topo/strong/P6F_Sim/P6/simulation')
g=json.load(open(S/'seat.mass.json'))
xml=et.parse(S/'seat.xml')
for p in sorted(Path("topo/strong/P6F_FDM/print").glob('*.stl')):
 k=p.stem;q=[a for a in g if a['key']==k];a=tm.load(p,process=False)
 meshes=[x for x in xml.findall('.//asset/mesh') if k in x.get('file','') and 'col_' not in x.get('file') and 'local_' not in x.get('file')]
 print(k,len(q),end=' ')
 for x in meshes[:2]:
  f=S/xml.find('compiler').get('meshdir','')/x.get('file');b=tm.load(f,process=False);print(x.get('file'),len(b.vertices),len(a.vertices),end=' ')
  if len(a.vertices)==len(b.vertices):
   T,v,err=tm.registration.procrustes(a.vertices,b.vertices,scale=False,reflection=False)
   print(round(np.linalg.norm(v-b.vertices,axis=1).max(),6),end=' ')
 print('')
print(str(next(s for s in g if 'F01' in s['key']))[:560])
