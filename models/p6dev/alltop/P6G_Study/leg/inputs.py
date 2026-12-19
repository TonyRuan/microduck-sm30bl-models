"""Freeze the exact stock files + XML contact samples, without depending on live CAD."""
from anatomy import *
import xml.etree.ElementTree as ET
parts=[f'{s}_{k}' for s in ('left','right') for k in ('thigh','shin','foot')]
def save():
 dst=D/'stock'
 for d in ['print','cad']:(dst/d).mkdir(exist_ok=True,parents=True)
 xml=ET.parse(S/'simulation/seat.xml')
 a={}
 for n in parts:
  data={}
  for i,src in enumerate(paths(n)):
   tag=['print','cad'][i];target=dst/tag/(n+'.stl')
   target.write_bytes(src.read_bytes())
   data[tag]=dict(source=str(src.relative_to(top)),sha256=hashlib.sha256(target.read_bytes()).hexdigest())
  if n.endswith('foot'):
   side=n.split('_')[0]
   def pos(g):return np.fromstring(g.attrib['pos'],sep=' ')*1000
   w=pos(xml.find(f".//geom[@name='vis_{n}']"))
   pts=np.array([pos(xml.find(f".//geom[@name='{side}_sole_{i:02d}']"))-w for i in range(50)])
   data.update(sole_centers_cad_mm=pts.tolist(),sole_radius_mm=.25)
  a[n]=data
 (dst/'source.json').write_text(json.dumps(a,indent=2))
if __name__=='__main__':save()
