from report import *
from scipy.spatial.transform import Rotation
import xml.etree.ElementTree as et
k='head_yaw_roll';k1='head_roll/F03_drive_cheek';k2='head_yaw/rear_plugs'
G=D.parent/'P6G_Sim/P6'
def bodies():
 a=np.load(G/'geom/hardware.npz')
 for i,(name,j)in enumerate(json.loads(str(a['meta']))):
  if name==k2:plugs=tm.Trimesh(a[f'v{i}'],a[f'f{i}'])
 def vis(label):
  xml=et.parse(G/'simulation/seat.xml')
  g=xml.find(f".//geom[@name='vis_{label.replace('/','__')}']")
  entry=xml.find(f".//mesh[@name='{g.get('mesh')}']")
  v=tm.load(G/'simulation'/entry.get('file'))
  q=Rotation.from_quat(np.roll(np.fromstring(g.attrib['quat'],sep=' '),-1)).as_matrix()
  origin=np.array([44.8724876,-7.18,331.516752])
  return v.apply_transform(np.vstack([np.c_[q,origin+1000*np.fromstring(g.get('pos'),sep=' ')],[0.,0.,0.,1.]]))
 return {k1:vis(k1),k2:plugs,k:vis(k)}
def check():
 B=bodies();o=solid(loadpart(k));s=solid(stl_world(k,D/f'print/{k}.stl'))
 for label,mesh0 in B.items():
  p=solid(mesh0);print(label,mesh0.bounds.tolist(),mesh0.body_count,mesh0.is_volume)
  if label==k:continue
  for tag,m in [('P6F',o),('print',s),('xml',solid(B[k]))]:
   test=p^m;print(label,tag,'gap',p.min_gap(m,1.),'overlap',test.volume(),test.bounding_box(),flush=True)
if __name__=='__main__':check()
