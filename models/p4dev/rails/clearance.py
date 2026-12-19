from base import *
sys.path.insert(0,str(R/'MicroDuck_P3_Sim_R1/geom'))
from cadcheck import Guard
G=Guard();objects={n:(j,tm.Trimesh(v,f))for n,j,v,f in G.raw}
def typ(m):return m.bounds.round(3).tolist()
for n in ['left_hip_yaw/fixed_positive_port_heads','right_hip_yaw/fixed_positive_port_heads','right_hip_yaw/fixed_negative_port_heads','left_hip_yaw/fixed_positive_port_shanks','tray_bolts']:
 print(n)
 for m in objects[n][1].split(only_watertight=False):
  if m.is_volume:print(m.centroid.round(3).tolist(),m.bounds.round(2).tolist())
for s in (-1,1):
 print('###',s)
 m=objects['body_L'if s==1 else'body_R'][1]
 for p in np.arange(193,226,3.):
  f=shape(m).slice(float(p));print('z',p)
  for pp in f.to_polygons():
   a=np.array(pp);a=a[(a[:,1]*s>=26)&(a[:,0]>=25)]
   if len(a)>0:print('x',np.round((a.min(0),a.max(0)),2).tolist())
