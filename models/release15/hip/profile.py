from utils import *
with np.load(R/'fit_42/training/cad_guard/triangles.npz')as arr:
 for i in [0,1]:
  ip=g.names.index(sides[i]+'_hip_roll/rear_plugs');vs=arr[f'v{ip}']
  print('plugs',vs.min(0),vs.max(0),g.node[ip])
  for y in [0,-5,-6,-7,-8]:
   trans=rot(i*10,y*(-1)**i);v=tm.transform_points(vs,trans);obj=g.objects[ip]
   obj.setTransform(eff(i,y*(-1)**i,0));print(y,v.min(0),v.max(0),distance(obj))
for x in [-26,-24,-22,-20,-18]:
 sec=stock.section(plane_normal=[1,0,0],plane_origin=[x,0,0]);print('xs',x,[(u[:,1:].min(0).round(1).tolist(),u[:,1:].max(0).round(1).tolist())for u in sec.discrete])
sys.path.insert(0,str(R/'fit_42/print/audit'))
from bolt_access import ports
print([p for k,p in ports()if k=='trunk'])
