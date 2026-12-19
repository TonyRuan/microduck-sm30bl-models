from utils import *
for i in [0,1]:
 q=10*i
 near=[k for k,n in enumerate(g.node)if n in (q+1,q+2)]
 for k in near:
  ob=g.objects[k];low=99
  for y in range(-7,8):
   for r in range(-11,12,2) if g.node[k]==q+2 else [0]:
    ob.setTransform(eff(i,y,r));a,p=distance(ob)
    if a<low:low=a;coords=p;pos=(y,r)
  if low<3:print(i,g.names[k],round(low,3),pos,coords.round(2).tolist())
 with np.load(R/'fit_42/training/cad_guard/triangles.npz')as arr:
  v=arr[f'v{keys[i]}']
  print(v.min(0),v.max(0))
for x in [35,37,39,40,41,42,43,45]:
 sec=stock.section(plane_normal=[1,0,0],plane_origin=[x,0,0])
 print('xs',x,[(u[:,1:].min(0).round(1).tolist(),u[:,1:].max(0).round(1).tolist())for u in sec.discrete])
