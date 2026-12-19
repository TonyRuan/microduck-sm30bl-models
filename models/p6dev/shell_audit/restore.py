from inspectmesh import *
from scipy.spatial import ConvexHull
sys.path.insert(0,str(P.parent/'agile_hardware/head'))
from build import original,cut
M=md.Manifold
def base(s):
 k='head_'+s
 o=solid(original(k));tools=cut(k);no_slots=max((o-M.batch_boolean(tools[:3],md.OpType.Add)).decompose(),key=lambda p:p.volume())
 old=solid(tr.load(P.parent/f'agile_hardware/head/cad/{k}.stl'))
 return no_slots,old
if __name__=='__main__':
 n,o=base('L')
 for x in [66,71,73,85,89,97,99,101]:
  print('x',x)
  for y in [0.5,2,5,8,10,13,15,20.5,25.8,28.5,31,33,36]:
   hit=n.ray_cast([x,y,430],[x,y,390])
   print(y,[(round(h.position[2],3),round(h.normal[2],3))for h in hit])
