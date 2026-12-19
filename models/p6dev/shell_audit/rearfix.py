from build_stock import *
from build import box,core
s='L';k='head_L'
o=solid(original(k));tools=cut(k);tools[0]=tools[0]-(box([-36,3,373],[-4,28,430])-core(original(k),1.25))
q=max((o-M.batch_boolean(tools[:3],md.OpType.Add)).decompose(),key=lambda a:a.volume())+toe(1)
patch,_=upper(q,s);m=q+patch+solid(tr.load(D/'lower/added_L.stl'))
fixed=export(m,D/'fixed_L.stl')
def wall(o,x,y):
 return [round(h.position[2],4) for h in o.ray_cast([x,y,425],[x,y,368])]
for z in [solid(src('L')),solid(tr.load(P/'alltop/P6G_Sim/P6/simulation/assets/head_L.stl')),solid(fixed)]:
 print([wall(z,x,y) for x,y in [(-25,12),(-15,9),(-18,12)]])
