import numpy as np,sys,json,pathlib
sys.path.insert(0,'train')
from engine import *
from base import U
print([cached(235).actuator(i).name for i in range(15)])
for k,v in U.items():print(k,v.shape)
D=pathlib.Path('../../rise2/P6R/out/paired_new')
for name in POSES:
 for i in range(8):
  tag=name+str(i);j=read(D/(tag+'.json'));c=read(D/(tag+'_cad.json'))
  q=np.load(D/(tag+'.npz'))['qpos']
  g=gravity(q)
  h=lambda u:' '.join('%4d'%int(a*100)for a in u)
  s=' '.join(str(k['t'])+str(k['choice'])+':'+h(k['up'])for k in j['selection'])
  print('%6s'%tag,'v' if j['getup']else 'A'if j['aborted']else 'X',str(c['other']).rjust(4),*(int(j[k]['peak5_head'])for k in ('fall','rise')),round(j['rise']['stop_Nm'],1),h(g[1999]),s,('' if j['getup'] else 'end '+h(g[-1])))
