"""Motion policy running at 50 Hz using orientation at release and handovers only."""
from pathlib import Path
import numpy as np,sys
H=Path(__file__).resolve().parent
sys.path.insert(0,str(H/'P6'))
from core import fwd,read
routes=read(H/'P6/probe/routes.json')
with np.load(H/'data/control.npz',allow_pickle=False)as f:U={k:f[k]for k in f}
class Controller:
 def __init__(self,m,d,seat=True):
  if not seat:raise ValueError('Use P6B with passive contacts')
  self.base=m.key_ctrl[0].copy();v=fwd(d.qpos[3:7])
  self.route=k=min(routes,key=lambda a:np.linalg.norm(v-routes[a]['initial']))
  self.abort=np.linalg.norm(v-routes[k]['initial'])>.22;self.i=0;self.u=U[k]
  self.direct=k in ('prone','ff')
  self.info=dict(turn_start=len(self.u),rise_start=len(self.u) if self.direct else len(self.u)+140)
  self.log=[]
 def act(self,d):
  i=self.i;self.i+=1
  if not self.abort and i==self.info['turn_start'] and not self.direct:
   g=fwd(d.qpos[3:7]);self.abort=g[0]<.54
   if self.route=='back':
    code=int(np.searchsorted([.164,.25,.325,.343],-g[2]))
    v=U['profiles'][code]
   else:code='side';v=U['swing']
   self.log.append(dict(t=i,up=g,choice=code));self.u=np.vstack((self.u,v));self.info['rise_start']=len(self.u)
  if not self.abort and i==self.info['rise_start']:
   g=fwd(d.qpos[3:7]);self.abort=g[0]>-.80 or abs(g[1])>.26
   self.log.append(dict(t=i,up=g,choice='skip' if self.abort else 'rise'))
   if not self.abort:self.u=np.vstack((self.u,U['rise']))
  if self.abort:return self.base.copy(),'reject'
  if i>=len(self.u):return self.base.copy(),'hold'
  if i<100:phase='brace' if self.route not in ('prone','left') else 'settle'
  elif i<self.info['turn_start']:phase='side'
  elif i<self.info['rise_start']:phase='turn'
  else:phase='front'
  return self.u[i].copy(),phase
