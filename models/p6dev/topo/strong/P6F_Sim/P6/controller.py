"""P6 offline motion library. Classify at release, veto incompatible transitions."""
from core import D,fwd,read,np
routes=read(D/'policies/routes.json')
with np.load(D/'policies/commands.npz',allow_pickle=False) as z:
 commands={k:z[k] for k in routes}
class Controller:
 def __init__(self,m,d,seat=False):
  a=fwd(d.qpos[3:7])
  self.route=min(routes,key=lambda k:np.linalg.norm(a-routes[k]['initial']))
  self.info=routes[self.route];self.u=commands[self.route];self.base=m.key_ctrl[0].copy()
  if seat:
   self.info=read(D/'probe/routes.json')[self.route]
   with np.load(D/'probe/commands.npz')as z:self.u=z[self.route]
  self.i=0;self.abort=np.linalg.norm(a-self.info['initial'])>.22
 def act(self,d):
  i=self.i;self.i+=1
  l,r=self.info['turn_start'],self.info['rise_start']
  if i==l and r>l and fwd(d.qpos[3:7])[0]<.54:self.abort=True
  if i==r and fwd(d.qpos[3:7])[0]>-.56:self.abort=True
  if self.abort:return self.base.copy(),'reject'
  if i>=len(self.u):return self.base.copy(),'hold'
  if i<100:label='brace' if self.info.get("landing") is not None or self.route in ("fr","fl") else 'settle'
  elif i<l:label='side'
  elif i<r:label='turn'
  else:label='front'
  return self.u[i].copy(),label
