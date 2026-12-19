import sys
sys.path.insert(0,'.')
from holdout import *
from side_policy import Controller
e=next(x for x in cases() if x['tag']=='left1_unseen')
m=model(e['g'],e['mu']);d=setup(m,'left',e['pitch'],e['roll'])
from fast import fast
import copy
buf=np.zeros((20,8))
k=e['lag'];cap=LIMIT*e['ratio']
for i in range(round(50*e['wait'])):fast(m,d,m.key_ctrl[0],buf,k,cap)
def check(u,g=None):
 h=copy.copy(d);pi=Controller(m);pi.reset(h);pi._select(h)
 if g is not None:pi.transfer=np.clip(pi.origin+(pi.transfer-pi.origin)*g,*m.actuator_ctrlrange.T)
 mx=0;head=0
 for i in range(180):
  fast(m,h,pi.act(h),buf,k,cap)
  head=max(head,buf[:,5].max());mx=max(mx,buf[:,1].max()/RAD)
  if pi.done or pi.failed:break
 print(u,i,pi.done,np.round(fwd(h.qpos[3:7]),4),round(head),round(mx,3),flush=True)
for g in [1.,.5,1.3,1.8,-.7,-1.4,.78,2.3,-2.]:check(g,g)
