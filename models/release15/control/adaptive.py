from newyaw import *
from feedback import TrimPolicy as T
import sprint as s
class Adaptive(T):
 def reset(self,d):
  super().reset(d);self.steer=0.
 def act(self,d):
  phi=self.p;u=phi[28]
  yaw=np.arctan2(d.xmat[1,3],d.xmat[1,0])*180/np.pi
  alpha=phi[31]; self.steer+=alpha*(yaw-self.steer)
  self.p=phi[:30].copy()
  self.p[28]-=np.clip(self.steer*phi[30],-phi[32],phi[32])
  a=super().act(d)
  self.p=phi
  return a
s.TrimPolicy=Adaptive
if __name__=='__main__':
 vs=[]
 for gain,yawK,alpha in itertools.product([.06,.14,.25,.45],[.13,.20,.24],[.02,.06]):
  v=R.copy();v[21]=yawK
  vs.append(np.r_[v,gain,alpha,.95])
 pool(vs,'adapt',[(1,0,.5),(1,0,.75),(1,10,.75)],1000)
