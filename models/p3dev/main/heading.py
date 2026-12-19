from regular import *
import feedback
class Turn(TrimPolicy):
 scale=.01
 def reset(self,d):
  super().reset(d);self.I=0
 def act(self,d):
  self.I+=self.heading_deg*self.dt
  raw=self.p[28]
  self.p[28]-=np.clip(self.I*self.scale,-.58,.58)
  y=super().act(d);self.p[28]=raw
  return y
def worker(t):
 import regular
 x,h,g=t;regular.r=Turn(regular.m);regular.r.scale=g
 return [g,h,quick((x,(h,1.,0),25.))]
if __name__=='__main__':
 xs=read(S/'tuned.json')['parameters']
 with mp.Pool(3,initializer=start,initargs=('balance.xml',))as p:
  jobs=[(xs,h,g)for g in [.012,.035,.065,.10,.15,.28,.45,.7] for h in [0,10,5]]
  vs=[]
  for a in p.imap(worker,jobs):
   vs.append(a);print(a[0],a[1],*[round(a[2][i],3)for i in ['dx','dy','err','sat','rms','t']],flush=True)
  write(D/'heading.json',vs)
