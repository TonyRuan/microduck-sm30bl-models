"""Same gains, varying just the commanded walking period within TrimPolicy."""
import verify as v
import numpy as np
class Cadence(v.Test):
 period_set=.34
 def __init__(self,*args):
  super().__init__(*args)
  self.r.p[0]=self.period=Cadence.period_set
def do(x):
 case,profile,period=x
 v.Test=Cadence
 Cadence.period_set=period
 return dict(period_s=period,**v.run((case,profile,1.,0,.75,0.,0.,2),False,20))
if __name__=='__main__':
 seq=[(c,p,t)for c,p in [('p1','p1'),('balance','tuned')] for t in [.34,.335,.33,.325,.32]]
 with v.mp.Pool(5) as pool:res=pool.map(do,seq)
 v.save(v.O/'cadence.json',res)
