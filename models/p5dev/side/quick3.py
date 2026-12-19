from vtest3 import *
from time import time
def runs(i):
 rng=np.random.default_rng(104233)
 for j in range(4*i):
  p=('left','right','fl','fr')[j%4]
  extra=float(rng.uniform(-4,4));roll=float(rng.uniform(-4,4));drop=float(rng.uniform(.0005,.004))
  lag=int(rng.integers(0,6));mu=float(rng.uniform(.62,.88));rest=int(rng.choice([0,160,360,640,900,1400,2000]))
  yield p,dict(rest=rest,extra=extra,roll=roll,drop=drop,lag=lag),mu
if __name__=='__main__':
 m=build(XML)
 for i,(c,kw,mu)in enumerate(runs(16)):
  m.geom_friction[m.geom_contype>0,0]=mu
  z,q,u,mo=episode(m,c,**kw)
  e0=max(0,z['joint_excess_deg'].max());idx=np.argmax(z['joint_excess_deg'])
  print(i,c,z['done'],kw['rest'],z['policy_ms'],z['phase'],np.round(z['up_end'],3),'neck',round(z['peak_neck_deg'],2),'exc',round(e0,3),idx,'peak',round(z['force_5ms'],2),'wait',mo.count('observe'),flush=True)
