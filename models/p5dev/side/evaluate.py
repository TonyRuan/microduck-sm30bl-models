from certify import *
if __name__=='__main__':
 m=build(XML)
 for c in ('right','left'):
  for p in [{},dict(rest=1800),dict(rest=2500),dict(roll=2),dict(roll=-2),dict(extra=3),dict(extra=-3),dict(lag=2),dict(cap=.9),dict(drop=.001)]:
   z,q,u,mo=episode(m,c,**p)
   print(c,str(p),z['done'],z['policy_ms'],np.round(z['up_end'],4),'peak_deg',round(z['peak_neck_deg'],2),'max_exc',round(z['joint_excess_deg'].max(),3),round(z['force_5ms'],2),flush=True)
