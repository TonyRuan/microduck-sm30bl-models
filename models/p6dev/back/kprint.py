import lean as r
import sys,numpy as np
r.init()
x=np.load(sys.argv[1]);p=r.path(x) if x.ndim==1 else x
if x.ndim==1:p=np.vstack((p,np.linspace(p[-1],r.u0,24),np.tile(r.u0,(18,1))))
for i,u in enumerate(p):
 r.fast(r.m,r.d,u,r.buf)
 a=r.d.qpos[7:]/r.RAD
 if r.buf[:,1].max()>0 or i%3==2 or i in [11,12,33,34,35]:
  print(i,np.round(r.fwd(r.d.qpos[3:7]),2),np.round(a[:10],1),np.round(a[10:],1),np.round(r.buf.max(0)[[0,1,5,6,7]]*[1,1/r.RAD,1,1,1],2))
