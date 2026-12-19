import lean as r
import sys
import numpy as np
sys.path.insert(0,str(r.P/'geom'))
sys.path.append("/tmp/microduck-cad-env/lib/python3.12/site-packages")
from cadcheck import Guard
if __name__=='__main__':
 r.init(source=sys.argv[2] if len(sys.argv)>2 else None)
 x=np.load(sys.argv[1])
 p=r.path(x)
 if len(sys.argv)>2:
  g=Guard(sys.argv[2])
 else:g=Guard()
 q=[]
 print(np.round(p[10::11]/r.RAD,1))
 for u in np.vstack((p,np.linspace(p[-1],r.u0,24),np.tile(r.u0,(18,1)))):
  r.fast(r.m,r.d,u,r.buf)
  q.append(r.d.qpos.copy())
 y=g.audit(q)
 print({k:(min(v),max(v))for k,v in y['hits'].items()})
 print('Over',np.round(y['over_limit_deg'],3))
 print(np.round([r.fwd(k[3:7])for k in q[2::3]],2))
