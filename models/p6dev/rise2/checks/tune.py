import audit
import numpy as np, fcl
from pathlib import Path
audit.init(audit.DEFAULT,False)
g=audit.guard
A,B=[g.names.index(n) for n in ('rear_tray','left_ankle/rear_plugs')]
print(A,B,g.node[[A,B]],np.degrees(g.lim[:5]),flush=True)
a,b=g.objects[A],g.objects[B]
def gaps(q):
    R,t=g.fk(q)
    vals=[]
    for M,d in zip(R[:,g.node[B]],t[:,g.node[B]]):
        b.setTransform(fcl.Transform(M,d))
        if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()):v=-1.
        else:v=fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
        vals.append(v)
    return np.array(vals)
def source(i):
    return np.load(Path('../checkdev')/f'{i}.npz')['qpos']
def sweep(x,rad,j):
    q=np.tile(x,(len(rad),1))
    q[:,7+j]+=np.repeat(np.radians(rad),len(x))
    return gaps(q).reshape(len(rad),len(x))
if __name__=='__main__':
 for i in [75,0,10]:
    x=source(i)[605:766:3]
    z=gaps(x);print(i,'hit',np.flatnonzero(z<0)*3+605,flush=True)
    for j in range(5):
        rad=np.arange(-15,15.1,1)
        m=sweep(x,rad,j)
        print(j,[(int(r),round(float(z.min()),1) if z.min()>=0 else -int((z<0).sum()))for r,z in zip(rad,m) if r%2==0],flush=True)
