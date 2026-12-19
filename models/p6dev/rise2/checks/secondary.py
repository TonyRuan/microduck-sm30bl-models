from smooth import *
A,B=[g.names.index(n) for n in ('body_L','left_roll_pitch')]
a,b=g.objects[A],g.objects[B]
def secondary_gaps(q):
    R,t=g.fk(q)
    vals=[]
    for M,d in zip(R[:,g.node[B]],t[:,g.node[B]]):
        b.setTransform(fcl.Transform(M,d))
        if fcl.collide(a,b,fcl.CollisionRequest(),fcl.CollisionResult()):v=-1.
        else:v=fcl.distance(a,b,fcl.DistanceRequest(),fcl.DistanceResult())
        vals.append(v)
    return np.array(vals)
if __name__=='__main__':
 t=np.arange(760,880)
 x=source(58)[t]
 for j in [7,8]:
    for v in [-4,-3,-2,-1,-.5,-.25,0,.25,.5,1.,2.,3.,4.,5.,6.]:
        y=x.copy();y[:,j]+=np.radians(v);z=secondary_gaps(y)
        print(j,v,round(z.min(),3),np.sum(z<0),z.argmin()+760,flush=True)
