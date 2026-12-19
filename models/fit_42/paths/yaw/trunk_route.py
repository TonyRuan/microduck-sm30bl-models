from common import *
from scipy.optimize import differential_evolution

def search(st):
 A,B=membership(st,30);B=np.array([i for i in B if st.high[i,2]>155])
 print(st.low[A],st.high[A])
 d=np.array(ROUTES[31]['route'])*np.array([1.,-1.,1.])
 def check(p,dense=False):
    cand=np.array([p[0],-1.,p[1]]);cand/=np.linalg.norm(cand)
    steps=np.arange(.1,130,.2) if dense else np.r_[.1,1.,3.,6.,8.,10.,12.,15.,18.,22.,26.,30.,35.,40.,45.,50.,60.,70.,80.,90.]
    for step in steps:
        c=clashes(st,A,B,cand*step)
        if c:
            if dense:print('failed',p,step,c,flush=True)
            return -step
    if dense:print('found',p,cand,flush=True)
    return -140.
 check([d[0]/-d[1],d[2]/-d[1]],True)
 res=differential_evolution(check,[(-1.6,0.),(.1,3.2)],maxiter=14,popsize=14,polish=False,seed=67)
 print('optimized',res.x,flush=True);check(res.x,True)
 for x in [0.,-.1,-.2,-.3,-.4,-.5,-.6,-.7,-.8,-.9,-1.]:
    for y in [.4,.6,.8,1.,1.2,1.4,1.6,1.8,2.,2.2]:
        if check((x,y))<-100:check((x,y),True)
if __name__=='__main__':search(BooleanStation())
