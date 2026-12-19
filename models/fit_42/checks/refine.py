from joined import *
st=FinalBench()
st.ready=set(range(1,31))
tr=st.names.index('trunk')
g=st.solids[tr]
D=[(s,[st.names.index(k+n) for n in ['_hip_roll/F01_fixed_saddle','_yaw_roll','_hip_roll/REF_SM30BL_case']]) for k,s in [('left',-1),('right',1)]]
def sample(p,s,b,h=.1):
    best=1.7
    u=unit([p[0],s,p[1]])
    for q in np.arange(.25,13.,h):
        g.setTranslation(u*q)
        for j in b:
            best=min(best,fcl.distance(g,st.solids[j],fcl.DistanceRequest(),fcl.DistanceResult()))
            if best<.02:break
        if best<.02:break
    g.setTransform(fcl.Transform())
    return best
test=assembled()
def search(s,b):
    st.ready=set(range(1,31 if s>0 else 30))
    row=next(i for i in test if i['seq']==(30 if s<0 else 31))
    A=st.members(row['moving']);B=st.members(row['fixed'])
    def check(u):
        for q in np.r_[np.arange(.1,16,.5),np.arange(16,200,2)]:
            r,t=np.eye(3),unit(u)*q
            i,j=st.pairs(A,B,r,t)
            for ii in np.unique(i):
                st.solids[ii].setTranslation(t)
                fail=any(fcl.collide(st.solids[ii],st.solids[jj],fcl.CollisionRequest(),fcl.CollisionResult()) for jj in j[i==ii])
                st.solids[ii].setTransform(fcl.Transform())
                if fail:return False
        return True
    def cand(p):
        u=[p[0],s,p[1]]
        if check(u):print('ok',s,u,sample(p,s,b,.1),flush=True);return True
    for p in [[-.8,1.2],[-.7,1.],[-.6,.85],[-.5,.7],[-.4,.6],[-.45,.7]]:
        cand(p)
    scores=[]
    for a in [-.55,-.65,-.7,-.75,-.8,-.85,-.9,-.95,-1.]:
        for z in [1.,1.05,1.1,1.15,1.2,1.25]:
            scores.append((sample([a,z],s,b),a,z))
    print(s,sorted(scores,reverse=True)[:10],flush=True)
    found=0
    for d,a,z in sorted(scores,reverse=True):
        if cand([a,z]):found+=1
        if found==3:break

for s,b in D[::-1]:search(s,b)
