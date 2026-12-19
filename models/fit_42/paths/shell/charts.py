from scan import *
from section import rasterize
from trimesh.ray.ray_pyembree import RayMeshIntersector

def rays(st,seq,nsample=12000,bill=True):
 row=case(seq);a=gather(st,row['moving'])[0];s=st.mesh(a)
 data,origin,_=rasterize(s,.65)
 samples=np.transpose(np.where(data))
 np.random.default_rng(523).shuffle(samples)
 samples=samples[:nsample]*.65+origin
 fixed=[]
 for i in gather(st,row['fixed']):
    if not bill and st.names[i]=='skin/lower_bill':continue
    if st.high[i,2]<st.low[a,2]-70 or st.low[i,2]>st.high[a,2]+70:continue
    if ((seq in (32,36)) and st.high[i,1]<-.5) or ((seq in (33,35)) and st.low[i,1]>.5):continue
    fixed.append(st.mesh(i))
 fixture=RayMeshIntersector(trimesh.util.concatenate(fixed))
 def cost(x,z):
    d=np.broadcast_to(direction(seq,x,z),samples.shape)
    return int(fixture.intersects_any(samples,d).sum())*s.volume/len(samples)
 return cost

if __name__=='__main__':
 st=BooleanStation()
 for seq,b in [(32,True),(33,True),(35,False),(36,False),(35,True),(36,True)]:
    score=rays(st,seq,bill=b)
    res=[]
    for x in [-.6,-.4,-.2,-.1,-.05,-.02,0,.01,.03,.05,.08,.10,.15,.2,.3,.4,.6]:
      for z in [-.4,-.2,-.1,-.05,-.02,0,.01,.03,.05,.08,.1,.15,.2,.3,.4,.6,.8]:
        if x*np.array(case(seq)['direction'])[0]+z*np.array(case(seq)['direction'])[2]<.009:continue
        res.append((round(score(x,z),1),x,z))
    print(seq,b,sorted(res)[:8],flush=True)
