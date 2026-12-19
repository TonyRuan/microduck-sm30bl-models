from scan import *
from trimesh.ray.ray_pyembree import RayMeshIntersector
from section import rasterize

def mouth_transform(deg):
 joint=read(OUT/'frame/placement.json')['joints']['mouth']
 return trimesh.transformations.rotation_matrix(np.radians(deg),joint['axis'],joint['center'])

def prepare(st,seq):
 row=case(seq)
 a=st.names.index('skin/'+row['moving'][0])
 candidates=[]
 for i in gather(st,row['fixed']):
    if st.high[i,2]<st.low[a,2]-70 or st.low[i,2]>st.high[a,2]+70:continue
    if ((seq in (32,36)) and st.high[i,1]<-.5) or ((seq in (33,35)) and st.low[i,1]>.5):continue
    candidates.append(i)
 return a,candidates

def study(st,seq):
 a,candidates=prepare(st,seq);mesh=st.mesh(a)
 data,origin,_=rasterize(mesh,.6)
 samples=np.transpose(np.where(data));np.random.default_rng(523).shuffle(samples)
 samples=samples[:18000]*.6+origin
 fixed=trimesh.util.concatenate([st.mesh(j) for j in candidates if st.parts[j]['motion']!='mouth'])
 moving=trimesh.util.concatenate([st.mesh(j) for j in candidates if st.parts[j]['motion']=='mouth'])
 for deg in [0,8,12,16,20,25,29]:
    rotated=moving.copy().apply_transform(mouth_transform(deg))
    fixture=RayMeshIntersector(trimesh.util.concatenate((fixed,rotated)))
    res=[]
    for x in [-.2,-.1,-.05,0,.01,.03,.05,.08,.10,.15,.2]:
      for z in [-.03,-.01,0,.01,.03,.05,.08,.1,.15,.2,.3]:
        if x*np.array(case(seq)['direction'])[0]+z*np.array(case(seq)['direction'])[2]<.009:continue
        d=np.broadcast_to(direction(seq,x,z),samples.shape)
        cost=float(fixture.intersects_any(samples,d).sum()*mesh.volume/len(samples))
        res.append((round(cost,1),x,z))
    print(seq,deg,sorted(res)[:4],flush=True)

if __name__=='__main__':
 st=BooleanStation()
 for seq in (35,36):study(st,seq)
