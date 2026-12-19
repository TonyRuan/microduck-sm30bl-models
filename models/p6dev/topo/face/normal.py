"""Secondary check, three-dimensional push perpendicular to the face.
Solid isotropic voxel FEA. Relative compliance only.
"""
from simp import stock,solve,boss,eye
import numpy as np,trimesh as tm,manifold3d as md
import sys,time,json,hashlib
from pathlib import Path
from scipy.ndimage import label
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from shapely import Polygon,contains_xy
D=Path(__file__).resolve().parent
P=D.parents[1]
def grid(mesh,edges):
    solid=md.Manifold(md.Mesh64(np.ascontiguousarray(mesh.vertices),np.ascontiguousarray(mesh.faces,dtype=np.uint64)))
    if solid.status()!=md.Error.NoError:raise ValueError(solid.status())
    x,y,z=[(a[:-1]+a[1:])/2 for a in edges]
    X,Y=np.meshgrid(x,y,indexing='ij')
    inside=np.zeros((len(x),len(y),len(z)),dtype=bool)
    for i,height in enumerate(z):
        for loop in solid.slice(float(height)).to_polygons():
            if len(loop)>=3:inside[:,:,i]^=contains_xy(Polygon(loop),X,Y)
    return inside

def stiffness(mesh,dx):
    start=time.time()
    edges=[np.arange(l-1.324*dx,h+2*dx,dx)for l,h in mesh.bounds.T];org=np.array([e[0]for e in edges])
    a=grid(mesh,edges)
    lab,n=label(a)
    cnt=np.bincount(lab.ravel())
    inds=np.argwhere(lab==1+cnt[1:].argmax())
    offsets=np.indices((2,2,2)).reshape(3,-1).T
    xyz,idx=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
    xyz=org+xyz*dx
    ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
    E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
    C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
    signs=offsets*2-1
    ke=np.zeros((24,24))
    for pt in signs/np.sqrt(3):
        fac=1+signs*pt
        B=np.zeros((6,24))
        for i in range(3):
            j=(i+1)%3;l=(i+2)%3
            B[i,i::3]=signs[:,i]*fac[:,j]*fac[:,l]/(4*dx)
        for i in range(3):
            j=(i+1)%3
            B[i+3,j::3]=B[i,i::3]
            B[i+3,i::3]=B[j,j::3]
        ke+=B.T@C@B*dx**3/8
    K=coo_matrix((np.tile(ke.ravel(),len(ids)),(np.repeat(ids,24,axis=1).ravel(),np.tile(ids,(1,24)).ravel()))).tocsc()
    x,y,z=xyz.T

    fixed=np.logical_or.reduce([np.hypot(x-u,y-v)<4.6 for u,v in boss])
    free=np.flatnonzero(~np.repeat(fixed,3))
    cases=[eye,(70,66.5),(70,2),(3.6,10),(136.4,10)]
    loads=[np.hypot(x-u,y-v)<1.6 for u,v in cases]
    F=np.zeros((len(x),3,len(cases)))
    for j,bag in enumerate(loads):
        assert bag.sum()>5
        F[bag,2,j]=-1./bag.sum()
    F=F.reshape(xyz.size,-1)[free,:]; M=K[free][:,free].tocsc()
    u=solve(M,F)
    return (F*u).sum(axis=0), [int(q.sum()) for q in loads]+[int(fixed.sum())],int(len(inds))
if __name__=='__main__':
    parts=[stock,tm.load(P/'P6D_FDM/print/face.stl'),tm.load(D.parent/'models/face.stl')]
    data={}
    for dx in [.78,.64]:
        rows=[stiffness(v,dx)for v in parts]
        print([r[1] for r in rows]); assert all(r[1]==rows[0][1]for r in rows)
        z=np.array([r[0]for r in rows])
        print(dx,(z[0]/z).round(3),flush=True)
        data[str(dx)]=dict(count=[r[2]for r in rows],nodes=rows[0][1],relative=(z[0]/z).tolist())
    (D/'normal.json').write_text(json.dumps(data,indent=2))
