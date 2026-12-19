"""Isotropic full-solid voxel estimate of relative compliance of head_L and head_R.
Isolated half shell fixed at four clamped lands, ground-directed push, for material distribution screening only.
No dynamic impact, cable routing, bolted contact slip or FDM anisotropy modelled.
"""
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

def stiffness(mesh,dx,side,key,condense=None):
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
    # Each shell modeled separately, held at the four M3 lands only.
    port=json.loads((D/'mounts.json').read_text())[side]
    fixed=[]
    for h in port['holes']:
        v=xyz-np.array(h);q=v@port['normal'];r=np.linalg.norm(v-q[:,None]*port['normal'],axis=1)
        fixed.append((abs(q)<dx*1.15)&(r<4.7)&(r>1.6))
    # Unit push at six patches chosen from nominal ground approaches.
    s=1 if side=='L' else -1
    cases={'lip':([149,64*s,334],[-.74,-.12*s,.66]),
           'front_crown':([148,7*s,421],[-.65,0,-.76]),
           'corner':([148,35*s,416],[-.6,-.4*s,-.68]),
           'front_side':([140,70*s,369],[-.65,-.75*s,0]),
           'rear':([-28,46*s,358] if s==1 else [-26,-49,349],[.8,-.53*s,.28]),
           'top':([-15,17,402] if s==1 else [-29,-4,397],[.56,0,-.83])}
    ears=[np.linalg.norm(xyz-np.array(v[0]),axis=1)<7 for v in cases.values()]
    print(key,side,dx,'voxels',len(inds),'lost',int(a.sum()-len(inds)),[int(i.sum()) for i in fixed+ears],flush=True)
    assert min([e.sum()for e in fixed+ears])>3
    free=np.flatnonzero(~np.repeat(np.logical_or.reduce(fixed),3))
    F=np.zeros((len(x),3,len(cases)))
    for j,(p,v) in enumerate(cases.values()):F[ears[j],:,j]=np.asarray(v)/np.linalg.norm(v)/ears[j].sum()
    f=F.reshape(xyz.size,-1);u=np.zeros_like(f)
    M=K[free][:,free].tocsc()
    if (D/'spd.so').exists():
        from scipy.sparse import tril
        import ctypes as c
        low=tril(M,format='csc');low.sort_indices()
        fn=c.CDLL(str(D/'spd.so')).solve
        fn.argtypes=[c.c_int,c.c_int]+4*[c.c_void_p];fn.restype=c.c_int
        rhs=np.array(f[free],order='F',copy=True)
        arrays=[low.indptr.astype(np.int64),low.indices.astype(np.int32),low.data,rhs]
        assert fn(*rhs.shape,*(a.ctypes.data for a in arrays))==0
        u[free]=rhs
        assert np.max(np.abs(M@rhs-f[free]))<1.e-6
    else:u[free]=splu(M,permc_spec='MMD_AT_PLUS_A').solve(f[free])
    compliance=(u*f).sum(axis=0)
    energy=np.einsum('aik,ij,ajk->ak',u[ids],ke,u[ids],optimize=True)/compliance
    assert np.allclose(energy.sum(0),1)
    if key=='base':np.savez(D/f'strain_{side}_{dx}.npz',v=org+(inds+.5)*dx,e=energy)
    out=dict(dx_mm=dx,cells=len(inds),omitted=int(a.sum()-len(inds)),E_MPa=E,nu=nu,clamp_nodes=[int(e.sum())for e in fixed],load_nodes=[int(e.sum())for e in ears],compliance_mm_per_N=dict(zip(cases,compliance.tolist())))
    print(key,side,dx,len(inds),out['omitted'],compliance.round(5),round(time.time()-start,1),flush=True)
    return out
def run(key,side,mesh,dx):
    out=stiffness(mesh,dx,side,key)
    if key!='base':
        b=json.loads((D/f'base_{side}_{dx}.json').read_text())
        assert b['clamp_nodes']==out['clamp_nodes'] and b['load_nodes']==out['load_nodes']
        out['relative_stiffness']={k:b['compliance_mm_per_N'][k]/c for k,c in out['compliance_mm_per_N'].items()}
        print('relative stiffness',side,dx,np.array(list(out['relative_stiffness'].values())).round(3),flush=True)
    (D/f'{key}_{side}_{dx}.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')

if __name__=='__main__':
    key,side,step=sys.argv[1:]
    src=P/f'P6C/P6/simulation/assets/head_{side}.stl'
    m=tm.load(src)
    if key!='base':
        T=tm.registration.procrustes(tm.load(P/f'P6B_FDM/print/head_{side}.stl',process=False).vertices,tm.load(src,process=False).vertices,scale=False,reflection=False)[0]
        m=tm.load(P/f'light/{key}/head_{side}.stl').apply_transform(T)
    run(key,side,m,float(step))
