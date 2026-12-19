"""Isotropic full-solid voxel estimate of relative compliance of body_L and body_R.
Original shell fixed to hip yaw at four clamped lands. Differential loading of M3 battery
carrier lands and distributed accessory tab forces, for material distribution screening only.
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
    ears=[]
    for cx,cz in [(-57.333333,211.555556),(-36.533333,176.088889)]:
        r=np.hypot(x-cx,z-cz)
        ears.append((np.abs(y-40.888889)<dx*.8)&(r>=1.7)&(r<5.0))
    if side=='L':
        for cx,cz in [(33.831,222.443),(43.43,232.043)]:
            r=np.hypot(x-cx,z-cz)
            ears.append((np.abs(y-25.)<dx*.8)&(r>=1.9)&(r<3.8))
    fixed=[]
    for cy in (35.5,47.5):
        for cz in (202.447952,214.447952):
            r=np.hypot(y-cy,z-cz)
            fixed.append((np.abs(x-24.408948)<dx*.8)&(r>=1.7)&(r<4.))
    assert min([e.sum()for e in fixed+ears])>3
    free=np.flatnonzero(~np.repeat(np.logical_or.reduce(fixed),3))
    if condense:return condense(K,free,ears,xyz,side)
    cases={k+str(i):{j:np.eye(3)[i]*.5 for j in pair} for k,pair in ([('tray_', (0,1)),('front_', (2,3))] if side=='L' else [('tray_', (0,1))]) for i in range(3)}
    for i in range(3):cases['opposed_'+str(i)]={0:np.eye(3)[i]*.5,1:-np.eye(3)[i]*.5}
    F=np.zeros((len(x),3,len(cases)))
    for k,case in enumerate(cases.values()):
        for j,v in case.items():F[ears[j],:,k]=v/ears[j].sum()
    f=F.reshape(xyz.size,-1);u=np.zeros_like(f)
    lu=splu(K[free][:,free].tocsc(),permc_spec='MMD_AT_PLUS_A')
    u[free]=lu.solve(f[free]);u3=u.reshape(-1,3,len(cases))
    compliance=(u*f).sum(axis=0)
    energy=np.einsum('aik,ij,ajk->ak',u[ids],ke,u[ids],optimize=True)/compliance
    assert np.allclose(energy.sum(0),1)
    if key=='base':np.savez(D/f'strain_{side}_{dx}.npz',v=org+(inds+.5)*dx,e=energy)
    out=dict(dx_mm=dx,cells=len(inds),omitted=int(a.sum()-len(inds)),E_MPa=E,nu=nu,clamp_nodes=[int(e.sum())for e in fixed],load_nodes=[int(e.sum())for e in ears],compliance_mm_per_N=dict(zip(cases,compliance.tolist())))
    print(key,side,dx,len(inds),out['omitted'],compliance.round(5),round(time.time()-start,1),flush=True)
    return out
def original(side):
    m=tm.load(P/f'P6C/P6/simulation/assets/body_{side}.stl')
    if side=='R':m.apply_scale([1,-1,1])
    return m
def run(key,side,mesh,dx):
    out=stiffness(mesh,dx,side,key)
    if key!='base':
        b=json.loads((D/f'base_{side}_{dx}.json').read_text())
        assert b['clamp_nodes']==out['clamp_nodes'] and b['load_nodes']==out['load_nodes']
        out['relative_stiffness']={k:b['compliance_mm_per_N'][k]/c for k,c in out['compliance_mm_per_N'].items()}
        print('relative stiffness',side,dx,np.array(list(out['relative_stiffness'].values())).round(3),flush=True)
    (D/f'{key}_{side}_{dx}.json').write_text(json.dumps(out,indent=2,allow_nan=False)+'\n')
if __name__=='__main__':
    for dx in map(float,sys.argv[1:]):
        for side in ['L','R']:run('base',side,original(side),dx)
