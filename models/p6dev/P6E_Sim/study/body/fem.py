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

def prepare(mesh,dx,side):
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

    cases={k+str(i):{j:np.eye(3)[i]*.5 for j in pair} for k,pair in ([('tray_', (0,1)),('front_', (2,3))] if side=='L' else [('tray_', (0,1))]) for i in range(3)}
    for i in range(3):cases['opposed_'+str(i)]={0:np.eye(3)[i]*.5,1:-np.eye(3)[i]*.5}
    F=np.zeros((len(x),3,len(cases)))
    for k,case in enumerate(cases.values()):
        for j,v in case.items():F[ears[j],:,k]=v/ears[j].sum()
    f=F.reshape(xyz.size,-1);u=np.zeros_like(f)
    return dict(ids=ids,ke=ke,free=free,f=f,dof=len(u),nodes=xyz,inds=inds,cells=org+(inds+.5)*dx,dims=a.shape,origin=org,dx=dx,load_counts=[int(e.sum())for e in fixed+ears],cases=list(cases),omitted=int(a.sum()-len(inds)))
def original(side):
    m=tm.load(P/f'P6C/P6/simulation/assets/body_{side}.stl')
    if side=='R':m.apply_scale([1,-1,1])
    return m
import ctypes as c
from scipy.sparse import csc_matrix
class FE:
    def __init__(self,p):
        ids=p['ids'];ke=p['ke'];free=p['free'];n=len(free);self.p=p;self.n=n
        nod=np.full(p['dof'],-1,np.int64);nod[free]=np.arange(n)
        i,j=np.nonzero(ke)
        a=nod[ids[:,i]];b=nod[ids[:,j]]
        ele,idx=np.nonzero((a>=b)&(b>=0))
        vals,inverse=np.unique(a[ele,idx]+n*b[ele,idx],return_inverse=True)
        self.rows=(vals%n).astype(np.int32);self.cols=np.r_[0,np.cumsum(np.bincount(vals//n,minlength=n))].astype(np.int64)
        self.inv=inverse.astype(np.int32);self.ele=ele.astype(np.int32);self.v=ke[i[idx],j[idx]]
        if (D/'spd.so').exists():
            self.solve=c.CDLL(str(D/'spd.so')).solve
            self.solve.argtypes=[c.c_int,c.c_int]+4*[c.c_void_p];self.solve.restype=c.c_int
        else:self.solve=None
    def response(self,val):
        p=self.p;f=p['f'];free=p['free']
        data=np.bincount(self.inv,self.v*val[self.ele]);low=csc_matrix((data,self.rows,self.cols),shape=(self.n,self.n))
        rhs=np.array(f[free],order='F',copy=True)
        if self.solve:
            code=self.solve(*rhs.shape,*(a.ctypes.data for a in [self.cols,self.rows,data,rhs]))
            assert code==0,code
        else:
            from scipy.sparse import diags
            rhs=splu((low+low.T-diags(low.diagonal())).tocsc(),permc_spec='MMD_AT_PLUS_A').solve(rhs)
        u=np.zeros_like(f);u[free]=rhs
        residual=np.abs(low@rhs+low.T@rhs-low.diagonal()[:,None]*rhs-f[free]).max()
        assert residual<1e-6,residual
        compliance=(u*f).sum(axis=0)
        uu=u[p['ids']]
        energy=np.einsum('aik,ij,ajk->ak',uu,p['ke'],uu,optimize=True)
        assert np.allclose(val@energy,compliance,rtol=1e-6)
        return compliance,energy
if __name__=='__main__':
 for side in 'LR':
    p=prepare(original(side),1.,side);k=FE(p);t=time.time();resp,eng=k.response(np.ones(len(p['cells'])))
    print(side,resp,time.time()-t)
    earlier=np.array(list(json.loads((P/'light/body'/f'base_{side}_1.0.json').read_text())['compliance_mm_per_N'].values()))
    print(earlier/resp);assert np.allclose(resp,earlier)
