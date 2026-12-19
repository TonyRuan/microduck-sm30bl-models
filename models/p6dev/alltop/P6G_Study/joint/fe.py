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
    edges=[np.arange(np.floor(l/dx-1.324)*dx-.5*dx,h+2*dx,dx)for l,h in mesh.bounds.T];org=np.array([e[0]for e in edges])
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
    xyz=np.round(xyz,7)
    free,f,cases=boundary(side,xyz,dx)
    return dict(ids=ids,ke=ke,free=free,f=f,dof=xyz.size,nodes=xyz,inds=inds,cells=np.round(org+(inds+.5)*dx,7),dims=a.shape,origin=org,dx=dx,cases=cases,omitted=int(a.sum()-len(inds)))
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
    def response(self,val,info=False):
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
        if info:return (u.T@f),u
        uu=u[p['ids']]
        energy=np.einsum('aik,ij,ajk->ak',uu,p['ke'],uu,optimize=True)
        assert np.allclose(val@energy,compliance,rtol=1e-6)
        return compliance,energy
def boundary(k,xyz,h):
 x,y,z=xyz.T
 def disk(a,c,r1,r2):
  return (abs(xyz[:,a]-c[a])<=h*.85)&(np.square(np.delete(xyz-c,a,axis=1)).sum(1)<=r2*r2)&(np.square(np.delete(xyz-c,a,axis=1)).sum(1)>=r1*r1)
 def wt(g):
  assert g.sum()>=2,(k,g.sum())
  return g/g.sum()
 def sets(lst):
  return np.array([wt(t)for t in lst])
 fixed=np.zeros_like(xyz,dtype=bool)
 loads={}
 if k==1:
  # right end constrained. exact mirrored variables accommodate opposing mounting hand
  fixed[np.any([disk(0,[19.5,b,c],1.68,3.75) for b in (-16,-4)for c in (11,23)],0)]=True
  e=sets([disk(2,[a,b,29.05],1.68,3.48) for a in [-4.9,4.9]for b in [-34.2,14.2]])
  loads.update(ears=e.mean(0),across=(e[0]+e[1]-e[2]-e[3])/4,longitudinal=(e[0]+e[2]-e[1]-e[3])/4,bearing=wt((abs(np.hypot(x,y)-5.075)<h*.8)&(z<-3.2)&(z>-6.8)))
 elif k==2:
  fixed[np.any([disk(2,[a,19,46.9],2,4)for a in [-5,5]],0)]=True
  fixed[(abs(np.hypot(x,y)-2.56)<h*.8)&(z<-9.28)&(z>-10.85),:2]=True
  e=sets([disk(1,[a,24,c],1.68,3.75) for a in [-5,5]for c in [11,23]])
  loads.update(port=e.mean(0),across=(e[0]+e[1]-e[2]-e[3])/4,longitudinal=(e[0]+e[2]-e[1]-e[3])/4)
 elif k==3:
  fixed[np.any([disk(2,[a,b,46.9],1.68,3.6)for a,b in [(8.25,0),(-8.25,0),(0,-8.25),(0,8.25)]],0)]=True
  e=sets([disk(2,[a,19,46.9],1.68,3.8)for a in [-5,5]])
  loads.update(inserts=e.mean(0),across=(e[0]-e[1])/2)
 else:
  fixed[np.any([disk(2,[a,0,-7.15],1.12,2.65)for a in [-9.35,9.35]],0)]=True
  ann=disk(2,[0,0,-7.15],4.15,5.05)
  loads.update(race=wt(ann),offset=wt(ann&(y>1)),side=wt(ann&(x>1)))
 f=[];cases=[]
 for key,wt0 in loads.items():
  for ax in ([2] if k==4 else range(3)):
   cases.append(key+'_'+'xyz'[ax]);f.append((wt0[:,None]*np.eye(3)[ax]).ravel())
 return np.flatnonzero(~fixed.ravel()),np.array(f).T,cases
