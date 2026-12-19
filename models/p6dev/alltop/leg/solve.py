from anatomy import *
def body(m):return md.Manifold(md.Mesh64(np.array(m.vertices,dtype='f8'),np.array(m.faces,dtype='u8')))
from scipy.ndimage import label
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from shapely import Polygon,contains_xy
import time,sys
def cells(part,h,s):
 base=np.round(s.bounds[0],1)-h*np.array([.14,.21,.18])
 edges=[np.arange(origin,sup+2*h,h)for origin,sup in zip(base,s.bounds[1])]
 grid=[q[:-1]+h/2 for q in edges]; X,Y=np.meshgrid(*grid[:2],indexing='ij')
 inside=np.zeros(tuple(map(len,grid)),dtype=bool)
 mdl=body(part)
 for j,height in enumerate(grid[2]):
  for p in mdl.slice(float(height)).to_polygons():
   if len(p)>2: inside[:,:,j]^=contains_xy(Polygon(p),X,Y)
 ids,n=label(inside);count=np.bincount(ids.ravel())[1:]
 chosen=np.argwhere(ids==1+np.argmax(count))
 return base,chosen,int(count.sum()-count.max())
def local_matrix(h):
 offsets=np.indices((2,2,2)).reshape(3,-1).T; signs=offsets*2-1
 E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
 C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
 ke=np.zeros((24,24))
 for pt in signs/np.sqrt(3):
  fac=1+signs*pt
  B=np.zeros((6,24))
  for i in range(3):
   j=(i+1)%3;l=(i+2)%3
   B[i,i::3]=signs[:,i]*fac[:,j]*fac[:,l]/(4*h)
  for i in range(3):
   j=(i+1)%3
   B[i+3,j::3]=B[i,i::3]
   B[i+3,i::3]=B[j,j::3]
  ke+=B.T@C@B*h**3/8
 return offsets,ke
import ctypes as ct
from scipy.sparse import tril,csc_matrix
from scipy.spatial import cKDTree

def spsolve(A,F):
 if (D/'spd.so').exists():
  A.sort_indices()
  fn=ct.CDLL(str(D/'spd.so')).solve
  fn.argtypes=[ct.c_int,ct.c_int]+4*[ct.c_void_p]; fn.restype=ct.c_int
  out=np.array(F,order='F',copy=True)
  args=[A.indptr.astype('i8'),A.indices.astype('i4'),A.data,out]
  assert fn(*out.shape,*(q.ctypes.data for q in args))==0
  return out
 else:
  from scipy.sparse import diags
  return splu((A+A.T-diags(A.diagonal())).tocsc(),permc_spec='MMD_AT_PLUS_A').solve(F)
class FEM:
 def __init__(self,h,dom,mesh=None):
  self.h=h
  org,inds,skip=cells(dom.w if mesh is None else mesh,h,dom.w)
  offsets,ke=local_matrix(h)
  ijk,ind=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
  xyz=org+ijk*h
  ids=(3*ind.reshape(-1,8,1)+np.arange(3)).reshape(-1,24).astype('int32')
  free,F,patches=dom.bc(xyz,h)
  self.report=dict(h=h,cells=len(inds),omitted=skip,patches=patches)
  self.F=F[free]; self.org=org; self.xyz=org+(inds+.5)*h
  active=dom.select(self.xyz)
  self.report.update(released=int(active.sum()))
  ij,self.inverse,self.volume=np.unique(inds[active][:,dom.uv],axis=0,return_inverse=True,return_counts=True)
  self.centers=org[list(dom.uv)]+(ij+.5)*h
  self.ij=ij;self.inverse=self.inverse.ravel()
  self.ids=ids[active]
  self.ke=ke;self.free=free;self.sz=F.shape
  def build(i):
   K=coo_matrix((np.tile(ke.ravel(),len(i)), (np.repeat(i,24,axis=1).ravel(),np.tile(i,(1,24)).ravel())),shape=(xyz.size,)*2).tocsc()
   return tril(K[free][:,free],format='csc')
  self.static=build(ids[~active])
  self.R=np.repeat(self.ids,24,axis=1).ravel();self.C=np.tile(self.ids,(1,24)).ravel()
  self.i2f=np.full(len(F),-1,dtype='i4');self.i2f[free]=np.arange(len(free))
  self.R=self.i2f[self.R];self.C=self.i2f[self.C]
  assert min(self.R.min(),self.C.min())>=0
  self.sel=self.R>=self.C
  self.R=self.R[self.sel];self.C=self.C[self.sel]
 def solve(self,rho,p):
  floor=1e-4
  a=floor+(1-floor)*rho**p
  E=np.multiply.outer(a[self.inverse],self.ke.ravel()).ravel()[self.sel]
  A=self.static+coo_matrix((E,(self.R,self.C)),shape=self.static.shape).tocsc()
  U=spsolve(A,self.F); C=(self.F*U).sum(0)
  assert np.all(C>0)
  err=np.max(abs(A@U+A.T@U-A.diagonal()[:,None]*U-self.F))
  assert err<1e-6,err
  V=U[self.i2f[self.ids]]
  en=np.einsum('aik,ij,ajk->ak',V,self.ke,V,optimize=True)
  grad=np.zeros((len(rho),U.shape[1]))
  np.add.at(grad,self.inverse,en)
  return C,-grad*(p*(1-floor)*rho[:,None]**(p-1))

def optimize(name,h,target,radius,steps=38,prefix="history"):
 start=time.monotonic();dom=Domain(name);fe=FEM(h,dom)
 (D/prefix).mkdir(exist_ok=True);name=prefix+'/'+name
 print(fe.report, len(fe.ij),'variables',flush=True)
 c0=fe.solve(np.ones(len(fe.ij)),1)[0]
 tree=cKDTree(fe.centers)
 B=tree.sparse_distance_matrix(tree,radius,output_type='coo_matrix').tocsr()
 B.data=radius-B.data
 B=B.multiply(1/np.array(B.sum(1))).tocsr()
 v=fe.volume
 V=v.sum()
 dv=B.T@v/V
 x=np.full(len(fe.ij),target)
 # Compliance relative to uncut part with high-order mean across all load cases
 weights=np.ones_like(c0);weights/=weights.sum()
 q=7
 def measure(x,p):
  rho=B@x
  c,grad=fe.solve(rho,p)
  scaled=c/c0
  J=(weights@(scaled**q))**(1./q)
  derivative=B.T@(grad@(weights*scaled**(q-1)/c0*J**(1-q)))
  return J,derivative,rho,1/scaled
 # Adjoint directional derivative check
 d=np.random.default_rng(817).normal(size=len(x));d/=np.max(abs(d))
 ep=1e-4
 st=measure(x,2.5)
 fd=(measure(x+d*ep,2.5)[0]-measure(x-d*ep,2.5)[0])/(2*ep)
 check=dict(adjoint=float(st[1]@d),central=float(fd))
 print(check,flush=True)
 assert abs(fd-st[1]@d)<max(3e-6,abs(fd)*.01)
 log=[];fields=[]
 for t in range(steps):
  p=1.35 if t<9 else 2. if t<18 else 3.
  J,dc,rho,ret=measure(x,p);fields.append(rho)
  low,hi=0.,1e5
  for _ in range(60):
   l=(low+hi)/2
   nxt=np.clip(x*np.sqrt(np.maximum(-dc/dv/l,0)),np.maximum(.001,x-.14),np.minimum(1.,x+.14))
   if dv@nxt>target:low=l
   else:hi=l
  change=np.max(abs(nxt-x))
  log.append(dict(step=t+1,penalty=p,objective=J,vol=v@rho/V,relative_stiffness=ret.tolist(),max_update=change,gray=(4*rho*(1-rho)).mean()))
  x=nxt
  if t%5==0 or t==steps-1:
   print(name,t,'J',round(J,5),'rho',round(v@rho/V,5),ret.round(3),'max update',round(change,4),round(time.monotonic()-start,1),flush=True)
   (D/(name+'.json')).write_text(json.dumps(dict(fe=fe.report,target=target,radius=radius,gradient_test=check,c0=c0.tolist(),history=log),indent=2))
   np.savez_compressed(D/(name+'.npz'),xy=fe.centers,ij=fe.ij,vol=v,h=h,org=fe.org,rho=np.array(fields),x=x)
params={'thigh':(1.07,.48,3.5),'shin':(1.49,.59,3.8),'foot':(1.39,.61,4.5)}
if __name__=='__main__':
 for name in sys.argv[1:]:
  optimize(name,*params[name.split('_')[1]])
