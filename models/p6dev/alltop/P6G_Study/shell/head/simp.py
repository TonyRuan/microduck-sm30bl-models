"""Direct 3D SIMP on the uncut P6B half-shell. All xyz in assembly mm.
Mean p-norm of compliance ratios (six patches) under a material-volume budget.
Element density filter incl. exact transpose chain rule, OC with move limits.
"""
from fea import *
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree
import ctypes as c
class System:
 def __init__(self,side):
  base=tm.load(P/f'P6C/P6/simulation/assets/head_{side}.stl')
  self.pts,ids,self.ke,self.f,free,xyz,self.spec=prepare(base,1.,side)
  self.ids=ids
  remap=np.full(len(self.f),-1,dtype=np.int32)
  n=free.size;remap[free]=np.arange(n)
  dof=remap[ids]
  li,lj=np.tril_indices(24)
  I=dof[:,li].ravel();J=dof[:,lj].ravel()
  # Local vertex indices are lexicographic, DOF ordering preserved by restriction.
  assert np.all((I>=J)|(I<0))
  ok=(J>=0)&(I>=0)
  self.ok=ok
  K=coo_matrix((np.ones(ok.sum(),np.int16),(I[ok],J[ok])),shape=(n,n)).tocsc()
  K.sort_indices()
  self.cols=K.indptr.astype(np.int64);self.rows=K.indices.astype(np.int32)
  self.vals=self.ke[li,lj];self.vmap=coo_matrix((np.arange(len(self.rows),dtype=np.int32)+1,(self.rows,np.repeat(np.arange(n),np.diff(self.cols)))),shape=K.shape).tocsr()
  self.slot=np.asarray(self.vmap[I[ok],J[ok]]).ravel().astype(np.int32)-1
  assert self.slot.min()==0
  self.free=free
  self.fn=c.CDLL(str(D/'spd.so')).solve
  self.fn.argtypes=[c.c_int,c.c_int]+4*[c.c_void_p];self.fn.restype=c.c_int
  self.ref=self.evaluate(np.ones(len(ids)))[0]
  b=json.loads((P/f'light/struct/base_{side}_1.0.json').read_text())
  np.testing.assert_allclose(self.ref,list(b['compliance_mm_per_N'].values()),rtol=1e-5)
 def evaluate(self,w):
  val=np.bincount(self.slot,weights=(w[:,None]*self.vals).ravel()[self.ok],minlength=len(self.rows))
  rhs=np.array(self.f[self.free],order='F',copy=True)
  status=self.fn(*rhs.shape,self.cols.ctypes.data,self.rows.ctypes.data,val.ctypes.data,rhs.ctypes.data)
  if status:raise ValueError(status)
  u=np.zeros_like(self.f);u[self.free]=rhs
  J=(u*self.f).sum(0)
  v=u[self.ids];ee=np.einsum('aik,ij,ajk->ak',v,self.ke,v,optimize=True)
  assert np.allclose(w@ee,J,rtol=1e-5)
  return J,ee
def domain(side,v):
 x,y,z=v.T;y=abs(y)
 g=np.load(P/f'head_review/head_{side}.npz')
 contact=g['v'][g['gap'].min(0)<=.5]
 near=cKDTree(contact).query(v)[0]<9.
 mount=json.loads((D/'mounts.json').read_text())[side];t=v-mount['center']
 fixed=(abs(t@mount['u'])<14)&(abs(t@mount['v'])<14)&(t@mount['normal']>-3)
 # Non-design: upper bill, original seam, hinge clearances, M3 ports, face seats,
 # front landing rim, attachment to lower skirt and recovered contact patches.
 fixed|=near|(y<5.5)|(x>127)|((x>70)&(z<352))|((x>115)&(y>40)&(z<401))|((z>345)&(z<352)&(x<45))|((x<0)&(y<31)&(z<340)&(x>-15))
 for sx in [-13.5,4.5]:
  fixed|=(np.hypot(x-sx,z-346)<6)
 return fixed
class Opt:
 def __init__(self,side,budget=.59,radius=4.6):
  self.s=s=System(side);self.side=side;self.fixed=fix=domain(side,s.pts);self.keep=~fix
  self.budget=budget;self.target=budget*self.keep.sum();self.radius=radius
  self.v=s.pts[self.keep]
  tree=cKDTree(self.v)
  H=tree.sparse_distance_matrix(tree,radius,output_type='coo_matrix').tocsr()
  H.data=radius-H.data;H.data/=np.repeat(np.asarray(H.sum(1)).ravel(),np.diff(H.indptr))
  self.H=H;self.dv=H.T@np.ones(len(self.v))
  print('dofs',len(s.free),'active',len(self.v),'all',len(fix),'filter',H.nnz,flush=True)
 def calc(self,x,p):
  rho=np.ones(len(self.fixed));rho[self.keep]=self.H@x
  J,ee=self.s.evaluate(.0001+.9999*rho**p)
  ratio=J/self.s.ref
  n=5
  value=(np.mean(ratio**n))**(1/n)
  weights=(ratio/value)**(n-1)/self.s.ref/len(ratio)
  gradient=-p*.9999*rho**(p-1)*(ee@weights)
  return value,self.H.T@gradient[self.keep],1/ratio,rho
 def solve(self):
  x=np.full(len(self.v),self.budget);log=[];hist=[]
  # Directional compliance derivative check, independent DV perturbations
  rng=np.random.default_rng(6389);d=rng.normal(size=len(x));d-=d.mean()
  a=self.calc(x,2.)[1]@d
  b=(self.calc(x+1.e-3*d,2.)[0]-self.calc(x-1.e-3*d,2.)[0])/.002
  err=abs(a-b)/max(abs(a),abs(b),1.e-10)
  print('deriv',a,b,err,flush=True)
  assert err<.01
  for i in range(51):
   p=min(3.,1.0+max(0,i-6)*.125)
   J,g,stiff,rho=self.calc(x,p)
   # OC volume bisection with density damping and a gradual move limit reduction
   move=.19 if p<2 else .115 if i<34 else .065
   step=x*np.sqrt(np.maximum(-g,1.e-18)/self.dv)
   lo=np.maximum(.002,x-move);hi=np.minimum(1.,x+move)
   l=0.;h=np.max(step)/self.budget*4
   for _ in range(44):
    mid=.5*(l+h)
    proposal=np.clip(step/mid,lo,hi)
    if self.dv@proposal>self.target:l=mid
    else:h=mid
   delta=abs(proposal-x)
   log.append([i,p,float(J),*stiff.tolist(),float(rho.mean()),float(rho[self.keep].mean()),float(delta.max()),float(delta.mean())])
   hist.append(rho.astype(np.float32))
   if i%5==0:
    print(self.side,i,'p',p,'cost',round(J,4),stiff.round(3),'mean change',round(delta.mean(),5),flush=True)
    np.savez_compressed(out/f'field{self.side}.npz',xyz=self.s.pts,fixed=self.fixed,rho=np.array(hist),x=x)
    (out/f'trace{self.side}.json').write_text(json.dumps(dict(spec=self.s.spec,fd_rel_error=err,n=int(len(x)),fraction=self.budget,radius=self.radius,ref=self.s.ref.tolist(),columns=['iteration','p','objective',*self.s.spec['cases'],'rho_all','rho_free','change_max','change_mean'],trace=log),indent=1))
   x=proposal
if __name__=="__main__":
 b=int(sys.argv[2]);out=D/f"v{b}";out.mkdir(exist_ok=True);Opt(sys.argv[1],b/100.).solve()
