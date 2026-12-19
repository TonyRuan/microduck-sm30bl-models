from system_base import *
def prepare(mesh,dx,side):
    key="setup"
    start=time.time()
    edges=geomEdges(side,dx);org=np.array([e[0]for e in edges])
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

    clamp,loaded=ports(side)
    def patch(port):
        a=[]
        for h in port['holes']:
            v=xyz-np.array(h);q=v@port['normal'];r=np.linalg.norm(v-q[:,None]*port['normal'],axis=1)
            a.append((abs(q)<dx*1.05)&(r<4.5)&(r>1.65))
        print('land nodes',side,[int(q.sum())for q in a],flush=True)
        assert min(q.sum()for q in a)>2
        return np.logical_or.reduce(a)
    fix=patch(clamp);force=patch(loaded)
    free=np.flatnonzero(~np.repeat(fix,3))
    assert not np.any(fix&force)
    A=np.zeros((6,force.sum(),3))
    A[:3]=np.eye(3)[:,None,:]
    x,y,z=(xyz[force]-loaded['center']).T
    A[3,:,1]=-z;A[3,:,2]=y
    A[4,:,2]=-x;A[4,:,0]=z
    A[5,:,0]=-y;A[5,:,1]=x
    A=A.reshape(6,-1);V=A.T@np.linalg.inv(A@A.T)
    assert np.max(np.abs(A@V-np.eye(6)))<1e-10
    F=np.zeros((len(xyz),3,6))
    F[force]=V.reshape(-1,3,6)
    f=F.reshape(xyz.size,-1)
    return org+(inds+.5)*dx,ids,ke,f,free,xyz,dict(omitted=int(a.sum()-len(inds)),dx=dx,clamp_nodes=int(fix.sum()),load_nodes=int(force.sum()),cases=['Fx','Fy','Fz','Mx','My','Mz'])
from scipy.sparse import csr_matrix
from scipy.spatial import cKDTree
import ctypes as c
class System:

 def __init__(self,side,base,dx):
  self.pts,ids,self.ke,self.f,free,xyz,self.spec=prepare(base,dx,side)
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
 def evaluate(self,w):
  val=np.bincount(self.slot,weights=(w[:,None]*self.vals).ravel()[self.ok],minlength=len(self.rows))
  rhs=np.array(self.f[self.free],order='F',copy=True)
  status=self.fn(*rhs.shape,self.cols.ctypes.data,self.rows.ctypes.data,val.ctypes.data,rhs.ctypes.data)
  if status:raise ValueError(status)
  u=np.zeros_like(self.f);u[self.free]=rhs
  self.C=u.T@self.f;J=self.C.diagonal()
  if hasattr(self,'metric'):
   from scipy.linalg import eigh
   J,V=eigh(.5*(self.C+self.C.T),self.metric)
   u=u@V
  v=u[self.ids];ee=np.einsum('aik,ij,ajk->ak',v,self.ke,v,optimize=True)
  assert np.allclose(w@ee,J,rtol=1e-5)
  return J,ee
class Opt:
 def __init__(self,side,budget=.59,radius=4.6):
  self.s=s=System(side,gross(side),params[side][0]);self.side=side;self.fixed=fix=protect(side,s.pts);self.keep=~fix
  if globals().get("spectral",False):
   s.metric=System(side,loadpart(side),params[side][0]).C
   s.ref=np.ones(6)
   s.spec.update(metric=s.metric.tolist(),cases=['mode_'+str(i+1)for i in range(6)])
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

params={'neck_front':(.76,.74,2.3),'neck_rear':(.76,.74,2.3),'head_carrier':(1.41,.68,3.9),'head_pitch_yaw':(1.12,.54,3.15),'head_yaw_roll':(1.45,.53,4.1)}
out=D/'field'
if __name__=='__main__':
 k=sys.argv[1];spectral='--spectral'in sys.argv
 if spectral:
  out=D/'spectral'
  params.update(head_pitch_yaw=(1.12,.64,3.3),head_yaw_roll=(1.45,.61,4.1),head_carrier=(1.41,.76,4.))
 Opt(k,*params[k][1:]).solve()
