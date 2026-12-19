"""Two-grid robust SIMP. The same 3D lower-bill evaluated at both voxel pitches for each step."""
from solve import *

def common(name='robust',target=.395,radius=2.6,steps=53):
 start=time.monotonic()
 models=[FEM(h) for h in (1.05,1.2)];fe=models[0]
 c0=[m.solve(np.ones(len(m.ij)),1.)[0]for m in models]
 tree=cKDTree(fe.centers)
 def filt(m):
  B=cKDTree(m.centers).sparse_distance_matrix(tree,radius,output_type='coo_matrix').tocsr()
  B.data=radius-B.data
  return B.multiply(1/np.array(B.sum(1))).tocsr()
 maps=[filt(m)for m in models]
 dv=np.mean([B.T@e.volume/e.volume.sum()for e,B in zip(models,maps)],axis=0)
 x=np.full(len(fe.ij),target)
 weights=np.array([3.,3.,3.,.7,1.,1.]);weights/=weights.sum()*len(models)
 q=11
 def measure(x,p):
  val=[];gr=[]
  for e,B,Cref in zip(models,maps,c0):
   rho=B@x
   c,grad=e.solve(rho,p)
   scaled=c/Cref
   val.append(scaled)
   gr.append(B.T@(grad@(weights*scaled**(q-1)/Cref)))
  J=(np.sum(np.power(val,q)*weights[None,:]))**(1/q)
  return J,np.sum(gr,0)*J**(1-q),maps[0]@x,1/np.array(val)
 log=[];fields=[]
 d=np.random.default_rng(717).normal(size=len(x));d/=np.max(abs(d))
 ep=5e-4
 st=measure(x,2.5)
 fd=(measure(x+d*ep,2.5)[0]-measure(x-d*ep,2.5)[0])/(2*ep)
 check=dict(adjoint=float(st[1]@d),central=float(fd))
 print(name,check,flush=True)
 assert abs(fd-st[1]@d)<max(3e-6,abs(fd)*.01)
 for t in range(steps):
  p=1.2 if t<8 else 2. if t<16 else 3.
  J,dc,rho,ret=measure(x,p);fields.append(rho)
  low,hi=0.,1e5
  for _ in range(60):
   l=(low+hi)/2
   nxt=np.clip(x*np.sqrt(np.maximum(-dc/dv/l,0)),np.maximum(.001,x-.16),np.minimum(1.,x+.16))
   if dv@nxt>target:low=l
   else:hi=l
  change=np.max(abs(nxt-x))
  log.append(dict(step=t+1,penalty=p,objective=J,vol=dv@x,relative_stiffness=ret.tolist(),max_update=change,gray=(4*rho*(1-rho)).mean()))
  x=nxt
  if t%5==0 or t==steps-1:
   print(name,t,'J',round(J,5),'rho',round(dv@x,5),ret.round(3),'max update',round(change,4),round(time.monotonic()-start,1),flush=True)
   (D/(name+'.json')).write_text(json.dumps(dict(fe=[e.report for e in models],gradient_test=check,c0=[cc.tolist() for cc in c0],history=log),indent=2))
   np.savez_compressed(D/(name+'.npz'),xy=fe.centers,ij=fe.ij,vol=fe.volume,h=fe.h,org=fe.org,rho=np.array(fields),x=x)
if __name__=='__main__':common()
