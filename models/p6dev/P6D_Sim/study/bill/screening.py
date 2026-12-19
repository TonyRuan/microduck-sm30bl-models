"""Comparative elastic screen, not material certification. Q1 bricks at cell midpoints."""
from build import *
from scipy.ndimage import label
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from shapely import Polygon,contains_xy
import time,sys
def cells(part,h):
 base=np.array([28.246,-75.342,327.379])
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
def solve(variant,h):
 tic=time.monotonic()
 mesh=s if variant=='base' else tr.load(D/(variant+'.stl')).apply_transform(T)
 org,inds,skip=cells(mesh,h)
 offsets,ke=local_matrix(h)
 ijk,ind=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
 xyz=org+ijk*h
 ids=(3*ind.reshape(-1,8,1)+np.arange(3)).reshape(-1,24).astype('int32')
 K=coo_matrix((np.tile(ke.ravel(),len(ids)), (np.repeat(ids,24,axis=1).ravel(),np.tile(ids,(1,24)).ravel()))).tocsc()
 x,y,z=xyz.T
 # rigid four-hole ear attachment, radial support at far pivot
 flange=(x>64)&(x<75)&(y>41)&(y<61)&(z>352)&(z<370)
 pivot=(np.hypot(x-43.44,z-360.87)<7.5)&(y< -58.)
 assert min(flange.sum(),pivot.sum())>15
 fixed=np.zeros_like(xyz,dtype=bool);fixed[flange]=1;fixed[pivot,0]=1;fixed[pivot,2]=1
 # Six identical force cases on remaining solid rim
 loads=[(0,2),(-45,2),(45,2),(0,0),(-45,0),(45,0)]
 F=np.zeros((len(x),3,len(loads)))
 for n,(l,d)in enumerate(loads):
  patch=(x>134.)&(z>339.)&(abs(y-l)<10.)
  assert patch.sum()>4
  F[patch,d,n]=-1/patch.sum()
 F=F.reshape(-1,len(loads))
 dofs=np.where(~fixed.ravel())[0]
 U=np.zeros_like(F)
 U[dofs]=splu(K[dofs,:][:,dofs].tocsc(),permc_spec='MMD_AT_PLUS_A').solve(F[dofs])
 comp=np.diag(F.T@U)
 res=dict(variant=variant,pitch_mm=h,cells=len(inds),omitted=skip,flange_nodes=int(flange.sum()),pivot_nodes=int(pivot.sum()),case_names=['z0','z-45','z+45','x0','x-45','x+45'],compliance_mm_per_N=comp.tolist())
 fn=lambda k:D/('stiffness_%s_%g.json'%(k,h))
 if variant!='base':
  ref=json.loads(fn('base').read_text())
  res['relative_stiffness']=(ref['compliance_mm_per_N']/comp).tolist()
  assert (ref['flange_nodes'],ref['pivot_nodes'])==(res['flange_nodes'],res['pivot_nodes'])
 print(variant,h,'s',round(time.monotonic()-tic,2),len(inds),skip,'comp',comp.round(4),'ratio',np.round(res.get('relative_stiffness',[1]),3),flush=True)
 fn(variant).write_text(json.dumps(res,indent=2))
if __name__=='__main__':
 for k in sys.argv[2:] or ['base',*designs]:solve(k,float(sys.argv[1]))
