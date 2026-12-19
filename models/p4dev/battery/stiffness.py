"""Local rack stiffness screen with four M3 ear lands fixed, not an impact strength result."""
from base import *
sys.path.insert(0,str(ROOT/'compact_small/frame'))
from voxel import inside_grid
from scipy.sparse.linalg import splu
from scipy.sparse import coo_matrix
from scipy.ndimage import label
def run(dx):
 m=tm.load_mesh('rear_tray.stl')
 edges=[np.arange(l-1.324*dx,h+2*dx,dx)for l,h in m.bounds.T];org=np.array([e[0]for e in edges])
 a=inside_grid(m,edges)
 lab,n=label(a);cnt=np.bincount(lab.ravel())
 inds=np.argwhere(lab==1+cnt[1:].argmax())
 offsets=np.indices((2,2,2)).reshape(3,-1).T
 xyz,idx=np.unique((inds[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
 xyz=org+xyz*dx;ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
 print(dx,len(ids),int(a.sum()-len(inds)),flush=True)
 E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
 C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
 signs=offsets*2-1;ke=np.zeros((24,24))
 for pt in signs/np.sqrt(3):
  fac=1+signs*pt; B=np.zeros((6,24))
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
 for s in (1,-1):
  for cx,cz in [(-57.333333,211.555556),(-36.533333,176.088889)]:
   r=np.hypot(x-cx,z-cz)
   ears.append((np.abs(s*y-40.888889)<dx*.8)&(r>=1.65)&(r<4.5))
 fixed=np.logical_or.reduce(ears)
 assert min([e.sum()for e in ears])>5
 free=np.flatnonzero(~np.repeat(fixed,3))
 air=(np.abs(z-129)<.79*dx)&(abs(y)<20.5)&(abs(y)>10.)
 pack=np.flatnonzero(air&(x>=-84.5)&(x<=-46.5))
 pcb=np.flatnonzero(air&(x>=-105)&(x<=-89))
 contact=np.flatnonzero((x<-114.7+.8*dx)&(abs(z-170)<12))
 left=contact[y[contact]>0];right=contact[y[contact]<0]
 F=np.zeros((len(x),3,5))
 F[pack,2,0]=-0.240*9.80665/len(pack);F[pcb,2,0]=-0.105*9.80665/len(pcb)
 F[contact,0,1]=40./len(contact);F[left,0,2]=40./len(left);F[right,0,3]=40./len(right)
 F[contact,0,4]=40./len(contact);F[contact,2,4]=12./len(contact)
 f=F.reshape(-1,5);u=np.zeros_like(f)
 lu=splu(K[free][:,free].tocsc(),permc_spec='MMD_AT_PLUS_A')
 u[free]=lu.solve(f[free]);u3=u.reshape(-1,3,5)
 nm=np.linalg.norm(u3,axis=1)
 residual=(K@u-f).reshape(-1,3,5)
 reactions=np.array([residual[e].sum(axis=0)for e in ears])
 assert np.max(abs(reactions.sum(0)+F.sum(0)))<1.e-5
 out=dict(voxel_mm=dx,voxels=len(inds),omitted=int(a.sum()-len(inds)),land_nodes=[int(q.sum()) for q in ears],E_MPa=E,nu=nu,gravity_patch_nodes=[len(pack),len(pcb)],rear_contact_nodes=len(contact),cases=[])
 for i,labeltext in enumerate(['payload_345g','rear_40N','rear_left_40N','rear_right_40N','rear_40N_vertical_12N']):
  out['cases'].append(dict(name=labeltext,max_mm=nm[:,i].max(),peak_at_mm=xyz[nm[:,i].argmax()],battery_rest_max_mm=nm[pack,i].max(),control_rest_max_mm=nm[pcb,i].max(),guard_max_mm=nm[contact,i].max(),land_reaction_N=reactions[:,:,i]))
 print(dx,nm.max(axis=0),flush=True);return out
if __name__=='__main__':
 for p in sys.argv[1:]:
  dump(D/('stiffness_'+p+'.json'),run(float(p)))
