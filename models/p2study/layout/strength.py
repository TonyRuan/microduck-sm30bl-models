from pathlib import Path
import json,numpy as np,trimesh as tm,sys,hashlib
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from scipy.ndimage import label
D=Path(__file__).resolve().parent;R=D.parents[1]
P=R/'release15/MicroDuck_SM30BL_P1/simulation/assets'
sys.path.insert(0,str(R/'compact_small/frame'))
from voxel import inside_grid
def save(n,x):(D/'accepted'/n).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda z:z.tolist())+'\n')
def straingrad(pt,start,dx):
 signs=start*2-1;fac=1+signs*pt
 B=np.zeros((6,24))
 for i in range(3):
  j=(i+1)%3;l=(i+2)%3
  B[i,i::3]=signs[:,i]*fac[:,j]*fac[:,l]/(4*dx)
 for i in range(3):
  j=(i+1)%3;B[i+3,j::3]=B[i,i::3];B[i+3,i::3]=B[j,j::3]
 return B
def test(source,dx,zlow):
 original=tm.load(source);mesh=original.apply_translation([48.959832,-78.9,-16.047952])
 origin=np.array([dx*.239,dx*.325,-.00001])
 low=np.floor((mesh.bounds[0]-origin)/dx).astype(int)-1
 high=np.ceil((mesh.bounds[1]-origin)/dx).astype(int)+1
 edges=[origin[i]+np.arange(low[i],high[i]+1)*dx for i in range(3)]
 a=inside_grid(mesh,edges);lab,n=label(a)
 sizes=np.bincount(lab.ravel());cells=np.argwhere(lab==1+sizes[1:].argmax())
 offsets=np.indices((2,2,2)).reshape(3,-1).T
 xyz,idx=np.unique((cells[:,None]+offsets).reshape(-1,3),axis=0,return_inverse=True)
 xyz=(xyz+low)*dx+origin
 ids=(3*idx.reshape(-1,8,1)+np.arange(3)).reshape(-1,24)
 E=1500.;nu=.34;mu=E/(2*(1+nu));lam=mu*2*nu/(1-2*nu)
 C=np.diag([2*mu]*3+[mu]*3);C[:3,:3]+=lam
 ke=np.zeros((24,24))
 for pt in (offsets*2-1)/np.sqrt(3):
  B=straingrad(pt,offsets,dx);ke+=B.T@C@B*dx**3/8
 K=coo_matrix((np.tile(ke.ravel(),len(ids)),(np.repeat(ids,24,axis=1).ravel(),np.tile(ids,(1,24)).ravel()))).tocsc()
 seats=[]
 for h in [[x,y]for x in (-5,5)for y in (-6,6)]:
  r=np.linalg.norm(xyz[:,:2]-h,axis=1)
  sel=(abs(xyz[:,2])<dx*.25)&(r>1.65)&(r<4.1)
  seats.append(np.where(sel)[0]);assert len(seats[-1])>=4,len(seats[-1])
 fixed=np.unique(np.concatenate(seats));free=np.setdiff1d(np.arange(xyz.size),(3*fixed[:,None]+np.arange(3)).ravel())
 load={'heel':[-12,0],'toe':[42,0],'inner':[8,-20],'outer':[8,20],'inner_toe':[37,-16],'outer_toe':[37,16]}
 F=np.zeros((xyz.size,len(load)))
 for j,xy in enumerate(load.values()):
  ix=np.nonzero((abs(xyz[:,2]-zlow)<dx*.51)&(np.linalg.norm(xyz[:,:2]-xy,axis=1)<5.5))[0]
  assert len(ix)>6,len(ix)
  F[3*ix+2,j]=40./len(ix)
 U=np.zeros_like(F);U[free]=splu(K[free,:][:,free].tocsc(),permc_spec='MMD_AT_PLUS_A').solve(F[free])
 R0=K@U-F;assert np.allclose(R0[2::3].sum(0),-40)
 sigma=(C@straingrad(np.zeros(3),offsets,dx))@U[ids,:];p,q,r,s,t,u=sigma.transpose(1,0,2)
 equiv=np.sqrt(.5*((p-q)**2+(p-r)**2+(q-r)**2)+3*(s*s+t*t+u*u))
 w=(U*F).sum(0)/40
 results={}
 for j,k in enumerate(load):
  results[k]=dict(xy=load[k],mean_deflection_mm=w[j],load_radius_mm=5.5,stress_P99_MPa=np.quantile(equiv[:,j],.99),stress_max_MPa=equiv[:,j].max(),nodal_reaction_z_N=[R0[3*ii+2,j].sum()for ii in seats])
 return dict(pitch_mm=dx,cells=len(cells),omitted=a.sum()-len(cells),support_nodes=[len(i)for i in seats],load_N=40.,E_MPa=E,nu=nu,tests=results)
if __name__=='__main__':
 for dx in [1.875,1.5]:
  rows={}
  for k,src,z in [('B10',D/'m0/cad/left_foot.stl',-7.5),('P1',P/'left_foot.stl',-16.047952)]:
   z0=rows[k]=test(src,dx,z);print(dx,k,z0['omitted'],[(x,round(p['mean_deflection_mm'],4))for x,p in z0['tests'].items()],flush=True)
   save('plate_'+str(dx)+'.json',rows)
