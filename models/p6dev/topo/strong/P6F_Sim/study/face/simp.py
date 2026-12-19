"""SIMP, multi-case, Q4 plane stress approximation in bed XY. No seed voids."""
from pathlib import Path
import json,sys,ctypes as c
import numpy as np,trimesh as tm,shapely as s
from shapely.geometry import Polygon,Point,LineString
from scipy.sparse import coo_matrix,tril,diags
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree
D=Path(__file__).resolve().parent
P=D.parents[1]
stock=tm.load(P/'P6B_FDM/print/face.stl')
def sections(part):
 return sorted([Polygon(p[:,:2]).buffer(0) for p in part.section([0,0,1],[0,0,.10]).discrete],key=lambda x:-x.area)
paths=sections(stock)
outline=paths[0]
profile=outline.difference(s.union_all(paths[1:]))
boss=np.array([[20.55,20.67],[20.55,43.87],[119.75,20.67],[119.75,43.87]])
eye=np.array([69.99,31.73])
keep=[Point(*c).buffer(7.15) for c in boss]+[Point(*eye).buffer(20.85),Point(31.59,42.93).buffer(10.25),LineString([(27.59,21.03),(35.59,21.03)]).buffer(3.7)]
keep+=[s.union_all([q for q in paths[1:] if 98<q.centroid.x<116]).convex_hull.buffer(2.6)]
domain=outline.buffer(-4.05).difference(s.union_all(keep))
def solve(M,F):
 lib=P/'light/struct/spd.so'
 if not lib.exists():return splu(M).solve(F)
 low=tril(M,format='csc'); low.sort_indices()
 fn=c.CDLL(str(lib)).solve;fn.argtypes=[c.c_int,c.c_int]+4*[c.c_void_p];fn.restype=c.c_int
 rhs=np.array(F,order='F',copy=True);arrays=[low.indptr.astype(np.int64),low.indices.astype(np.int32),low.data,rhs]
 assert fn(*rhs.shape,*(a.ctypes.data for a in arrays))==0
 assert np.max(np.abs(M@rhs-F))<1.e-5
 return rhs
def plane():
 nu=.32;M=np.array([[1,nu,0],[nu,1,0],[0,0,(1-nu)/2]])/(1-nu**2)
 K=np.zeros((8,8))
 signs=np.array([[-1,-1],[1,-1],[1,1],[-1,1]])
 for pt in signs/np.sqrt(3):
  gx,gy=(signs*(1+signs*pt)[:,::-1]*.5).T
  B=np.zeros((3,8));B[0,::2]=B[2,1::2]=gx;B[1,1::2]=B[2,::2]=gy
  K+=B.T@M@B/4
 return K
def build(h,mat=profile,validation=False):
 y,x=np.mgrid[.12:70:h,.11:141:h]
 xy=np.column_stack((x.ravel(),y.ravel()))
 first=np.arange(x.size).reshape(x.shape)[:-1,:-1].ravel();n=x.shape[1]
 center=xy[first]+h/2
 use=s.contains_xy(mat,*center.T)
 ij=first[use,None]+[0,1,n+1,n]
 positions=xy[np.unique(ij.ravel())]
 inv=np.full(len(xy),-1);inv[np.unique(ij.ravel())]=np.arange(len(positions));ij=inv[ij]
 fixed=np.min(np.linalg.norm(positions[:,None]-boss,axis=2),axis=1)<4.6
 active=np.flatnonzero(~fixed.repeat(2))
 dofs=(2*ij[:,:,None]+np.arange(2)).reshape(-1,8)
 # Four matching P6D unit loads, plus lower rim and two side loads.
 loads=[(eye,0),(eye,1),((70,66.5),0),((70,66.5),1),((70,2),1),((5.5,15),0),((134.5,15),0)]
 if validation:loads[-2:]=[((3.6,10),0),((136.4,10),0)]
 F=np.zeros((2*len(positions),len(loads)))
 for i,(pos,k) in enumerate(loads):
  idx=np.flatnonzero(np.linalg.norm(positions-pos,axis=1)<(1.0 if validation and i>=5 else 2.4))
  assert len(idx)>2
  F[2*idx+k,i]=1./len(idx)
 a,b=dofs.repeat(8,axis=1).ravel(),np.tile(dofs,(1,8)).ravel()
 K=plane()
 def fea(mod):
  A=coo_matrix(((mod[:,None]*K.ravel()).ravel(),(a,b)),shape=(len(F),len(F))).tocsc()
  U=np.zeros_like(F)
  U[active]=solve(A[active,:][:,active].tocsc(),F[active])
  C=(F*U).sum(0)
  E=np.einsum('eik,ij,ejk->ek',U[dofs],K,U[dofs],optimize=True)
  assert np.allclose(mod@E,C)
  return C,E
 return fea,center[use],np.column_stack((x.ravel(),y.ravel()))[first]+h/2,use,x.shape
def optimize(h,frac,radius,folder,cycles=190):
 folder.mkdir(exist_ok=True)
 fea,pos,allpos,inside,shape=build(h)
 variable=s.contains_xy(domain,*pos.T)
 active=np.flatnonzero(variable); n=len(active)
 tree=cKDTree(pos[active]); W=tree.sparse_distance_matrix(tree,radius,output_type='coo_matrix')
 W.data=radius-W.data;W=W.tocsr()
 W=diags(1/np.array(W.sum(axis=1)).ravel())@W
 dv=W.T@np.ones(n)
 C0,_=fea(np.ones(len(pos)))
 w=np.array([12.,2.,1.4,1.,.018,.008,.008])
 def evaluate(x,p):
  rho=np.ones(len(pos));rho[active]=W@x
  eps=1.e-5;mod=eps+(1-eps)*rho**p
  C,E=fea(mod)
  q=4.;ratio=C/C0; obj=np.sum(w*ratio**q)**(1/q)
  dJdC=w*(ratio/obj)**(q-1)/C0
  dc=W.T@(-p*(1.-eps)*rho[active]**(p-1)*(E[active]@dJdC))
  return obj,dc,rho,1/ratio
 x=np.full(n,frac)
 obj,dc,_,_=evaluate(x,2.5)
 test=np.sin(np.arange(n)*.001)
 a=evaluate(x+1.e-4*test,2.5)[0];b=evaluate(x-1.e-4*test,2.5)[0]
 numeric=(a-b)/.0002
 err=abs(numeric-dc@test)/max(abs(numeric),1.e-12)
 print('check',err,'design dofs',n,'Q4',len(pos),flush=True);assert err<2.e-4
 hist=[];frames=[]
 for it in range(cycles):
  p=min(3.,1.+2.*it/36.)
  val,dc,rho,ratio=evaluate(x,p)
  frame=np.zeros(len(inside));frame[inside]=rho;frames.append(frame.reshape(shape[0]-1,shape[1]-1).astype('f'))
  left,right=0.,max(-dc/dv)*100.
  step=.15
  lo=np.maximum(1.e-4,x-step);hi=np.minimum(1.,x+step)
  for _ in range(55):
   lag=(left+right)/2
   new=np.clip(x*np.maximum(1.e-13,-dc/(dv*lag))**.42,lo,hi)
   if dv@new>n*frac:left=lag
   else:right=lag
  change=float(abs(new-x).max())
  hist.append([it+1,p,val,change,rho[active].mean(),*ratio.tolist()])
  if it%10==0: print(it,round(val,4),round(change,5),ratio.round(3),flush=True)
  if it>52 and change<.003:break
  x=new
 np.savetxt(folder/'history.csv',np.array(hist),delimiter=',',header='iteration,p,objective,max_change,design_volume_fraction,lens_x,lens_y,crown_x,crown_y,lower_y,left_x,right_x',comments='')
 np.savez_compressed(folder/'density.npz',frames=np.array(frames),xy=allpos.reshape(shape[0]-1,shape[1]-1,2),active=active,inside=inside)
 (folder/'run.json').write_text(json.dumps(dict(step=h,design_fraction=frac,nQ4=len(pos),variables=n,radius=radius,weights=w.tolist(),objective_power=4,min_modulus=1.e-5,finite_difference_relative_error=err,iterations=len(hist),final=hist[-1]),indent=2))
if __name__=='__main__':
 optimize(*map(float,sys.argv[1:4]),D/sys.argv[4])
